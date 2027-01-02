#pragma once
#include <atomic>

#include "../../os/thread.h"
#include "../../types/types.h"

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( push )
#pragma warning( disable : 4324 ) // padded for its alignment, as it should be
#endif

// What the threads of a pool tell each other, each message in a cache line of its own.
namespace styx {
  namespace thr {
    struct worker;

    // Does what lies from `from` up to `to`. `data` is the thread's own copy of what was given.
    typedef void ( *piece_fn )( void *data, uint32 from, uint32 to, worker &me );

    constexpr usize message_room = 32; // bytes of data that go along with a message

    namespace helpers {
      constexpr uint32 slot_room  = 32; // groups that can be under way at once
      constexpr uint32 queue_room = 64; // single jobs of one thread that can lie in its queue
      constexpr uint32 stack_room = 64; // branches of one thread that can be under way

      // The data that goes along with a piece_fn: copied as a whole.
      struct message {
        alignas( 8 ) unsigned char bytes[message_room];
      };

      // What one thread is told about a group, and what it tells back. There is one for each
      // thread in each slot.
      struct alignas( 64 ) line {
        // The next piece of this thread's part, and in the upper half the end of the part. Any
        // thread may take pieces from it.
        std::atomic<uint64> pieces;
        // These belong to the group whose pieces are above. Read only by one who has taken a piece
        // and not yet counted it as done: until then the group can't end, and nobody writes them.
        piece_fn fn;
        message  what;
        uint32   count, grain;
        // For the thread itself:
        std::atomic<uint16> look; // whose parts to look through after its own: all below this
        std::atomic<uint16> turn; // changes when there is something new
        std::atomic<uint32> done; // pieces this thread has done in the slot, ever
      };
      static_assert( sizeof( line ) == 64, "one trip between the cores" );

      // Only for the one who has the slot, except `waiter`.
      struct alignas( 64 ) slot {
        std::atomic<uint32> waiter; // 1 + the index of the one who sleeps until it is over
        uint32              pieces; // in all its groups, ever
      };

      enum box_state : uint32 {
        box_free,
        box_held,   // by the one who gives a job
        box_full,   // a job nobody has begun
        box_taken,  // somebody is at it
        box_wanted, // the same, and the one who gave it sleeps until it is done
        box_done,
      };

      // A single job: in the mailbox of the thread it goes to, or in its giver's queue for any.
      struct alignas( 64 ) box {
        std::atomic<uint32> state;
        // In a mailbox: 1 while its thread looks for work. Only that thread writes it.
        std::atomic<uint32> idle;
        piece_fn            fn;
        message             what;
        // Written by the one who takes it, for the one who waits: which jobs it had started before,
        // and who it is, see taker_of(). 0 in `taker` until then.
        uint64              older;
        uint32              giver; // the index of the one who waits for it
        std::atomic<uint32> taker;
      };
      static_assert( sizeof( box ) == 64, "one trip between the cores" );

      enum branch_state : uint32 {
        branch_waiting,
        branch_done,
        branch_wanted, // somebody is at it, and the one who made it sleeps until it is done
        branch_taken,  // and all above: somebody is at it, see taker_of()
      };

      // The second half of a both(), on the stack of the thread that made it. What it needs lies in
      // the frame of that call.
      struct alignas( 64 ) branch {
        std::atomic<uint32> state;
        void ( *run )( void *frame, worker &me );
        void  *frame;
        uint64 older; // as in a box
      };

      // What belongs to a thread, in three lines by who uses them and how often they change.
      struct alignas( 64 ) seat {
        // Others use these too, and they change only when it sleeps or wakes.
        os::semaphore bed;     // where it sleeps when it waits for a job
        os::semaphore gate;    // where it sleeps without work
        uint64        to_wake; // the threads that it wakes when it wakes, a bit each
        box          *queue;   // its jobs that no thread was free for
        branch       *stack;
        // Only it uses these, all the time.
        alignas( 64 ) uint64 queue_taken; // the places in its queue that are in use, a bit each
        uint32     last_asked;            // whom it gave a single job last
        uint32     height;                // branches on its stack
        uint32     split;                 // those below it are shared, as in `ends`
        os::thread thread;
        // What others look at when they have nothing to do. First the jobs in its queue that nobody
        // has begun with, a bit each.
        alignas( 64 ) std::atomic<uint64> queued;
        // The first shared branch that nobody has taken, and in the upper half their end.
        std::atomic<uint64> ends;
        std::atomic<uint32> asked; // 1 when somebody wants it to share more
      };
    } // namespace helpers
  } // namespace thr
} // namespace styx

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( pop )
#endif
