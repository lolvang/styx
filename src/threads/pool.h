#pragma once
#include <atomic>
#include <cstring>
#include <new>
#include <type_traits>

#include "../helpers/bits.inl"
#include "../memory/arena.h"
#include "../os/clock.h"
#include "../os/thread.h"
#include "../types/types.h"

#include "helpers/pool_layout.h"

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( push )
#pragma warning( disable : 4324 ) // padded for its alignment, as it should be
#endif

namespace styx {
  namespace thr {
    struct pool;

    // A thread, as the work it runs sees it. Every call that hands out work or waits says which
    // thread asks: pool::outside for the one that made the pool, and what a job was given for a
    // job.
    struct worker {
      pool          *of;
      uint32         index;   // below the pool's thread count; no two that run at once share one
      mem::arena_ref scratch; // its own; put back to where it was after every piece
    };

    struct pool_options {
      uint32       threads    = 0;    // with the one that made the pool; 0: one per CPU. At most 64
      fp64         spin       = 5e-5; // s that a thread without work keeps looking before it sleeps
      os::priority level      = os::priority_normal; // of the pool's own threads
      uint32       jobs_ahead = 4;                   // how far ahead to call a job's fetch function
      usize        scratch_room = usize( 1 ) << 30;  // bytes each thread's scratch may grow to
      // Ties each thread to a core: the one that makes the pool to the first, until the pool ends,
      // the next to the second, and round again when there are more threads than cores. For a pool
      // with at most as many threads as cores: otherwise the OS puts two on one core at times.
      //
      // For one pool at a time, as each begins at the first core. On Linux, other threads that the
      // tied one starts meanwhile are tied with it, so make other pools before this one.
      bool own_cores = false;
    };

    // Threads that wait for work. The thread that makes it is one of them, as `outside`, and does
    // its part whenever it waits. Only that thread may use `outside`, and it ends the pool, after
    // all that was started has been waited for.
    //
    // Different kinds of work can have a pool each, such as a simulation and loading files.
    //
    // Takes from the arena 10.5 KiB per thread and 2 KiB, which must stay until the pool ends. Each
    // thread's scratch arena is its own and commits 64 KiB at a time. With fewer threads to be had
    // from the OS than asked for, `threads` says how many there are.
    struct pool {
      worker       outside;
      pool_options options;
      uint32       threads;
      os::cpu_set  before; // where the thread that made it could run, when that is tied

      // Set once, apart from what changes, as every thread reads them all the time.
      helpers::line      *lines; // for each slot one per thread
      helpers::slot      *slots;
      helpers::box       *mail;  // one per thread
      helpers::seat      *seats; // one per thread
      mem::growing_arena *scratches;
      os::semaphore       gate; // where threads without work sleep

      // Lines that all threads look at while they wait, and that change seldom.
      alignas( 64 ) std::atomic<uint32> bell; // changes with every group
      std::atomic<uint32> slots_used;         // threads look at the slots below it
      std::atomic<uint32> awake;              // how many keep_awake calls hold
      std::atomic<bool>   ending;
      alignas( 64 ) std::atomic<uint32> sleepers;
      std::atomic<uint32> to_wake; // the next one to wake passes it on to so many
      std::atomic<uint64> dozing;  // a bit for each thread that sleeps or is about to
      alignas( 64 ) std::atomic<uint32> slots_taken; // a bit each; only those who give work look

      explicit pool( mem::arena_ref arena, const pool_options &o = pool_options() );
      ~pool();
      pool( const pool & )            = delete;
      pool &operator=( const pool & ) = delete;
    };

    // Calls fn for 0 up to count, `grain` at a time, on up to `most_threads` threads, and returns
    // when all is done. A grain of 0 gives some 8 pieces per thread of the pool. `data` is copied
    // for each thread: at most 32 bytes, so a pointer to anything larger. For short, even loops one
    // piece per thread is best, and a loop pays from about half a microsecond; otherwise several
    // each, so that uneven work evens out.
    template <class D>
    void run_pieces(
      worker &me, piece_fn fn, const D &data, uint32 count, uint32 grain, uint32 most_threads = ~0u
    );

    // Wakes all threads and keeps them looking for work, for a part of the program with many small
    // jobs, until it is called with false: one for each call with true. The caller goes on at once;
    // the threads take some 20 us to wake. Meanwhile they keep their CPUs busy, so leave some CPUs
    // free: with a thread on every one the OS now and then stops one of them, and all that wait
    // for it, for 10 ms or more.
    void keep_awake( pool &p, bool on );

    // Asks for the cache lines of `bytes` at p, without waiting for them.
    void fetch( const void *p, usize bytes = 1 );
  } // namespace thr
} // namespace styx

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( pop )
#endif

#include "helpers/pool_helpers.inl"

#include "helpers/branch_helpers.inl"

#include "pool.inl"
