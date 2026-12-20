#pragma once
#include <cstddef>
#include <cstdint>

namespace styx {
  namespace mem {
    class memory_tracker;
    struct arena_state;

    // An arena's place in its memory_tracker's list of arenas: the list runs through the
    // arenas' own states (an intrusive doubly linked list), so a tracker allocates nothing.
    // All null when the arena isn't tracked.
    struct arena_link {
      memory_tracker *tracker;
      arena_state    *prev;
      arena_state    *next;
    };

    // The state every arena kind has, and all that a push and a reset need: a plain struct held
    // as a member by each arena class. The shared code is the free functions in
    // helpers/arena_helpers.inl (namespace helpers, not part of the API), so the arena classes
    // are thin and share no base class. The struct is visible only because the refs point at
    // it; use the arena classes' members, not its fields.
    //
    // Everything in an arena has one lifetime: it is pushed during one phase and dies together
    // at the next reset, unless pop() ends the last pushes early.
    //
    // pop( bytes ) rewinds the position by `bytes`: a partial reset of the last pushes, whose
    // memory the next pushes reuse. It returns false, changing nothing, when fewer bytes are in
    // use. It keeps the memory (committed pages stay committed) and
    // isn't counted as a reset. It is not thread safe: it pops whatever was pushed last, so on
    // an arena shared between users it suits one owner rewinding its own pushes, with nothing
    // pushed after them. A push's alignment padding stays below the popped bytes, so popping
    // exactly what a push asked for undoes it but for that padding.
    struct arena_state {
      char       *data;       // first usable byte
      std::size_t pos;        // bytes in use
      std::size_t end;        // bytes usable now (committed); a push past it takes the slow path
      std::size_t cap;        // bytes it can ever hold; end < cap means it can grow
      std::size_t step;       // bytes committed per grow (unused while end == cap)
      std::size_t initial;    // bytes kept committed by reset_and_decommit (growing only)
      std::size_t reserved;   // bytes reserved from the OS, for release (0: not the arena's own)
      std::size_t lead;       // bytes from the reservation's start to data (an alignment above
                              // the reserve granularity); release frees from data - lead
      std::size_t data_align; // the largest power of two data is a multiple of (0: no data);
                              // a push aligned to at most this aligns pos alone
      std::size_t high;       // the most pos was before any rewind; the peak is max( high, pos )
      std::size_t resets; // resets and releases so far (not pops), so a collection can check under
                          // STYX_MEM_CHECK that its memory hasn't been reset under it
      arena_link link;    // its tracker's list, if tracked
      // pos, end and high are written with relaxed atomic stores, so a memory_tracker may read
      // them from another thread while the arena is pushed to.
    };
  } // namespace mem
} // namespace styx

#include "memory_tracker.h"

namespace styx {
  namespace mem {

    // A non-owning handle to any arena, for functions that push into memory the caller owns.
    // It can push but not reset: the lifetime belongs to the arena's owner. It points at the
    // state inside its arena object, so it is valid while that object lives, and must not be
    // kept across a move of the arena (the moved-from arena is empty, so a push through such a
    // ref fails as on a full arena while the source exists).
    class arena_ref {
      public:
      explicit arena_ref( arena_state &s ) : s_( &s ) {}

      // `size` bytes aligned to `align` (a power of two). push_bytes never returns null: on a
      // full arena it reports through STYX_MEM_FAIL and aborts. try_push_bytes returns nullptr
      // instead. The _zeroed forms zero the bytes; the others leave them as they were.
      void *push_bytes( std::size_t size, std::size_t align );
      void *try_push_bytes( std::size_t size, std::size_t align );
      void *push_bytes_zeroed( std::size_t size, std::size_t align );
      void *try_push_bytes_zeroed( std::size_t size, std::size_t align );

      // Objects of a trivially destructible T, aligned to alignof( T ) and constructed in place
      // (the same as the typed arenas' pushes): push<T>() default-initialises one, push( value )
      // copies value, push_array<T>( n ) makes n in a row, push_array( values, n ) copies n from
      // values. The _zeroed forms zero the bytes first; the try_ forms return nullptr when the
      // arena is full.
      template <class T> T *push();
      template <class T> T *push( const T &value );
      template <class T> T *push_array( std::size_t n );
      template <class T> T *push_array( const T *values, std::size_t n );
      template <class T> T *try_push();
      template <class T> T *try_push( const T &value );
      template <class T> T *try_push_array( std::size_t n );
      template <class T> T *try_push_array( const T *values, std::size_t n );
      template <class T> T *push_zeroed();
      template <class T> T *push_array_zeroed( std::size_t n );
      template <class T> T *try_push_zeroed();
      template <class T> T *try_push_array_zeroed( std::size_t n );

      // Resizes the block at p, `old_size` bytes, to `new_size` bytes in place, when it is the
      // arena's last push (it ends at the position) and the new size fits (a growing arena
      // commits more if it must). True when it did; false changes nothing, and the caller
      // pushes a new block and copies. Shrinking the last block always succeeds. This is how
      // a collection grows without copying while nothing has been pushed after it.
      bool resize_last( void *p, std::size_t old_size, std::size_t new_size );

      std::size_t pos() const;
      std::size_t capacity() const;
      std::size_t high_water() const;       // the most bytes in use at any time since creation
      bool        pop( std::size_t bytes ); // ends the last `bytes` pushed; see arena_state

      // How many times the arena has been reset or released: a collection that keeps the count
      // from when it was made can check, under STYX_MEM_CHECK, that its memory is still valid.
      std::size_t reset_count() const;

      // Whether both refs push into the same arena: for functions that need their work memory
      // apart from their output.
      bool same_arena( const arena_ref &other ) const;

      private:
      arena_state *s_;
    };

    // An arena over memory the caller owns (a static buffer, the stack, memory from another
    // allocator). It never frees that memory and never grows; the whole buffer is usable.
    class buffer_arena {
      public:
      buffer_arena( void *memory, std::size_t bytes, memory_tracker *tracker = nullptr );
      ~buffer_arena(); // lets go of the buffer (and unpoisons it under STYX_MEM_POISON)
      buffer_arena( const buffer_arena & )            = delete;
      buffer_arena &operator=( const buffer_arena & ) = delete;
      buffer_arena( buffer_arena &&other ) noexcept;
      buffer_arena &operator=( buffer_arena &&other ) noexcept;

      void *push_bytes( std::size_t size, std::size_t align );
      void *try_push_bytes( std::size_t size, std::size_t align );
      void *push_bytes_zeroed( std::size_t size, std::size_t align );
      void *try_push_bytes_zeroed( std::size_t size, std::size_t align );

      // Typed pushes, as on arena_ref.
      template <class T> T *push();
      template <class T> T *push( const T &value );
      template <class T> T *push_array( std::size_t n );
      template <class T> T *push_array( const T *values, std::size_t n );
      template <class T> T *try_push();
      template <class T> T *try_push( const T &value );
      template <class T> T *try_push_array( std::size_t n );
      template <class T> T *try_push_array( const T *values, std::size_t n );
      template <class T> T *push_zeroed();
      template <class T> T *push_array_zeroed( std::size_t n );
      template <class T> T *try_push_zeroed();
      template <class T> T *try_push_array_zeroed( std::size_t n );

      std::size_t pos() const;
      std::size_t capacity() const;
      std::size_t high_water() const;       // the most bytes in use at any time since creation
      void        reset();                  // ends the lifetime of everything in it; O(1)
      bool        pop( std::size_t bytes ); // ends the last `bytes` pushed; see arena_state
      void        release(); // lets go of the buffer (the caller still owns it); then empty
                  operator arena_ref();

      private:
      arena_state s_;
    };

    // Where an arena's memory goes when it must sit at a known address: exactly `address`, which
    // must be a multiple of os::info().reserve_granularity (64 KiB on Windows, a page elsewhere)
    // and of the arena's alignment. The arena's first byte is then `address`. For memory that a
    // later run restores at the same address; os::reserve_at says which range is likely free.
    struct place_at {
      void *address;
    };

    struct placed_fixed_arena;
    struct placed_growing_arena;

    // An arena of `bytes` taken from the OS at creation (reserved and committed at once) and
    // given back by the destructor or release(). It never grows. The OS hands out whole pages,
    // so it takes `bytes` rounded up to the page size; capacity() is `bytes`. If the OS refuses
    // the memory, construction reports through STYX_MEM_FAIL and aborts.
    class fixed_arena {
      public:
      explicit fixed_arena( std::size_t bytes, memory_tracker *tracker = nullptr );
      // At `at.address`; an address in use or misaligned is reported through STYX_MEM_FAIL, then
      // abort, as any refusal. try_place reports it instead.
      fixed_arena( place_at at, std::size_t bytes, memory_tracker *tracker = nullptr );
      // As the constructor at an address, but a refusal returns an empty arena and placed false.
      static placed_fixed_arena try_place(
        place_at at, std::size_t bytes, memory_tracker *tracker = nullptr
      );
      ~fixed_arena();
      fixed_arena( const fixed_arena & )            = delete;
      fixed_arena &operator=( const fixed_arena & ) = delete;
      fixed_arena( fixed_arena &&other ) noexcept;
      fixed_arena &operator=( fixed_arena &&other ) noexcept;

      void *push_bytes( std::size_t size, std::size_t align );
      void *try_push_bytes( std::size_t size, std::size_t align );
      void *push_bytes_zeroed( std::size_t size, std::size_t align );
      void *try_push_bytes_zeroed( std::size_t size, std::size_t align );

      // Typed pushes, as on arena_ref.
      template <class T> T *push();
      template <class T> T *push( const T &value );
      template <class T> T *push_array( std::size_t n );
      template <class T> T *push_array( const T *values, std::size_t n );
      template <class T> T *try_push();
      template <class T> T *try_push( const T &value );
      template <class T> T *try_push_array( std::size_t n );
      template <class T> T *try_push_array( const T *values, std::size_t n );
      template <class T> T *push_zeroed();
      template <class T> T *push_array_zeroed( std::size_t n );
      template <class T> T *try_push_zeroed();
      template <class T> T *try_push_array_zeroed( std::size_t n );

      std::size_t pos() const;
      std::size_t capacity() const;
      std::size_t high_water() const; // the most bytes in use at any time since creation
      void        reset(); // ends the lifetime of everything in it; O(1), keeps the memory
      bool        pop( std::size_t bytes ); // ends the last `bytes` pushed; see arena_state
      void        release();                // gives the memory back to the OS now; then empty
                  operator arena_ref();

      private:
      explicit fixed_arena( const arena_state &s, memory_tracker *tracker );
      arena_state s_;
    };

    // fixed_arena::try_place's result: the arena, and whether it got its address (when not,
    // the arena is empty and holds no memory).
    struct placed_fixed_arena {
      fixed_arena arena;
      bool        placed;
    };

    // An arena over `cap` bytes of address space reserved from the OS at creation, committed as
    // it fills: `initial` bytes at creation, then at least `step` bytes at a time as pushes pass
    // the committed end. All three are the caller's choice, with no defaults: `initial` is what
    // the arena is expected to hold (so a known fill doesn't grow step by step), `cap` the most
    // it may ever hold. initial <= cap, and step > 0 when initial < cap.
    //
    // All sizes are in bytes, so they mean the same on every platform (pages are 4 KiB on x64,
    // 16 KiB on Apple Silicon, 64 KiB on some ARM Linux). The OS commits whole pages, so
    // `initial` and `step` are rounded up to the page size; that wastes nothing, since every
    // committed byte below `cap` can be pushed. A small step only costs more OS calls (one per
    // grow); committed pages take RAM only when first written. Bad sizes, or an OS that refuses the
    // reserve or the initial commit, are reported through STYX_MEM_FAIL, then abort. The memory
    // never moves, so pointers into it stay valid as it grows. Given back by the destructor or
    // release().
    class growing_arena {
      public:
      growing_arena(
        std::size_t initial, std::size_t step, std::size_t cap, memory_tracker *tracker = nullptr
      );
      // At `at.address` (see fixed_arena's); `cap` bytes from there are reserved.
      growing_arena(
        place_at at, std::size_t initial, std::size_t step, std::size_t cap,
        memory_tracker *tracker = nullptr
      );
      // As the constructor at an address, but a refusal by the OS returns an empty arena and
      // placed false (bad sizes still abort).
      static placed_growing_arena try_place(
        place_at at, std::size_t initial, std::size_t step, std::size_t cap,
        memory_tracker *tracker = nullptr
      );
      ~growing_arena();
      growing_arena( const growing_arena & )            = delete;
      growing_arena &operator=( const growing_arena & ) = delete;
      growing_arena( growing_arena &&other ) noexcept;
      growing_arena &operator=( growing_arena &&other ) noexcept;

      void *push_bytes( std::size_t size, std::size_t align );
      void *try_push_bytes( std::size_t size, std::size_t align );
      void *push_bytes_zeroed( std::size_t size, std::size_t align );
      void *try_push_bytes_zeroed( std::size_t size, std::size_t align );

      // Typed pushes, as on arena_ref.
      template <class T> T *push();
      template <class T> T *push( const T &value );
      template <class T> T *push_array( std::size_t n );
      template <class T> T *push_array( const T *values, std::size_t n );
      template <class T> T *try_push();
      template <class T> T *try_push( const T &value );
      template <class T> T *try_push_array( std::size_t n );
      template <class T> T *try_push_array( const T *values, std::size_t n );
      template <class T> T *push_zeroed();
      template <class T> T *push_array_zeroed( std::size_t n );
      template <class T> T *try_push_zeroed();
      template <class T> T *try_push_array_zeroed( std::size_t n );

      std::size_t pos() const;
      std::size_t capacity() const;
      std::size_t committed() const;  // bytes usable without another commit
      std::size_t high_water() const; // the most bytes in use at any time since creation
      void        reset();            // ends the lifetime of everything in it; O(1), keeps commits
      bool        pop( std::size_t bytes ); // ends the last `bytes` pushed; see arena_state
      void        reset_and_decommit(); // reset, and give the pages above `initial` back to the OS
      void        release();            // gives the memory back to the OS now; then empty
                  operator arena_ref();

      private:
      explicit growing_arena( const arena_state &s, memory_tracker *tracker );
      arena_state s_;
    };

    // growing_arena::try_place's result, as placed_fixed_arena.
    struct placed_growing_arena {
      growing_arena arena;
      bool          placed;
    };
  } // namespace mem
} // namespace styx

#include "arena.inl"
