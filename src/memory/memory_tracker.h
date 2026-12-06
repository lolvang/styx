#pragma once
#include <cstddef>

// Included by arena.h after arena_state: memory_tracker needs only a pointer to it.

namespace styx {
  namespace mem {
    struct arena_state;
    namespace helpers {
      struct tracker_list;
    }

    // One arena's numbers, in bytes, read when asked.
    struct arena_stats {
      std::size_t in_use;    // bytes pushed since the last reset (pos)
      std::size_t peak;      // the most in use at any time since creation (exact)
      std::size_t committed; // bytes committed from the OS and usable (0 for a buffer arena)
      std::size_t reserved;  // bytes of address space reserved from the OS (0 for a buffer arena)
    };

    // The sums over a tracker's arenas, from its last update(). The sums are exact at the moment
    // of the update; their _peak fields are the largest sums seen by any update so far, so a
    // peak that rises and falls between two updates is missed. `peaks` is the sum of the arenas'
    // own exact peaks: at least the true peak of `in_use`, more if the arenas peaked at
    // different times.
    struct memory_report {
      std::size_t arenas;
      std::size_t in_use, in_use_peak;
      std::size_t peaks;
      std::size_t committed, committed_peak;
      std::size_t reserved, reserved_peak;
    };

    // Memory statistics for a set of arenas, by polling: the arenas count nothing, and update()
    // reads each tracked arena's position, committed and reserved bytes and its peak. Give a
    // tracker to an arena's constructor (the optional last parameter) to track it; several
    // trackers give usage per subsystem. An arena is in at most one tracker, keeps its place
    // through moves (a moved-to arena takes the moved-from one's place; move assignment drops
    // the target's old arena from its tracker), and leaves on destruction or release().
    //
    // The tracked arenas form a list through their own states (an intrusive doubly linked list,
    // arena_link), so a tracker allocates nothing and can live anywhere, the stack included. It
    // can't be copied. A move hands its arenas and last report to the new tracker (it walks the
    // list to point each arena at it) and leaves the old one empty; move assignment first lets go
    // of the target's own arenas. So a struct holding a tracker and its arenas can be moved
    // (declare the tracker before the arenas: their constructors use it). Destroying a tracker
    // first leaves its arenas untracked and usable.
    //
    // Threads: update(), and every construction, move, release and destruction of the tracked
    // arenas, happen on one thread. Pushes, resets and grows may happen on any thread (one at a
    // time per arena, as always) while update() runs: the arenas write what it reads with
    // relaxed atomic stores, and it reads with relaxed atomic loads, so a push costs the same
    // as without tracking.
    class memory_tracker {
      public:
      memory_tracker() = default;
      ~memory_tracker();
      memory_tracker( const memory_tracker & )            = delete;
      memory_tracker &operator=( const memory_tracker & ) = delete;
      memory_tracker( memory_tracker &&other ) noexcept;
      memory_tracker &operator=( memory_tracker &&other ) noexcept;

      // Reads every tracked arena, updates the report and returns it.
      const memory_report &update();
      // The report of the last update() (all zeros before the first).
      const memory_report &report() const { return last_; }
      // Calls f( const arena_stats & ) for each tracked arena, read now.
      template <class F> void for_each( F f ) const;

      private:
      friend struct helpers::tracker_list;
      arena_state  *head_ = nullptr;
      memory_report last_ = {};
    };
  } // namespace mem
} // namespace styx
