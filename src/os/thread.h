#pragma once
#include <atomic>

#include "../types/types.h"

namespace styx {
  // The thread calls styx::thr's pool is built on: starting threads, putting them to sleep until
  // there is something to do, and their priority.
  namespace os {
    // ---- Threads ----

    // A thread that runs fn( data ). It must stay at its address from start_thread until
    // join_thread, as the new thread reads fn and data from it.
    struct thread {
      void ( *fn )( void *data );
      void   *data;
      uintptr handle; // the OS's
    };

    // Starts t.fn( t.data ) on a thread of its own. False when the OS gives no more threads. Every
    // thread started must be joined.
    bool start_thread( thread &t );

    // Waits until t's function has returned.
    void join_thread( thread &t );

    // How many threads can run at once: the logical CPUs this process may use, at least 1.
    uint32 cpu_count();

    enum priority : uint32 {
      priority_normal,
      priority_low,  // for work that nobody waits for: gives way to normal threads
      priority_high, // on Linux only with the right to it, otherwise it stays normal
    };

    // The priority of the thread that calls it. Does nothing on macOS.
    void set_priority( priority p );

    // Tells the CPU that this thread is in a loop that waits for another one: some tens of
    // cycles in which it leaves the core to the thread it shares it with.
    void pause();

    // ---- Sleeping ----

    // Counts posts. Each lets one thread through: one that sleeps in wait, or the next to call
    // it. To wake many threads it is the cheapest call there is on Windows, 13 us until 15 of them
    // run where waking an address takes 23 (explorations/thread_pool). Starts at 0.
    struct semaphore {
      semaphore();
      ~semaphore(); // nobody may be waiting, or still inside post
      semaphore( const semaphore & )            = delete;
      semaphore &operator=( const semaphore & ) = delete;

      // Sleeps until there is a post to take.
      void wait();
      void post( uint32 count );

      uintptr             handle; // the OS's; not used on Linux
      std::atomic<uint32> posts;  // only used on Linux
    };
  } // namespace os
} // namespace styx

#include "thread.inl"
