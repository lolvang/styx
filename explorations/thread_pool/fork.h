// A pool where a job stays with the thread that made it until somebody asks. See README.md.
//
// Each thread has a stack of jobs. The lower ones are shared, and idle threads take the lowest of
// them. The upper ones are private: their owner runs them without telling anyone. An idle thread
// that finds nothing shared leaves a request, and the owner sees it at its next fork and shares
// half of what it has. After Lace (Van Dijk, Van de Pol), which does this in C.
#pragma once
#include <cstring>
#include <new>
#include <type_traits>

#include "threads.h"

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( push )
#pragma warning( disable : 4324 ) // padded for its alignment, as it should be
#endif

namespace forks {
  using namespace styx;

  struct pool;
  struct worker;

  constexpr uint32 most_jobs = 1024; // on one thread's stack; one beyond that is run at once
  constexpr usize  job_room  = 48;   // bytes for the closure

  enum job_state : uint32 {
    job_waiting,
    job_done,
    job_taken, // plus the index of the thread that has it
  };

  struct alignas( 64 ) job {
    std::atomic<uint32> state;
    void ( *run )( void *what, worker &me );
    alignas( 8 ) unsigned char what[job_room];
  };
  static_assert( sizeof( job ) == 64, "one trip" );

  // What others see of a thread.
  struct alignas( 64 ) shared_jobs {
    // The first job that nobody has taken, and in the upper half the end of the shared ones.
    std::atomic<uint64> ends;
  };
  struct alignas( 64 ) request {
    std::atomic<uint32> on;
  };

  struct worker {
    pool    *of;
    uint32   index;
    uint32   count; // jobs on its stack
    uint32   split; // the shared ones end here, as in `ends`
    uint32   last;  // whom it took from last
    job     *stack;
    request *asked; // its own
  };

  struct pool_options {
    uint32          threads = 0; // with the one that asks; 0: as many as the machine has
    fp64            spin    = 5e-5;
    trial::priority level   = trial::priority_normal;
  };

  struct pool {
    worker       outside;
    pool_options options;
    uint32       threads;

    alignas( 64 ) std::atomic<uint32> bell; // threads sleep on it
    alignas( 64 ) std::atomic<uint32> sleepers;
    std::atomic<bool> awake;
    std::atomic<bool> ending;

    job         *jobs;
    shared_jobs *shared;
    request     *requests;
    std::thread *running;

    pool( mem::arena_ref arena, const pool_options &o );
    ~pool();
    pool( const pool & )            = delete;
    pool &operator=( const pool & ) = delete;
  };

  inline uint64 ends_of( uint32 first, uint32 end ) { return uint64( end ) << 32 | first; }

  // ---- Sharing ----

  inline void wake_some( pool &p ) {
    if( p.sleepers.load( std::memory_order_seq_cst ) != 0 ) {
      p.bell.fetch_add( 1, std::memory_order_seq_cst );
      trial::wake_one( &p.bell );
    }
  }

  // Shares the lower half of the private jobs, or all.
  inline void share( worker &me, bool all ) {
    pool        &p      = *me.of;
    const uint32 shares = all ? me.count - me.split : ( me.count - me.split + 1 ) / 2;
    if( shares == 0 ) {
      return;
    }
    me.split += shares;
    // Those who sleep have asked too, and go on asking.
    me.asked->on
      .store( p.sleepers.load( std::memory_order_relaxed ) != 0, std::memory_order_relaxed );
    p.shared[me.index].ends.fetch_add( uint64( shares ) << 32, std::memory_order_seq_cst );
    wake_some( p );
  }

  // Takes a job of thread i and runs it.
  inline bool take_from( worker &me, uint32 i ) {
    pool                &p    = *me.of;
    std::atomic<uint64> &e    = p.shared[i].ends;
    uint64               seen = e.load( std::memory_order_seq_cst );
    if( uint32( seen ) >= uint32( seen >> 32 ) ) {
      if( p.requests[i].on.load( std::memory_order_relaxed ) == 0 ) {
        p.requests[i].on.store( 1, std::memory_order_relaxed );
      }
      return false;
    }
    if( !e.compare_exchange_strong( seen, seen + 1, std::memory_order_seq_cst ) ) {
      return false;
    }
    job &j = p.jobs[i * most_jobs + uint32( seen )];
    j.state.store( job_taken + me.index, std::memory_order_relaxed );
    me.last = i;
    if( uint32( seen ) + 1 < uint32( seen >> 32 ) ) {
      wake_some( p ); // there is more, so the woken wake others
    }
    alignas( 8 ) unsigned char what[job_room];
    std::memcpy( what, j.what, job_room );
    j.run( what, me );
    j.state.store( job_done, std::memory_order_release );
    return true;
  }

  // ---- Fork and join ----

  // Puts a job on the stack. f is copied, called with a worker, and may use anything the caller
  // keeps until the join. False when the stack is full, and nothing was done.
  template <class F> inline bool fork( worker &me, const F &f ) {
    static_assert(
      sizeof( F ) <= job_room && std::is_trivially_copyable<F>::value, "capture less, or a pointer"
    );
    if( me.count == most_jobs ) {
      return false;
    }
    job &j = me.stack[me.count++];
    j.state.store( job_waiting, std::memory_order_relaxed );
    j.run = []( void *what, worker &by ) { ( *static_cast<F *>( what ) )( by ); };
    new( j.what ) F( f );
    if( me.asked->on.load( std::memory_order_relaxed ) != 0 ) {
      share( me, false );
    }
    return true;
  }

  // Takes the last job off the stack. True when it is for the caller to run, false when another
  // thread has done it. While that one is at it, this one takes jobs of that thread only: they are
  // parts of what it waits for.
  inline bool join( worker &me ) {
    const uint32 at = me.count - 1;
    if( at >= me.split ) {
      me.count = at;
      return true;
    }
    pool                &p    = *me.of;
    std::atomic<uint64> &e    = p.shared[me.index].ends;
    uint64               seen = e.load( std::memory_order_acquire );
    while( uint32( seen ) <= at ) { // nobody has it: it and half of the others are private again
      const uint32 first = uint32( seen ), end = first + ( at - first ) / 2;
      if( e.compare_exchange_weak( seen, ends_of( first, end ), std::memory_order_acq_rel ) ) {
        me.split = end;
        me.count = at;
        return true;
      }
    }
    job   &j     = me.stack[at];
    uint32 state = j.state.load( std::memory_order_acquire );
    while( state != job_done ) {
      if( state < job_taken || !take_from( me, state - job_taken ) ) {
        trial::pause();
      }
      state = j.state.load( std::memory_order_acquire );
    }
    // All shared ones were taken, so nobody changes this now. The job kept its place until here, as
    // those taken above may have forked too.
    me.count = at;
    me.split = at;
    e.store( ends_of( at, at ), std::memory_order_release );
    return false;
  }

  // Runs a and b, b on another thread if one asks for it. Both are called with a worker.
  template <class A, class B> inline void both( worker &me, const A &a, const B &b ) {
    const bool forked = fork( me, b );
    a( me );
    if( !forked || join( me ) ) {
      b( me );
    }
  }

  // body( from, to, worker ) over the range, `bite` at a time. When another thread asks, it gets
  // half of what is left. `spread`: gives each thread a part from the start.
  template <class B>
  void loop( worker &me, uint32 from, uint32 to, uint32 bite, const B &body, bool spread = false ) {
    const B *b      = &body;
    uint32   forked = 0;
    if( spread && to - from > bite ) {
      const uint32 parts = me.of->threads, first = from, all = to - from;
      for( uint32 k = parts - 1; k > 0; --k ) {
        const uint32 at   = first + uint32( uint64( all ) * k / parts );
        const auto   part = [b, at, to, bite]( worker &by ) { loop( by, at, to, bite, *b ); };
        if( at < to && at > from && me.count < most_jobs ) {
          job &j = me.stack[me.count++];
          j.state.store( job_waiting, std::memory_order_relaxed );
          j.run = []( void *what, worker &by ) {
            ( *static_cast<decltype( part ) *>( what ) )( by );
          };
          new( j.what ) decltype( part )( part );
          ++forked;
          to = at;
        }
      }
      share( me, true );
    }
    while( from < to ) {
      const uint32 end = to - from < bite ? to : from + bite;
      if( to - end > bite && me.asked->on.load( std::memory_order_relaxed ) != 0 ) {
        const uint32 middle = end + ( to - end ) / 2;
        if( fork( me, [b, middle, to, bite]( worker &by ) {
              loop( by, middle, to, bite, *b );
            } ) ) {
          ++forked;
          to = middle;
        }
      }
      body( from, end, me );
      from = end;
    }
    for( ; forked != 0; --forked ) {
      const uint32 at = me.count - 1;
      if( join( me ) ) {
        // its place may be used again by what it forks itself
        alignas( 8 ) unsigned char what[job_room];
        std::memcpy( what, me.stack[at].what, job_room );
        me.stack[at].run( what, me );
      }
    }
  }

  // ---- The threads ----

  inline void work( pool *p, uint32 index ) {
    trial::set_priority( p->options.level );
    worker            me = { p, index, 0, 0, 0, p->jobs + index * most_jobs, p->requests + index };
    trial::spin_clock c;
    while( !p->ending.load( std::memory_order_acquire ) ) {
      bool did = take_from( me, me.last );
      if( !did ) { // another one next time
        me.last = ( me.last + 1 ) % p->threads;
        me.last = me.last == index ? ( me.last + 1 ) % p->threads : me.last;
      }
      if( did ) {
        c = trial::spin_clock();
        continue;
      }
      // To look disturbs the one looked at, and all others who look there. 7 pauses more made a
      // single job among 16 threads take a fifth of the time.
      for( uint32 i = 0; i < 7; ++i ) {
        trial::pause();
      }
      if( c.turn( p->options.spin ) || p->awake.load( std::memory_order_relaxed ) ) {
        continue;
      }
      // Asks everyone, says that it sleeps, and looks once more. One who shares does the opposite.
      const uint32 seen = p->bell.load( std::memory_order_seq_cst );
      p->sleepers.fetch_add( 1, std::memory_order_seq_cst );
      bool found = p->ending.load( std::memory_order_seq_cst ) || p->awake.load();
      for( uint32 i = 0; i < p->threads; ++i ) {
        p->requests[i].on.store( 1, std::memory_order_relaxed );
        const uint64 e = p->shared[i].ends.load( std::memory_order_seq_cst );
        found          = found || uint32( e ) < uint32( e >> 32 );
      }
      if( !found ) {
        trial::sleep_on( p->bell, seen );
      }
      p->sleepers.fetch_sub( 1, std::memory_order_seq_cst );
      c = trial::spin_clock();
    }
  }

  inline void keep_awake( pool &p, bool on ) {
    p.awake.store( on, std::memory_order_seq_cst );
    if( on ) {
      p.bell.fetch_add( 1, std::memory_order_seq_cst );
      trial::wake_all( &p.bell );
    }
  }

  template <class T> T *lines_for( usize count, mem::arena_ref arena ) {
    T *all = static_cast<T *>( arena.push_bytes_zeroed( count * sizeof( T ), 128 ) );
    for( usize i = 0; i < count; ++i ) {
      new( all + i ) T();
    }
    return all;
  }

  inline pool::pool( mem::arena_ref arena, const pool_options &o )
  : options( o ), threads( o.threads != 0 ? o.threads : std::thread::hardware_concurrency() ),
    bell( 0 ), sleepers( 0 ), awake( false ), ending( false ) {
    jobs     = lines_for<job>( usize( threads ) * most_jobs, arena );
    shared   = lines_for<shared_jobs>( threads, arena );
    requests = lines_for<request>( threads, arena );
    outside  = worker{ this, 0, 0, 0, 0, jobs, requests };
    running  = static_cast<std::thread *>(
      arena.push_bytes( threads * sizeof( std::thread ), alignof( std::thread ) )
    );
    for( uint32 i = 1; i < threads; ++i ) {
      new( running + i ) std::thread( work, this, i );
    }
  }

  inline pool::~pool() {
    ending.store( true, std::memory_order_seq_cst );
    bell.fetch_add( 1, std::memory_order_seq_cst );
    trial::wake_all( &bell );
    for( uint32 i = 1; i < threads; ++i ) {
      running[i].join();
      running[i].~thread();
    }
  }
} // namespace forks

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( pop )
#endif
