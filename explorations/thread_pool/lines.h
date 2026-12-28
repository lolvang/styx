// What it takes to move cache lines between two cores, without any pool: the least that handing
// over work can cost.
#pragma once
#include <algorithm>
#include <cstdio>

#include "threads.h"

#if defined( _WIN32 )
extern "C" {
__declspec( dllimport ) void *__stdcall GetCurrentProcess( void );
__declspec( dllimport ) int __stdcall   GetProcessAffinityMask(
  void *process, unsigned long long *own, unsigned long long *all
);
__declspec( dllimport ) unsigned long long __stdcall SetThreadAffinityMask(
  void *thread, unsigned long long mask
);
}
#endif

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( push )
#pragma warning( disable : 4324 ) // padded for its alignment, as it should be
#endif

namespace lines {
  using namespace styx;

#if defined( _WIN32 )
  inline unsigned long long own_cpus() {
    unsigned long long own = 0, all = 0;
    GetProcessAffinityMask( GetCurrentProcess(), &own, &all );
    return own;
  }
  // Keeps the calling thread on the nth CPU the process may use. Two in a row share a core on the
  // machine this was measured on.
  inline void stay_on( uint32 n ) {
    unsigned long long left = own_cpus();
    for( uint32 i = 0; i < n; ++i ) {
      left &= left - 1;
    }
    SetThreadAffinityMask( GetCurrentThread(), left & ( ~left + 1 ) );
  }
  inline void stay_anywhere() { SetThreadAffinityMask( GetCurrentThread(), own_cpus() ); }
#else
  inline void stay_on( uint32 ) {}
  inline void stay_anywhere() {}
#endif

  constexpr uint32 most_lines = 32;

  struct alignas( 64 ) one_line {
    std::atomic<uint32> turn;
    uint32              value;
    one_line           *next;
  };

  enum reading : uint32 {
    reading_nothing, // only the line with the turn
    reading_chain,   // each line tells where the next is
    reading_known,   // the addresses are known from the start
  };

  struct exchange {
    alignas( 64 ) std::atomic<uint32> there;
    alignas( 64 ) std::atomic<uint32> back;
    one_line *all[most_lines]; // spread out, so that nothing guesses them
    reading   how;
    uint32    count, rounds, cpu;
    uint32    sum;
  };

  inline void answer( exchange *e ) {
    stay_on( e->cpu );
    for( uint32 round = 1; round <= e->rounds; ++round ) {
      while( e->there.load( std::memory_order_acquire ) != round ) {
      }
      uint32 sum = 0;
      if( e->how == reading_chain ) {
        for( one_line *l = e->all[0]; l != nullptr; l = l->next ) {
          sum += l->value;
        }
      } else if( e->how == reading_known ) {
        for( uint32 i = 0; i < e->count; ++i ) {
          sum += e->all[i]->value;
        }
      }
      e->sum += sum;
      e->back.store( round, std::memory_order_release );
    }
  }

  // ns per round trip in which the other core reads `count` lines that this one has just written.
  inline fp64 time_trips( reading how, uint32 count, uint32 cpu, mem::arena_ref arena ) {
    const usize    mark = arena.pos();
    exchange      *e    = new( arena.push_bytes( sizeof( exchange ), 64 ) ) exchange();
    unsigned char *room =
      static_cast<unsigned char *>( arena.push_bytes( most_lines * 4096, 4096 ) );
    for( uint32 i = 0; i < most_lines; ++i ) { // one per page, in no order
      const uint32 page = i * 13 % most_lines;
      e->all[i]         = new( room + page * 4096 + i * 29 % 64 * 64 ) one_line();
    }
    for( uint32 i = 0; i + 1 < count; ++i ) {
      e->all[i]->next = e->all[i + 1];
    }
    e->how    = how;
    e->count  = count;
    e->cpu    = cpu;
    e->rounds = 5 * 20000;
    stay_on( 0 );
    std::thread  other( answer, e );
    timer::Timer clock;
    fp64         best  = 1e9;
    uint32       round = 0;
    for( uint32 sample = 0; sample < 5; ++sample ) {
      clock.tick();
      for( uint32 i = 0; i < 20000; ++i ) {
        ++round;
        for( uint32 k = 0; k < count; ++k ) {
          e->all[k]->value = round;
        }
        e->there.store( round, std::memory_order_release );
        while( e->back.load( std::memory_order_acquire ) != round ) {
        }
      }
      best = std::min( best, clock.tick() / 20000 );
    }
    other.join();
    stay_anywhere();
    arena.pop( arena.pos() - mark );
    return best * 1e9;
  }

  inline void measure_floor( mem::arena_ref arena ) {
    std::printf(
      "\n0. There and back between two CPUs, ns (lower is better): one line, and with more that "
      "the first CPU has just written\n"
    );
    std::printf(
      "%-12s %9s %13s %13s %13s %13s\n", "", "one line", "4, a chain", "4, known", "16, a chain",
      "16, known"
    );
    for( uint32 cpu : { 1u, 2u } ) {
      std::printf(
        "%-12s %9.0f", cpu == 1 ? "same core" : "other core",
        time_trips( reading_nothing, 0, cpu, arena )
      );
      for( uint32 count : { 4u, 16u } ) {
        std::printf(
          " %13.0f %13.0f", time_trips( reading_chain, count, cpu, arena ),
          time_trips( reading_known, count, cpu, arena )
        );
      }
      std::printf( "\n" );
    }
  }

  // ---- One line per thread, or one for the two threads of a core ----

  struct alignas( 64 ) core_line {
    uint32              what[8];
    std::atomic<uint32> turn;
    std::atomic<uint32> done[2];
  };
  struct team {
    core_line all[most_lines];
    uint32    rounds;
    bool      by_core;
  };
  inline void team_member( team *t, uint32 i ) { // threads 2k and 2k + 1 share a core
    stay_on( i );
    core_line           &l    = t->all[t->by_core ? i / 2 : i];
    std::atomic<uint32> &done = l.done[t->by_core ? i % 2 : 0];
    uint32               sum  = 0;
    for( uint32 round = 1; round <= t->rounds; ++round ) {
      while( l.turn.load( std::memory_order_acquire ) != round ) {
        trial::pause();
      }
      for( uint32 w : l.what ) {
        sum += w;
      }
      done.store( round + ( sum & 0 ), std::memory_order_release );
    }
  }
  // ns to tell `threads` - 1 others something and hear from all.
  inline fp64 time_team( bool by_core, uint32 threads, mem::arena_ref arena ) {
    const usize mark = arena.pos();
    team       *t    = new( arena.push_bytes( sizeof( team ), 64 ) ) team();
    t->rounds        = 5 * 10000;
    t->by_core       = by_core;
    stay_on( 0 );
    std::thread others[most_lines];
    for( uint32 i = 1; i < threads; ++i ) {
      others[i] = std::thread( team_member, t, i );
    }
    timer::Timer clock;
    fp64         best  = 1e9;
    uint32       round = 0;
    const uint32 count = by_core ? ( threads + 1 ) / 2 : threads;
    for( uint32 sample = 0; sample < 5; ++sample ) {
      clock.tick();
      for( uint32 k = 0; k < 10000; ++k ) {
        ++round;
        for( uint32 i = by_core ? 0 : 1; i < count; ++i ) {
          for( uint32 &w : t->all[i].what ) {
            w = round;
          }
          t->all[i].turn.store( round, std::memory_order_release );
        }
        for( uint32 i = 1; i < threads; ++i ) {
          const std::atomic<uint32> &done = by_core ? t->all[i / 2].done[i % 2] : t->all[i].done[0];
          while( done.load( std::memory_order_acquire ) != round ) {
            trial::pause();
          }
        }
      }
      best = std::min( best, clock.tick() / 10000 );
    }
    for( uint32 i = 1; i < threads; ++i ) {
      others[i].join();
    }
    stay_anywhere();
    arena.pop( arena.pos() - mark );
    return best * 1e9;
  }
  inline void measure_per_core( mem::arena_ref arena ) {
    std::printf(
      "\n0. Without a pool, each thread on its own CPU: there and back, ns (lower is "
      "better)\n%-20s %8s %8s %8s\n",
      "threads", "4", "8", "16"
    );
    for( bool by_core : { false, true } ) {
      std::printf( "%-20s", by_core ? "a line per core" : "a line per thread" );
      for( uint32 threads : { 4u, 8u, 16u } ) {
        std::printf( " %8.0f", time_team( by_core, threads, arena ) );
      }
      std::printf( "\n" );
    }
  }
} // namespace lines

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( pop )
#endif
