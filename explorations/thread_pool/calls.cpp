// Windows' own thread calls against C++'s: starting threads, ways to wake many that sleep, and
// telling Windows where to run them. See README.md.
#include <cstdio>
#if !defined( _WIN32 )
int main() {
  std::printf( "only for Windows\n" );
  return 0;
}
#else
#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( disable : 4324 ) // padded for its alignment, as it should be
#endif
#include "../compiler.h"
#include "lines.h"
#include "pool.h"
#include <algorithm>
#include <condition_variable>
#include <mutex>
#include <process.h>
extern "C" {
__declspec( dllimport ) unsigned long __stdcall SetThreadIdealProcessor( void *, unsigned long );
__declspec( dllimport ) int __stdcall           SetThreadSelectedCpuSets(
  void *, const unsigned long *, unsigned long
);
__declspec( dllimport ) int __stdcall SetThreadInformation( void *, int, void *, unsigned long );
}
using namespace styx;
unsigned long __stdcall raw( void * ) { return 0; }
unsigned __stdcall      crt( void * ) { return 0; }
fp64                    mid( fp64 *t, uint32 n ) {
  std::sort( t, t + n );
  return t[n / 2];
}
void busy( fp64 s ) {
  timer::Timer c;
  for( fp64 w = 0; w < s; w += c.tick() ) {
    trial::pause();
  }
}

enum kind {
  shared_address,
  own_address,
  chain,
  semaphore,
  sem_relay,
  sem_two,
  addr_relay,
  condition,
  kinds
};
const char *names[] = { "one address, wake all",    "an address each",
                        "an address each, chain",   "semaphore",
                        "semaphore, 1st wakes all", "semaphore, each wakes 2",
                        "address, 1st wakes all",   "std::condition_variable" };
struct alignas( 64 ) cell {
  std::atomic<uint32> v;
};
struct ctx {
  cell                    left;
  kind                    k;
  uint32                  n;
  void                   *sem;
  cell                    bell, answers, closed, own[32];
  std::atomic<bool>       end;
  std::mutex              m;
  std::condition_variable cv;
  uint32                  round_cv;
};
void wake_place( ctx &c, uint32 i, uint32 round ) {
  if( i < c.n ) {
    c.own[i].v.store( round );
    trial::wake_one( &c.own[i].v );
  }
}
void sleeper( ctx *c, uint32 i ) {
  for( uint32 round = 1;; ++round ) {
    if( c->k == shared_address ) {
      while( c->bell.v.load() != round ) {
        trial::sleep_on( c->bell.v, round - 1 );
      }
    } else if( c->k == own_address || c->k == chain ) {
      while( c->own[i].v.load() != round ) {
        trial::sleep_on( c->own[i].v, round - 1 );
      }
      if( c->k == chain ) {
        wake_place( *c, 2 * i + 2, round );
        wake_place( *c, 2 * i + 3, round );
      }
    } else if( c->k == semaphore ) {
      WaitForSingleObject( c->sem, 0xffffffffu );
    } else if( c->k == sem_relay || c->k == sem_two ) {
      WaitForSingleObject( c->sem, 0xffffffffu );
      if( !c->end.load() ) {
        uint32 l = c->left.v.load(), take;
        do {
          take = c->k == sem_relay ? l : std::min( l, 2u );
        } while( take != 0 && !c->left.v.compare_exchange_weak( l, l - take ) );
        if( take != 0 ) {
          ReleaseSemaphore( c->sem, long( take ), nullptr );
        }
      }
    } else if( c->k == addr_relay ) {
      if( i == 0 ) {
        while( c->own[0].v.load() != round ) {
          trial::sleep_on( c->own[0].v, round - 1 );
        }
        c->bell.v.store( round );
        trial::wake_all( &c->bell.v );
      } else {
        while( c->bell.v.load() != round ) {
          trial::sleep_on( c->bell.v, round - 1 );
        }
      }
    } else {
      std::unique_lock<std::mutex> l( c->m );
      while( c->round_cv != round ) {
        c->cv.wait( l );
      }
    }
    if( c->end.load() ) {
      return;
    }
    c->answers.v.fetch_add( 1 );
    while( c->closed.v.load() != round ) {
      trial::pause();
    }
  }
}
void ring( ctx &c, uint32 round ) {
  if( c.k == shared_address ) {
    c.bell.v.store( round );
    trial::wake_all( &c.bell.v );
  }
  if( c.k == own_address ) {
    for( uint32 i = 0; i < c.n; ++i ) {
      wake_place( c, i, round );
    }
  }
  if( c.k == chain ) {
    wake_place( c, 0, round );
    wake_place( c, 1, round );
  }
  if( c.k == semaphore ) {
    ReleaseSemaphore( c.sem, long( c.n ), nullptr );
  }
  if( c.k == sem_relay ) {
    c.left.v.store( c.n - 1 );
    ReleaseSemaphore( c.sem, 1, nullptr );
  }
  if( c.k == sem_two ) {
    const uint32 f = std::min( c.n, 2u );
    c.left.v.store( c.n - f );
    ReleaseSemaphore( c.sem, long( f ), nullptr );
  }
  if( c.k == addr_relay ) {
    wake_place( c, 0, round );
  }
  if( c.k == condition ) {
    {
      std::lock_guard<std::mutex> l( c.m );
      c.round_cv = round;
    }
    c.cv.notify_all();
  }
}
void wakes() {
  std::printf(
    "\n2. Waking threads that sleep: us until the call returns / the first runs / all run "
    "(medians)\n%-26s",
    ""
  );
  for( uint32 n : { 1u, 7u, 15u } ) {
    std::printf( "   %2u threads             ", n );
  }
  std::printf( "\n" );
  for( uint32 k = 0; k < kinds; ++k ) {
    std::printf( "%-26s", names[k] );
    for( uint32 n : { 1u, 7u, 15u } ) {
      static ctx c;
      c.~ctx();
      new( &c ) ctx();
      c.k   = kind( k );
      c.n   = n;
      c.sem = CreateSemaphoreA( nullptr, 0, 1000, nullptr );
      std::thread t[32];
      for( uint32 i = 0; i < n; ++i ) {
        t[i] = std::thread( sleeper, &c, i );
      }
      static fp64 a[1500], b[1500], d[1500];
      uint32      round = 0;
      for( uint32 s = 0; s < 1500; ++s ) {
        busy( 1.5e-4 );
        c.answers.v.store( 0 );
        ++round;
        timer::Timer clock;
        ring( c, round );
        a[s] = clock.tick();
        b[s] = a[s];
        while( c.answers.v.load() == 0 ) {
          trial::pause();
        }
        b[s] += clock.tick();
        d[s] = b[s];
        while( c.answers.v.load() != n ) {
          trial::pause();
        }
        d[s] += clock.tick();
        c.closed.v.store( round );
      }
      busy( 1e-3 );
      c.end.store( true );
      ++round;
      if( c.k == chain ) {
        for( uint32 i = 0; i < n; ++i ) {
          wake_place( c, i, round );
        }
      } else if( c.k == sem_relay || c.k == sem_two ) {
        ReleaseSemaphore( c.sem, long( n ), nullptr );
      } else {
        ring( c, round );
      }
      for( uint32 i = 0; i < n; ++i ) {
        t[i].join();
      }
      CloseHandle( c.sem );
      std::printf(
        " %7.1f %7.1f %7.1f ", mid( a, 1500 ) * 1e6, mid( b, 1500 ) * 1e6, mid( d, 1500 ) * 1e6
      );
    }
    std::printf( "\n" );
    std::fflush( stdout );
  }
}
void make() {
  static fp64 t[1000];
  std::printf( "1. Start a thread and join it, us (median)\n" );
  for( int k = 0; k < 3; ++k ) {
    for( fp64 &x : t ) {
      timer::Timer c;
      if( k == 0 ) {
        std::thread h( [] {} );
        h.join();
      }
      if( k == 1 ) {
        void *h =
          reinterpret_cast<void *>( _beginthreadex( nullptr, 0, crt, nullptr, 0, nullptr ) );
        WaitForSingleObject( h, ~0u );
        CloseHandle( h );
      }
      if( k == 2 ) {
        void *h = CreateThread( nullptr, 0, raw, nullptr, 0, nullptr );
        WaitForSingleObject( h, ~0u );
        CloseHandle( h );
      }
      x = c.tick();
    }
    std::printf(
      "%-20s %.1f\n",
      k == 0 ? "std::thread" :
      k == 1 ? "_beginthreadex" :
               "CreateThread",
      mid( t, 1000 ) * 1e6
    );
  }
}
uint32 cpu_for( uint32 index ) { // a core each first, then the cores' second threads
  unsigned long long left = lines::own_cpus();
  uint32             all[64], n = 0;
  for( uint32 i = 0; i < 64; ++i ) {
    if( left >> i & 1 ) {
      all[n++] = i;
    }
  }
  index %= n;
  return index < n / 2 ? all[index * 2] : all[( index - n / 2 ) * 2 + 1];
}
void pin( uint32 i ) { SetThreadAffinityMask( GetCurrentThread(), 1ull << cpu_for( i ) ); }
void ideal( uint32 i ) { SetThreadIdealProcessor( GetCurrentThread(), cpu_for( i ) ); }
void sets( uint32 i ) {
  unsigned long id = 0x100 + cpu_for( i );
  if( !SetThreadSelectedCpuSets( GetCurrentThread(), &id, 1 ) ) {
    std::printf( "sets failed\n" );
  }
}
void qos( uint32 ) {
  unsigned long s[3] = { 1, 1, 0 };
  if( !SetThreadInformation( GetCurrentThread(), 3, s, 12 ) ) {
    std::printf( "qos failed\n" );
  }
}
void   high( uint32 ) { SetThreadPriority( GetCurrentThread(), 2 ); }
fp64   turn_time;
uint64 turn( uint64 x, uint32 n ) {
  for( uint32 i = 0; i < n; ++i ) {
    x = styx::helpers::mix( x );
  }
  return x;
}
struct ld {
  uint32  turns;
  uint64 *out;
};
void items( void *v, uint32 a, uint32 b, trial::worker & ) {
  const ld d = *static_cast<ld *>( v );
  for( uint32 i = a; i < b; ++i ) {
    d.out[i] = turn( i + 1, d.turns );
  }
}
void places( mem::arena_ref arena, uint32 others ) {
  std::printf(
    "\n3. Bursts of 200 loops of 20 us after 300 us of sleep, %u other busy threads: median us per "
    "loop, and the slowest tenth of bursts\n%-22s %18s %18s\n",
    others, "", "8 threads", "16 threads"
  );
  struct way {
    const char *n;
    void ( *f )( uint32 );
  } ways[] = { { "as they come", nullptr }, { "tied to a CPU", pin }, { "ideal processor", ideal },
               { "a CPU set each", sets },  { "high QoS", qos },      { "high priority", high } };
  std::atomic<bool> stop( false );
  std::thread       o[8];
  for( uint32 i = 0; i < others; ++i ) {
    o[i] = std::thread( [&stop] {
      uint64 x = 1;
      while( !stop.load() ) {
        x = turn( x, 1000 );
      }
      keep_value( x );
    } );
  }
  uint64 *out = static_cast<uint64 *>( arena.push_bytes( 4096, 64 ) );
  for( const way &w : ways ) {
    std::printf( "%-22s", w.n );
    for( uint32 n : { 8u, 16u } ) {
      static fp64 t[400];
      uint32      k = 0;
      for( uint32 pools = 0; pools < 8; ++pools ) {
        const usize mark = arena.pos();
        {
          trial::pool_options po;
          po.threads  = n;
          po.at_start = w.f;
          trial::pool p( arena, po );
          const ld    d = { uint32( 20e-6 / 512 / turn_time ), out };
          for( uint32 b = 0; b < 25; ++b ) {
            busy( 3e-4 );
            timer::Timer c;
            for( uint32 l = 0; l < 200; ++l ) {
              trial::run_pieces( p.outside, items, d, 512, 512 / n );
            }
            t[k++] = c.tick() / 200;
          }
        }
        arena.pop( arena.pos() - mark );
      }
      std::sort( t, t + k );
      std::printf( "   %7.2f %7.2f ", t[k / 2] * 1e6, t[k * 9 / 10] * 1e6 );
    }
    std::printf( "\n" );
    std::fflush( stdout );
  }
  stop.store( true );
  for( uint32 i = 0; i < others; ++i ) {
    o[i].join();
  }
}
int main() {
  mem::growing_arena arena( 1 << 20, 1 << 20, usize( 1 ) << 32 );
  turn_time = 1;
  for( int i = 0; i < 20; ++i ) {
    timer::Timer c;
    keep_value( turn( 1, 1000000 ) );
    turn_time = std::min( turn_time, c.tick() / 1e6 );
  }
  make();
  wakes();
  places( arena, 0 );
  places( arena, 4 );
}

#endif
