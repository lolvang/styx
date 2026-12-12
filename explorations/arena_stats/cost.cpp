// What keeping memory statistics would cost on an arena's push fast path.
//
// Each method is the typed arena push as styx builds it (helpers::push_packed: a fit check, pos
// += size, the slow path out of line), copied onto a plain state so the counting can be added
// without changing the library, plus one way of counting:
//   none            no counting: the push as it is
//   relaxed_pos     no counting, but pos written with a relaxed atomic store, so a tracker on
//                   another thread may poll it
//   high_water      a per-arena high-water mark of pos, updated on every push
//   global_plain    a program-wide in-use counter: a plain global += size on every push
//   thread_local    the same counter, thread_local (no atomics; summed over threads at report)
//   atomic_relaxed  the same counter as std::atomic, fetch_add( relaxed ) on every push
//   atomic_store    std::atomic, but one writer: a relaxed load, add and relaxed store (no lock)
// Each runs twice: on a state in a global (as a typed_fixed_arena held as a global) and through
// a pointer in an out-of-line function (as a typed_arena_ref passed down).
//
// One frame makes N 32-byte objects, reads the last and resets, as explorations/arena_push. The
// times are ns per object, the fastest frame of `frames`; the whole set runs twice.
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <new>

#include "../compiler.h"

#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#endif

// A relaxed atomic store of a size_t without <atomic>: what a polled arena would use for pos,
// so a tracker on another thread may read it.
inline void store_relaxed( std::size_t *p, std::size_t v ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
  __iso_volatile_store64( reinterpret_cast<volatile long long *>( p ), (long long)v );
#else
  __atomic_store_n( p, v, __ATOMIC_RELAXED );
#endif
}

struct particle {
  float pos[3];
  float vel[3];
  int   id;
  float life;
}; // 32 bytes

const int N      = 10000;
const int frames = 300;

static particle make( int i ) {
  return particle{ { float( i ), 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, i, 1.0f };
}

struct state {
  char       *data;
  std::size_t pos, end, cap;
  std::size_t high; // the high-water mark, for the high_water method
};

alignas( 64 ) char g_bytes[N * sizeof( particle )];
state                    g_state{ g_bytes, 0, sizeof g_bytes, sizeof g_bytes, 0 };
std::size_t              g_in_use;
thread_local std::size_t t_in_use;
std::atomic<std::size_t> a_in_use{ 0 };
volatile int             g_sink;

NOINL void *kit_push_slow( state &, std::size_t ) {
  std::abort(); // the frames never fill the state
}

enum class count {
  none,
  relaxed_pos,
  high_water,
  global_plain,
  thread_local_,
  atomic_relaxed,
  atomic_store
};

template <count C> inline void *push( state &s, std::size_t size ) {
  if( LIKELY( size <= s.end - s.pos ) ) {
    char *p = s.data + s.pos;
    if( C == count::relaxed_pos ) {
      store_relaxed( &s.pos, s.pos + size );
    } else {
      s.pos += size;
    }
    if( C == count::high_water ) {
      s.high = s.pos > s.high ? s.pos : s.high;
    } else if( C == count::global_plain ) {
      g_in_use += size;
    } else if( C == count::thread_local_ ) {
      t_in_use += size;
    } else if( C == count::atomic_relaxed ) {
      a_in_use.fetch_add( size, std::memory_order_relaxed );
    } else if( C == count::atomic_store ) {
      a_in_use
        .store( a_in_use.load( std::memory_order_relaxed ) + size, std::memory_order_relaxed );
    }
    return p;
  }
  return kit_push_slow( s, size );
}

// A reset: the counters lose what the arena held (the high-water mark keeps it).
template <count C> inline void reset( state &s ) {
  if( C == count::global_plain ) {
    g_in_use -= s.pos;
  } else if( C == count::thread_local_ ) {
    t_in_use -= s.pos;
  } else if( C == count::atomic_relaxed || C == count::atomic_store ) {
    a_in_use.fetch_sub( s.pos, std::memory_order_relaxed );
  }
  s.pos = 0;
}

template <count C> NOINL void kit_frame_global() {
  particle *last = nullptr;
  for( int i = 0; i < N; ++i ) {
    last = new( push<C>( g_state, sizeof( particle ) ) ) particle( make( i ) );
  }
  g_sink = last->id;
  reset<C>( g_state );
}

template <count C> NOINL void kit_fill( state *s ) {
  for( int i = 0; i < N; ++i ) {
    new( push<C>( *s, sizeof( particle ) ) ) particle( make( i ) );
  }
}

template <count C> NOINL void kit_frame_ref() {
  kit_fill<C>( &g_state );
  g_sink = reinterpret_cast<particle *>( g_state.data )[N - 1].id;
  reset<C>( g_state );
}

static double time_frames( void ( *frame )() ) {
  using clock = std::chrono::steady_clock;
  double best = 1e30;
  for( int f = 0; f < frames; ++f ) {
    const clock::time_point t0 = clock::now();
    frame();
    const clock::time_point t1 = clock::now();
    const double            ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count();
    best                       = ns < best ? ns : best;
  }
  return best / N;
}

struct method {
  const char *name;
  void ( *global )();
  void ( *ref )();
};

int main() {
  const method methods[] = {
    { "none", kit_frame_global<count::none>, kit_frame_ref<count::none> },
    { "relaxed_pos", kit_frame_global<count::relaxed_pos>, kit_frame_ref<count::relaxed_pos> },
    { "high_water", kit_frame_global<count::high_water>, kit_frame_ref<count::high_water> },
    { "global_plain", kit_frame_global<count::global_plain>, kit_frame_ref<count::global_plain> },
    { "thread_local", kit_frame_global<count::thread_local_>, kit_frame_ref<count::thread_local_> },
    { "atomic_relaxed", kit_frame_global<count::atomic_relaxed>, kit_frame_ref<count::atomic_relaxed> },
    { "atomic_store", kit_frame_global<count::atomic_store>, kit_frame_ref<count::atomic_store> },
  };
  const int count_ = int( sizeof methods / sizeof methods[0] );
  double    ns[2][2][sizeof methods / sizeof methods[0]];
  for( int run = 0; run < 2; ++run ) {
    for( int m = 0; m < count_; ++m ) {
      ns[run][0][m] = time_frames( methods[m].global );
      ns[run][1][m] = time_frames( methods[m].ref );
    }
  }
  std::printf(
    "ns per push (%d 32-byte objects per frame, fastest of %d frames), lower is better; run 1 / "
    "run 2\n\n",
    N, frames
  );
  std::printf( "| counting | state in a global | through a pointer |\n|---|---|---|\n" );
  for( int m = 0; m < count_; ++m ) {
    std::printf(
      "| %s | %.2f / %.2f | %.2f / %.2f |\n", methods[m].name, ns[0][0][m], ns[1][0][m],
      ns[0][1][m], ns[1][1][m]
    );
  }
  if( g_in_use != 0 || t_in_use != 0 || a_in_use.load() != 0 ) {
    std::printf( "counter mismatch\n" );
    return 1;
  }
  return 0;
}
