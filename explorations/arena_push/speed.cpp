// What a styx arena costs against the usual ways to get memory, timed in one executable.
//
// One "frame" makes N objects, uses the last one, then frees them all, the way a game frame or
// one step of an algorithm would. Every method does the same work:
//   typed_fixed      typed_fixed_arena<particle>: push( value ) N times, reset
//   typed_growing    typed_growing_arena<particle>, its pages committed by earlier frames
//   typed_ref        the same pushes through a typed_arena_ref, in a function kept out of line
//   untyped_fixed    fixed_arena: push_bytes + placement new N times, reset
//   vector_reused    one std::vector: push_back N times, clear (it keeps its capacity)
//   vector_fresh     a new std::vector each frame, growing by push_back
//   vector_reserved  a new std::vector each frame, reserve( N ) first
//   new_delete       new particle N times (pointers kept in an array), then delete each
//   malloc_free      malloc N times, then free each
//   raw_bump         the floor: a hand-written bump pointer over a plain array (a bounds check,
//                    no alignment step, since every object has the same size)
//   raw_align_base   a hand-written untyped push, aligning the address (data + pos)
//   raw_align_nobase the same, aligning the position alone
// and two that create their arena every frame (the first use of an arena: reserve, commit and
// the page faults of first touch, then release):
//   fixed_cold       a new fixed_arena for N particles each frame
//   growing_cold     a new growing_arena (initial 0, step 64 KiB) each frame
//
// The times are ns per object, the fastest frame of `frames`; the whole set runs twice so a
// time that moves between runs shows up as such.
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <vector>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx::mem;

struct particle {
  float pos[3];
  float vel[3];
  int   id;
  float life;
}; // 32 bytes

const int N      = 10000; // 320 KB of particles: in L2
const int frames = 300;

static particle make( int i ) {
  return particle{ { float( i ), 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, i, 1.0f };
}

typed_fixed_arena<particle>   g_fixed( N );
typed_growing_arena<particle> g_growing( 0, 1024, 1 << 20 );
fixed_arena                   g_untyped( N * sizeof( particle ) );
std::vector<particle>         g_vector;
particle                     *g_ptrs[N];
volatile int                  g_sink; // keeps each frame's result alive

struct raw_bump {
  particle   *data;
  std::size_t pos, cap;
};
particle g_raw_mem[N];
raw_bump g_raw{ g_raw_mem, 0, N };

NOINL void kit_frame_raw_bump() {
  for( int i = 0; i < N; ++i ) {
    if( g_raw.pos == g_raw.cap ) {
      std::abort();
    }
    g_raw.data[g_raw.pos++] = make( i );
  }
  g_sink    = g_raw.data[N - 1].id;
  g_raw.pos = 0;
}

// The untyped push's alignment step, on a plain struct: as the arena does it (relative to the
// data's address, so any data works) and without the address (correct only when the data is
// aligned at least as much as the push).
struct raw_arena {
  char       *data;
  std::size_t pos, end;
};
alignas( 64 ) char g_raw_bytes[N * sizeof( particle )];
raw_arena g_raw_a{ g_raw_bytes, 0, sizeof g_raw_bytes };

inline void *raw_push_base( raw_arena &s, std::size_t size, std::size_t align ) {
  const std::uintptr_t base  = reinterpret_cast<std::uintptr_t>( s.data );
  const std::uintptr_t mask  = std::uintptr_t( align - 1 );
  const std::size_t    start = std::size_t( ( ( base + s.pos + mask ) & ~mask ) - base );
  if( start <= s.end && size <= s.end - start ) {
    s.pos = start + size;
    return s.data + start;
  }
  std::abort();
}

inline void *raw_push_nobase( raw_arena &s, std::size_t size, std::size_t align ) {
  const std::size_t mask  = align - 1;
  const std::size_t start = ( s.pos + mask ) & ~mask;
  if( start <= s.end && size <= s.end - start ) {
    s.pos = start + size;
    return s.data + start;
  }
  std::abort();
}

NOINL void kit_frame_raw_align_base() {
  particle *last = nullptr;
  for( int i = 0; i < N; ++i ) {
    last = new( raw_push_base( g_raw_a, sizeof( particle ), alignof( particle ) ) )
      particle( make( i ) );
  }
  g_sink      = last->id;
  g_raw_a.pos = 0;
}

NOINL void kit_frame_raw_align_nobase() {
  particle *last = nullptr;
  for( int i = 0; i < N; ++i ) {
    last = new( raw_push_nobase( g_raw_a, sizeof( particle ), alignof( particle ) ) )
      particle( make( i ) );
  }
  g_sink      = last->id;
  g_raw_a.pos = 0;
}

NOINL void kit_frame_typed_fixed() {
  for( int i = 0; i < N; ++i ) {
    g_fixed.push( make( i ) );
  }
  g_sink = g_fixed[N - 1].id;
  g_fixed.reset();
}

NOINL void kit_frame_typed_growing() {
  for( int i = 0; i < N; ++i ) {
    g_growing.push( make( i ) );
  }
  g_sink = g_growing[N - 1].id;
  g_growing.reset();
}

NOINL void kit_fill( typed_arena_ref<particle> out ) {
  for( int i = 0; i < N; ++i ) {
    out.push( make( i ) );
  }
}

NOINL void kit_frame_typed_ref() {
  kit_fill( g_growing );
  g_sink = g_growing[N - 1].id;
  g_growing.reset();
}

NOINL void kit_frame_untyped_fixed() {
  particle *last = nullptr;
  for( int i = 0; i < N; ++i ) {
    last =
      new( g_untyped.push_bytes( sizeof( particle ), alignof( particle ) ) ) particle( make( i ) );
  }
  g_sink = last->id;
  g_untyped.reset();
}

NOINL void kit_frame_vector_reused() {
  for( int i = 0; i < N; ++i ) {
    g_vector.push_back( make( i ) );
  }
  g_sink = g_vector[N - 1].id;
  g_vector.clear();
}

NOINL void kit_frame_vector_fresh() {
  std::vector<particle> v;
  for( int i = 0; i < N; ++i ) {
    v.push_back( make( i ) );
  }
  g_sink = v[N - 1].id;
}

NOINL void kit_frame_vector_reserved() {
  std::vector<particle> v;
  v.reserve( N );
  for( int i = 0; i < N; ++i ) {
    v.push_back( make( i ) );
  }
  g_sink = v[N - 1].id;
}

NOINL void kit_frame_new_delete() {
  for( int i = 0; i < N; ++i ) {
    g_ptrs[i] = new particle( make( i ) );
  }
  g_sink = g_ptrs[N - 1]->id;
  for( int i = 0; i < N; ++i ) {
    delete g_ptrs[i];
  }
}

NOINL void kit_frame_malloc_free() {
  for( int i = 0; i < N; ++i ) {
    g_ptrs[i] = new( std::malloc( sizeof( particle ) ) ) particle( make( i ) );
  }
  g_sink = g_ptrs[N - 1]->id;
  for( int i = 0; i < N; ++i ) {
    std::free( g_ptrs[i] );
  }
}

NOINL void kit_frame_fixed_cold() {
  typed_fixed_arena<particle> a( N );
  for( int i = 0; i < N; ++i ) {
    a.push( make( i ) );
  }
  g_sink = a[N - 1].id;
}

NOINL void kit_frame_growing_cold() {
  typed_growing_arena<particle> a( 0, 2048, 1 << 20 ); // step: 2048 particles, 64 KiB
  for( int i = 0; i < N; ++i ) {
    a.push( make( i ) );
  }
  g_sink = a[N - 1].id;
}

// ns per object of the fastest frame.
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
  void ( *frame )();
};

int main() {
  const method methods[] = {
    { "typed_fixed", kit_frame_typed_fixed },
    { "typed_growing", kit_frame_typed_growing },
    { "typed_ref", kit_frame_typed_ref },
    { "untyped_fixed", kit_frame_untyped_fixed },
    { "vector_reused", kit_frame_vector_reused },
    { "vector_fresh", kit_frame_vector_fresh },
    { "vector_reserved", kit_frame_vector_reserved },
    { "new_delete", kit_frame_new_delete },
    { "malloc_free", kit_frame_malloc_free },
    { "raw_bump", kit_frame_raw_bump },
    { "raw_align_base", kit_frame_raw_align_base },
    { "raw_align_nobase", kit_frame_raw_align_nobase },
    { "fixed_cold", kit_frame_fixed_cold },
    { "growing_cold", kit_frame_growing_cold },
  };
  const int count = int( sizeof methods / sizeof methods[0] );
  double    ns[2][sizeof methods / sizeof methods[0]];
  for( int run = 0; run < 2; ++run ) {
    for( int m = 0; m < count; ++m ) {
      ns[run][m] = time_frames( methods[m].frame );
    }
  }
  std::printf(
    "ns per object (%d 32-byte objects made and freed per frame, fastest of %d frames), lower is "
    "better\n",
    N, frames
  );
  std::printf( "x typed_fixed = this method's ns / typed_fixed's ns (run 1)\n\n" );
  std::printf( "| method | run 1 ns | run 2 ns | x typed_fixed |\n|---|---|---|---|\n" );
  for( int m = 0; m < count; ++m ) {
    std::printf(
      "| %s | %.2f | %.2f | %.1f |\n", methods[m].name, ns[0][m], ns[1][m], ns[0][m] / ns[0][0]
    );
  }
  return 0;
}
