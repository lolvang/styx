// Speed of styx in simulations: long-running jobs a program does, such as many frames of a scene or
// many timesteps of a physics world, timed per SIMD level against scalar code as chains/ does.
// Where chains/ times small kernels of about the same weight, run as a suite, a simulation is run
// on its own and may take seconds: it is chosen by name, and it decides its own length.
//
//   simulation <name>[,<name>...] [--runs <n>]
//   simulation all         every simulation
//   simulation -l          lists the simulations
//
// Each named simulation runs; an unknown name, or none, prints the names and fails. Names are
// exact; spaces around them don't count ("a, b" is "a,b").
//
// A simulation is timed in runs, the fastest counting (--runs, default RUNS). A run is the whole
// simulation, never part of it: before each run the simulation sets up its state again, untimed,
// so a simulation may change its data as it goes (delete objects, repack memory). Each simulation
// is reported alone, in ns per its unit (a point, a body, a timestep; the README's table names it).
// Nothing is averaged or summed across simulations: they measure different things. A note gives
// each simulation's runs and the length of its fastest and slowest run.
//
// Guards against the optimiser removing work, as in chains/: the inputs come from a random
// generator, every result is stored, a compiler barrier follows every frame, and the outputs are
// checksummed into a volatile. The loops are not vectorised, so the scalar builds time the scalar
// code rather than what the compiler makes of it across iterations.
//
// Each simulation's results are checked against a plain reference; one that differs by more than
// rounding is named in a note.
//
// Output: as simd_paths (so simd_paths/compare.cpp puts the levels side by side), each simulation's
// rows under its own name: "float (local-to-world)", "double (local-to-world)". Its notes start
// with the precision and the name too ("float local-to-world: ..."), so a report per simulation
// can pick out its own.
#include "../../src/styx.h"

#include "../simd_paths/bench_block.h"
#include "../simd_paths/code_path.h"

#if defined( VECMATH_V4 )
#define LEVEL "v4"
#elif defined( VECMATH_V3 )
#define LEVEL "v3"
#elif defined( VECMATH_AVX )
#define LEVEL "avx"
#elif defined( VECMATH_V2 )
#define LEVEL "v2"
#elif defined( VECMATH_V1 )
#define LEVEL "v1"
#elif defined( VECMATH_NEON )
#define LEVEL "neon"
#else
#define LEVEL "scalar"
#endif

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <new>
#include <random>
#include <string_view>
#include <unordered_map>
#include <utility>

using namespace styx;
typedef std::chrono::steady_clock Clock;

static const int RUNS = 3; // timed runs of each simulation, the fastest counting (--runs)

#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#define SIM_CLOBBER() _ReadWriteBarrier()
#define SIM_NO_VECTORIZE __pragma( loop( no_vector ) )
#define SIM_NOINLINE __declspec( noinline )
#else
#define SIM_CLOBBER() __asm__ __volatile__( "" ::: "memory" )
#define SIM_NO_VECTORIZE _Pragma( "clang loop vectorize(disable) interleave(disable)" )
#define SIM_NOINLINE __attribute__( ( noinline ) )
#endif

static volatile unsigned g_checksum = 0;

struct Float {
  typedef fp32  S;
  typedef vec3f V3;
  typedef vec4f V4;
  typedef quatf Q;
  typedef mat4f M4;
};
struct Double {
  typedef fp64 S;
  typedef vec3 V3;
  typedef vec4 V4;
  typedef quat Q;
  typedef mat4 M4;
};

struct Rng {
  std::mt19937                     g;
  std::uniform_real_distribution<> u;
  Rng() : g( 12345 ), u( 0.0, 1.0 ) {}
  double any() { return 2 * u( g ) - 1; } // [-1, 1]
};

// ---- local to world ---------------------------------------------------------------------------
//
// Instancing: one mesh of `per` points in local space, drawn as `objects` objects, each placed by
// a rotation q and a translation t. Every object's points go to world space, p' = R p + t:
//  - mat4: from a mat4 per object (the pose kept as a matrix), m * vec4( p, 1 );
//  - rotate: rotate( p, q ) + t;
//  - rotate_fast: rotate_fast( p, q ) + t;
//  - quat to mat4: mat4( q, t ) once per object, then as mat4.
// The quaternions have length 1 to rounding. The points per object vary from 1 (the cost of the
// conversion to mat4 alone) to 64 (the conversion shared by many points).

// A run is LTW_FRAMES frames, each moving LTW_POINTS points to world space (about 20-60 ms).
static const int LTW_POINTS = 2048; // world points per frame, at every mesh size
static const int LTW_FRAMES = 8192; // frames per run

// A variant copies this into locals before its loops. Read through the reference, every field
// would be loaded again after each store to out (the stores might change it, as far as the
// compiler knows), and each such load waits on the store before it whenever the CPU can't rule
// out that they overlap: clang v3 float, mat4, read 0.41 or 0.74 ns per point depending on where
// the struct lay on the stack (2026-12-08).
template <class T> struct LocalToWorld {
  typedef typename T::V3 V3;
  int                    objects, per;
  const V3              *mesh; // per points
  const typename T::Q   *rot;  // objects
  const V3              *pos;  // objects
  const typename T::M4  *mat;  // objects, mat4( rot, pos )
  V3                    *out;  // objects * per
};

template <class T> SIM_NOINLINE void kit_ltw_mat4( const LocalToWorld<T> &in ) {
  const LocalToWorld<T>  s = in; // in locals: the stores to out can't change them
  typedef typename T::V3 V3;
  typedef typename T::V4 V4;
  SIM_NO_VECTORIZE
  for( int o = 0; o < s.objects; ++o ) {
    const typename T::M4 m   = s.mat[o];
    V3                  *out = s.out + o * s.per;
    SIM_NO_VECTORIZE
    for( int k = 0; k < s.per; ++k ) {
      out[k] = V3( m * V4( s.mesh[k], 1 ) );
    }
  }
}
template <class T> SIM_NOINLINE void kit_ltw_rotate( const LocalToWorld<T> &in ) {
  const LocalToWorld<T>  s = in; // in locals: the stores to out can't change them
  typedef typename T::V3 V3;
  SIM_NO_VECTORIZE
  for( int o = 0; o < s.objects; ++o ) {
    const typename T::Q q   = s.rot[o];
    const V3            t   = s.pos[o];
    V3                 *out = s.out + o * s.per;
    SIM_NO_VECTORIZE
    for( int k = 0; k < s.per; ++k ) {
      out[k] = rotate( s.mesh[k], q ) + t;
    }
  }
}
template <class T> SIM_NOINLINE void kit_ltw_rotate_fast( const LocalToWorld<T> &in ) {
  const LocalToWorld<T>  s = in; // in locals: the stores to out can't change them
  typedef typename T::V3 V3;
  SIM_NO_VECTORIZE
  for( int o = 0; o < s.objects; ++o ) {
    const typename T::Q q   = s.rot[o];
    const V3            t   = s.pos[o];
    V3                 *out = s.out + o * s.per;
    SIM_NO_VECTORIZE
    for( int k = 0; k < s.per; ++k ) {
      out[k] = rotate_fast( s.mesh[k], q ) + t;
    }
  }
}
template <class T> SIM_NOINLINE void kit_ltw_quat_to_mat4( const LocalToWorld<T> &in ) {
  const LocalToWorld<T>  s = in; // in locals: the stores to out can't change them
  typedef typename T::V3 V3;
  typedef typename T::V4 V4;
  SIM_NO_VECTORIZE
  for( int o = 0; o < s.objects; ++o ) {
    const typename T::M4 m( s.rot[o], s.pos[o] );
    V3                  *out = s.out + o * s.per;
    SIM_NO_VECTORIZE
    for( int k = 0; k < s.per; ++k ) {
      out[k] = V3( m * V4( s.mesh[k], 1 ) );
    }
  }
}

// ---- running ----------------------------------------------------------------------------------

// Times a simulation: runs runs of run(), each after prepare() (untimed), and prints its row:
// the fastest run in ns per unit (units per run). The runs' lengths go to the simulation's note.
struct Runner {
  int         runs;
  bool        is_float;
  const char *precision;
  const char *sim;               // the simulation's name, the label of its tables
  double      shortest, longest; // ms, over every run of the simulation so far

  template <class P, class R>
  void time( const char *row, const char *type, double units, P prepare, R run ) {
    double best = 1e300;
    for( int n = 0; n < runs; ++n ) {
      prepare();
      SIM_CLOBBER();
      Clock::time_point t0 = Clock::now();
      run();
      SIM_CLOBBER();
      double t = std::chrono::duration<double, std::nano>( Clock::now() - t0 ).count();
      best     = t < best ? t : best;
      shortest = t / 1e6 < shortest ? t / 1e6 : shortest;
      longest  = t / 1e6 > longest ? t / 1e6 : longest;
    }
    print( row, type, best / units );
  }
  void print( const char *row, const char *type, double ns ) const {
    std::printf( "%s (%s)\t%s\t%s\t%.3f\n", precision, sim, code_path( is_float, type ), row, ns );
  }
};

static void checksum( const void *p, usize bytes ) {
  const unsigned char *b = static_cast<const unsigned char *>( p );
  unsigned             h = g_checksum;
  for( usize i = 0; i < bytes; ++i ) {
    h = h * 31 + b[i];
  }
  g_checksum = h;
}

template <class T> static void local_to_world_size( BenchBlock &block, Runner &r, int per ) {
  typedef typename T::S  S;
  typedef typename T::V3 V3;
  typedef typename T::Q  Q;
  typedef typename T::M4 M4;
  struct Variant {
    const char *name;
    const char *type; // for code_path: the type whose code does most of the work
    void ( *run )( const LocalToWorld<T> & );
  };
  const Variant variants[] = {
    { "mat4", "mat4", kit_ltw_mat4<T> },
    { "rotate", "quat", kit_ltw_rotate<T> },
    { "rotate_fast", "quat", kit_ltw_rotate_fast<T> },
    { "quat to mat4", "mat4", kit_ltw_quat_to_mat4<T> },
  };

  block.arena.reset();
  LocalToWorld<T> s;
  s.per     = per;
  s.objects = LTW_POINTS / per;
  V3 *mesh  = block.arena.push_array<V3>( per );
  Q  *rot   = block.arena.push_array<Q>( s.objects );
  V3 *pos   = block.arena.push_array<V3>( s.objects );
  M4 *mat   = block.arena.push_array<M4>( s.objects );
  s.out     = block.arena.push_array<V3>( LTW_POINTS );
  Rng g;
  for( int k = 0; k < per; ++k ) {
    mesh[k] = V3( S( g.any() ), S( g.any() ), S( g.any() ) );
  }
  for( int o = 0; o < s.objects; ++o ) {
    double e[4], l = 0;
    for( int k = 0; k < 4; ++k ) {
      e[k] = g.any();
      l += e[k] * e[k];
    }
    l      = std::sqrt( l );
    rot[o] = Q( S( e[0] / l ), S( e[1] / l ), S( e[2] / l ), S( e[3] / l ) );
    pos[o] = V3( S( 10 * g.any() ), S( 10 * g.any() ), S( 10 * g.any() ) );
    mat[o] = M4( rot[o], pos[o] );
  }
  s.mesh = mesh;
  s.rot  = rot;
  s.pos  = pos;
  s.mat  = mat;

  // The reference: the rotation of each point in double, without styx's SIMD code, in an arena
  // of its own so the timed data in the block stays where it was.
  mem::growing_arena check( 1 << 20, 1 << 20, usize( 1 ) << 30 );
  double            *ref = check.push_array<double>( 3 * usize( LTW_POINTS ) );
  for( int o = 0; o < s.objects; ++o ) {
    double i = rot[o].i, j = rot[o].j, k = rot[o].k, w = rot[o].r;
    for( int n = 0; n < per; ++n ) {
      double x = mesh[n].x, y = mesh[n].y, z = mesh[n].z;
      // t = 2 u x p, p' = p + w t + u x t
      double  tx = 2 * ( j * z - k * y ), ty = 2 * ( k * x - i * z ), tz = 2 * ( i * y - j * x );
      double *d = &ref[3 * ( usize( o ) * per + n )];
      d[0]      = x + w * tx + ( j * tz - k * ty ) + pos[o].x;
      d[1]      = y + w * ty + ( k * tx - i * tz ) + pos[o].y;
      d[2]      = z + w * tz + ( i * ty - j * tx ) + pos[o].z;
    }
  }
  // |p'| is at most |p| + |t| < 2 + 18; rounding stays far below this.
  const double tol = 64 * 20 * double( std::numeric_limits<S>::epsilon() );

  for( int v = 0; v < 4; ++v ) {
    char row[96];
    std::snprintf(
      row, sizeof( row ), "local to world, %d point%s per object: %s", per, per == 1 ? "" : "s",
      variants[v].name
    );
    void ( *step )( const LocalToWorld<T> & ) = variants[v].run;
    // Nothing to set up again: every frame writes every output.
    r.time(
      row, variants[v].type, double( LTW_FRAMES ) * LTW_POINTS, [] {},
      [&] {
        for( int f = 0; f < LTW_FRAMES; ++f ) {
          step( s );
          SIM_CLOBBER();
        }
      }
    );
    checksum( s.out, sizeof( V3 ) * LTW_POINTS );
    double worst = 0;
    for( int n = 0; n < LTW_POINTS; ++n ) {
      const double *d = &ref[3 * usize( n )];
      double        e = std::fabs( s.out[n].x - d[0] ) + std::fabs( s.out[n].y - d[1] ) +
                        std::fabs( s.out[n].z - d[2] );
      worst           = e > worst ? e : worst;
    }
    if( !( worst <= tol ) ) {
      std::printf( "note\t%s %s: %s: off the reference by %g\n", r.precision, r.sim, row, worst );
    }
  }
}

template <class T> static void local_to_world( BenchBlock &block, Runner &r ) {
  const int sizes[] = { 1, 8, 64 };
  for( int per : sizes ) {
    local_to_world_size<T>( block, r, per );
  }
}

#include "maps.h"
#include "worlds.h"

#include "crowds.h"

#include "threaded.h"

#include "scenes.h"

// ---- the simulations --------------------------------------------------------------------------

struct Simulation {
  const char *name;
  const char *what;
  void ( *run_float )( BenchBlock &, Runner & );
  void ( *run_double )( BenchBlock &, Runner & );
};

static const Simulation SIMULATIONS[] = {
  { "local-to-world",
    "a mesh drawn as many objects, to world space: stored mat4, rotate, rotate_fast, quat to mat4",
    local_to_world<Float>, local_to_world<Double> },
  { "entity-map",
    "entities by 64-bit id in col::hash_map and std::unordered_map: build, find, iterate",
    entity_map<Float>, entity_map<Double> },
  { "name-map",
    "entities by name in col::hash_map and std::unordered_map: build, find hit, find miss",
    name_map<Float>, name_map<Double> },
  { "physics-pyramid", "a pyramid of 210 boxes at rest, the soft step and AVBD (double only)",
    no_float, physics_pyramid },
  { "physics-pit", "216 boxes, balls and hulls dropped into a pit (double only)", no_float,
    physics_pit },
  { "physics-chain", "10 chains of 20 capsules swinging (double only)", no_float, physics_chain },
  { "physics-mixed", "384 bodies of every kind in one world (double only)", no_float,
    physics_mixed },
  { "physics-worlds", "the search for pairs in worlds of 1,000 to 100,000 bodies (double only)",
    no_float, physics_worlds },
  { "physics-storm", "8,000 fast bodies in a whirl over a town (double only)", no_float,
    physics_storm },
  { "physics-threads",
    "steps of 384 to 10,000 bodies, contacts found on 1 to 16 threads (double only)", no_float,
    physics_threads },
  { "physics-scenes", "scenes like the demos, with 2,200 to 9,400 bodies (double only)", no_float,
    physics_scenes },
};
static const int NSIM = int( sizeof( SIMULATIONS ) / sizeof( SIMULATIONS[0] ) );

static void list_simulations( FILE *f ) {
  std::fprintf( f, "simulations (all runs every one):\n" );
  for( int k = 0; k < NSIM; ++k ) {
    std::fprintf( f, "  %-20s %s\n", SIMULATIONS[k].name, SIMULATIONS[k].what );
  }
}

// The instruction sets the level uses that this CPU lacks, or 0 when it has them all.
static const char *missing_instructions() {
  cpuinfo d;
#if defined( VECMATH_HAS_SSE2 )
  if( !d.SSE2 ) {
    return "SSE2";
  }
#endif
#if defined( VECMATH_HAS_SSE4 )
  if( !d.SSE3 || !d.SSSE3 || !d.SSE41 || !d.SSE42 ) {
    return "SSE4.2";
  }
#endif
#if defined( VECMATH_HAS_AVX )
  if( !d.AVX ) {
    return "AVX";
  }
#endif
#if defined( VECMATH_HAS_AVX2 )
  if( !d.AVX2 || !d.FMA3 ) {
    return "AVX2 / FMA";
  }
#endif
#if defined( VECMATH_HAS_AVX512 )
  if( !d.AVX512F || !d.AVX512BW || !d.AVX512CD || !d.AVX512DQ || !d.AVX512VL ) {
    return "AVX-512";
  }
#endif
#if defined( VECMATH_HAS_NEON )
  if( !d.NEON ) {
    return "NEON";
  }
#endif
  return 0;
}

// s without the spaces and tabs around it.
static col::str_slice trim_blanks( col::str_slice s ) {
  while( s.size != 0 && ( s[0] == ' ' || s[0] == '\t' ) ) {
    s = col::drop( s, 1 );
  }
  while( s.size != 0 && ( s[s.size - 1] == ' ' || s[s.size - 1] == '\t' ) ) {
    s = col::drop_last( s, 1 );
  }
  return s;
}

int main( int argc, char **argv ) {
  bench_prefer_perf_core();
  mem::growing_arena                   arena( 1 << 12, 1 << 12, 1 << 20 );
  col::fixed_array<const Simulation *> chosen( arena, NSIM ); // each at most once
  int                                  runs = RUNS;
  for( int a = 1; a < argc; ++a ) {
    const col::str_slice arg = argv[a];
    if( arg == "-l" || arg == "--list" ) {
      list_simulations( stdout );
      return 0;
    }
    if( arg == "--runs" && a + 1 < argc ) {
      runs = std::atoi( argv[++a] );
      if( runs < 1 ) {
        std::fprintf( stderr, "--runs must be at least 1, not %s\n", argv[a] );
        return 2;
      }
      continue;
    }
    // Comma-separated names; "a, b" as well as "a,b": spaces and tabs around a name don't count.
    for( col::cut_res c = col::cut( arg, ',' );; c = col::cut( c.after, ',' ) ) {
      const col::str_slice name = trim_blanks( c.before );
      if( name.size != 0 ) {
        const Simulation *found = 0;
        for( int k = 0; k < NSIM; ++k ) {
          if( name == SIMULATIONS[k].name ) {
            found = &SIMULATIONS[k];
          }
        }
        if( name == "all" ) {
          // every simulation, each once
          for( int k = 0; k < NSIM; ++k ) {
            bool again = false;
            for( const Simulation *c : chosen ) {
              again = again || c == &SIMULATIONS[k];
            }
            if( !again ) {
              chosen.push( &SIMULATIONS[k] );
            }
          }
          if( !c.found ) {
            break;
          }
          continue;
        }
        if( !found ) {
          std::fprintf( stderr, "unknown simulation: %.*s\n", int( name.size ), name.data );
          list_simulations( stderr );
          return 2;
        }
        // a name given twice runs once
        bool again = false;
        for( const Simulation *k : chosen ) {
          again = again || k == found;
        }
        if( !again ) {
          chosen.push( found );
        }
      }
      if( !c.found ) {
        break;
      }
    }
  }
  if( chosen.count == 0 ) {
    std::fprintf( stderr, "usage: simulation <name>[,<name>...] [--runs <n>]\n" );
    list_simulations( stderr );
    return 2;
  }
  const char *missing = missing_instructions();
  if( missing ) {
    std::printf( "level\t%s\tskipped: this CPU lacks %s\n", LEVEL, missing );
    return 0;
  }
  std::printf( "level\t%s\n", LEVEL );
  BenchBlock block;
  for( int p = 0; p < 2; ++p ) {
    for( const Simulation *sim : chosen ) {
      Runner r = { runs, p == 0, p == 0 ? "float" : "double", sim->name, 1e300, 0 };
      ( p == 0 ? sim->run_float : sim->run_double )( block, r );
      if( r.longest == 0 ) { // no rows in this precision
        continue;
      }
      std::printf(
        "note\t%s %s: %d run%s per row, the fastest counting; runs took %.1f-%.1f ms\n",
        r.precision, sim->name, runs, runs == 1 ? "" : "s", r.shortest, r.longest
      );
    }
  }
  return 0;
}
