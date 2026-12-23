// Speed of styx's operations in mixed code: random straight-line programs of many different
// operations (generate.cpp writes them), where results flow from one operation into the next, as
// in code written with the per-value API. simd_paths times one operation over and over, which is
// the batch use case and rewards throughput only; here every operation runs among random
// neighbours, inlined, with real data dependencies.
//
// No single operation is timed (0.2-2 ns is far below what a clock read costs, and reading the
// clock in between would change what runs). Each program is timed whole: NI inputs per pass,
// PASSES passes, fastest of REPS runs, in ns per run of the program. Then a least-squares fit of
//   time = sum over operations of count * cost + loads * load cost + stores * store cost + loop
// over all programs gives each operation's cost in mixed code: what one more of it adds to a
// program, on average over random neighbours. It mixes latency and throughput the way real code
// does (the iterations are independent, so the CPU overlaps them as far as its window allows).
//
// Guards against the optimiser removing work: generate.cpp makes every result either the input of
// a later operation or a stored output, and never writes the same computation twice; the inputs
// come from a random generator and escape through a volatile pointer, a compiler barrier follows
// every pass, and the outputs are checksummed. Programs whose outputs hold an infinity, NaN or
// denormal (slow on some CPUs) are left out of the fit and counted in the notes.
//
// Output: the level, then one line per operation as in simd_paths (precision "float (mixed)" or
// "double (mixed)"), so simd_paths/compare.cpp puts the levels side by side; the fitted cost of
// one more input load ("(input load)") and result store ("(result store)"), and the fixed cost of
// a program run whatever its operations ("(per program run)": the loop around it and the like; a
// run is one pass of a program over one input index); "(whole program)", the mean time of all
// programs per run, measured, not
// fitted (its speedup is the most reliable number); and "note" lines with the fit's quality
// (compare prints them).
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
#include <cstring>
#include <random>

using namespace styx;
typedef std::chrono::steady_clock Clock;

static const int NI         = 16;   // inputs per pass (generate.cpp's loops)
static const int OUT_STRIDE = 1024; // bytes of stored results per input (generate.cpp: OUT_BYTES)
static const int PASSES     = 128;  // passes per timed run
static const int REPS       = 15;   // timed runs; the fastest counts

#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#define MIXED_CLOBBER() _ReadWriteBarrier()
#define MIXED_NO_VECTORIZE __pragma( loop( no_vector ) )
#define MIXED_NOINLINE __declspec( noinline )
#else
#define MIXED_CLOBBER() __asm__ __volatile__( "" ::: "memory" )
#define MIXED_NO_VECTORIZE _Pragma( "clang loop vectorize(disable) interleave(disable)" )
#define MIXED_NOINLINE __attribute__( ( noinline ) )
#endif

// The value types of one precision.
struct Float {
  typedef fp32  S;
  typedef vec2f V2;
  typedef vec3f V3;
  typedef vec4f V4;
  typedef quatf Q;
  typedef mat2f M2;
  typedef mat3f M3;
  typedef mat4f M4;
};
struct Double {
  typedef fp64 S;
  typedef vec2 V2;
  typedef vec3 V3;
  typedef vec4 V4;
  typedef quat Q;
  typedef mat2 M2;
  typedef mat3 M3;
  typedef mat4 M4;
};
#define MIXED_TYPES( T )     \
  typedef typename T::S  S;  \
  typedef typename T::V2 V2; \
  typedef typename T::V3 V3; \
  typedef typename T::V4 V4; \
  typedef typename T::Q  Q;  \
  typedef typename T::M2 M2; \
  typedef typename T::M3 M3; \
  typedef typename T::M4 M4;

// The input pools the programs load from: [slot][input index]. p: divisors (elements in [1, 2]),
// lo / hi: clamp bounds (lo in [-1, 0], hi in [0, 1]).
template <class T> struct Inputs {
  MIXED_TYPES( T )
  S  s[4][NI];
  V2 v2[4][NI], v2p[2][NI], v2lo[2][NI], v2hi[2][NI];
  V3 v3[4][NI], v3p[2][NI], v3lo[2][NI], v3hi[2][NI];
  V4 v4[4][NI], v4p[2][NI], v4lo[2][NI], v4hi[2][NI];
  Q  q[4][NI];
  M2 m2[4][NI];
  M3 m3[4][NI];
  M4 m4[4][NI];
};

// Results are written with styx::mem::copy rather than memcpy (see benchmarks/chains' put).
template <class X> inline void store( unsigned char *p, const X &x ) {
  styx::mem::copy<sizeof( X )>( p, &x );
}

// mat3f and mat3 whole, then their padding zeroed in the output: the operations need not write
// it, and outputs_ok would see whatever was there before (it left out up to a third of MSVC's v4
// programs). Copying only the rows was no fix: MSVC copied 48 bytes out of a mat3f just written
// by one zmm store, which waits (a + b at v4: 0.23 -> 1.30 ns).
// Copied as the level writes it, so the copy's loads each read one store: whole at v4 (one zmm
// store), rows 0-1 and row 2 below (a 32-byte piece over row 2 and the unwritten padding made
// MSVC v3 build those bytes on the stack and wait: 2D scene graph 1.9 -> 4.0 ns).
inline void store( unsigned char *p, const styx::mat3f &x ) {
#if defined( VECMATH_HAS_AVX512 )
  styx::mem::copy<sizeof( x )>( p, &x );
#else
  styx::mem::copy<sizeof( x._r ), 32>( p, &x );
#endif
  memset( p + sizeof( x._r ), 0, sizeof( x._pad ) );
}
// mat3 by rows, as every level writes it.
inline void store( unsigned char *p, const styx::mat3 &x ) {
  styx::mem::copy<sizeof( x._r ), 32>( p, &x );
  memset( p + sizeof( x._r ), 0, sizeof( x._pad ) );
}

#include "mixed_programs.inl"

static void *volatile g_escape      = nullptr;
static volatile unsigned g_checksum = 0;

template <class T> static void fill( Inputs<T> &in ) {
  MIXED_TYPES( T )
  std::mt19937                     rng( 12345 );
  std::uniform_real_distribution<> any( -1.0, 1.0 );
  std::uniform_real_distribution<> pos( 1.0, 2.0 );
  std::uniform_real_distribution<> half( 0.0, 1.0 );
  for( int i = 0; i < NI; ++i ) {
    for( int k = 0; k < 4; ++k ) {
      in.s[k][i]  = S( 0.5 + 1.5 * half( rng ) );
      in.v2[k][i] = V2( S( any( rng ) ), S( any( rng ) ) );
      in.v3[k][i] = V3( S( any( rng ) ), S( any( rng ) ), S( any( rng ) ) );
      in.v4[k][i] = V4( S( any( rng ) ), S( any( rng ) ), S( any( rng ) ), S( any( rng ) ) );
      in.q[k][i]  = norm( Q( S( any( rng ) ), S( any( rng ) ), S( any( rng ) ), S( any( rng ) ) ) );
      // Near the identity, so products and inverses stay in range.
      S e[16];
      for( int j = 0; j < 16; ++j ) {
        e[j] = S( ( j % 5 == 0 ? 1.0 : 0.0 ) + 0.3 * any( rng ) );
      }
      in.m2[k][i] = M2( e[0], e[1], e[4], e[5] );
      in.m3[k][i] = M3( e[0], e[1], e[2], e[4], e[5], e[6], e[8], e[9], e[10] );
      in.m4[k][i] = M4(
        e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8], e[9], e[10], e[11], e[12], e[13],
        e[14], e[15]
      );
    }
    for( int k = 0; k < 2; ++k ) {
      in.v2p[k][i]  = V2( S( pos( rng ) ), S( pos( rng ) ) );
      in.v3p[k][i]  = V3( S( pos( rng ) ), S( pos( rng ) ), S( pos( rng ) ) );
      in.v4p[k][i]  = V4( S( pos( rng ) ), S( pos( rng ) ), S( pos( rng ) ), S( pos( rng ) ) );
      in.v2lo[k][i] = V2( S( -half( rng ) ), S( -half( rng ) ) );
      in.v3lo[k][i] = V3( S( -half( rng ) ), S( -half( rng ) ), S( -half( rng ) ) );
      in.v4lo[k][i] =
        V4( S( -half( rng ) ), S( -half( rng ) ), S( -half( rng ) ), S( -half( rng ) ) );
      in.v2hi[k][i] = V2( S( half( rng ) ), S( half( rng ) ) );
      in.v3hi[k][i] = V3( S( half( rng ) ), S( half( rng ) ), S( half( rng ) ) );
      in.v4hi[k][i] = V4( S( half( rng ) ), S( half( rng ) ), S( half( rng ) ), S( half( rng ) ) );
    }
  }
}

// Whether every stored float or double in out (bytes of each input's results) is finite and
// normal or zero. Unused bytes are zero.
template <class S> static bool outputs_ok( const unsigned char *out ) {
  const usize count = usize( NI ) * OUT_STRIDE / sizeof( S );
  for( usize k = 0; k < count; ++k ) {
    S x;
    styx::mem::copy<sizeof( S )>( &x, out + k * sizeof( S ) );
    int c = std::fpclassify( x );
    if( c != FP_ZERO && c != FP_NORMAL ) {
      return false;
    }
  }
  return true;
}

// The bookkeeping arrays below are slices into the bench's work arena, sized once.
template <class T> static col::slice<T> zeros( mem::arena_ref a, usize n ) {
  return col::slice<T>{ a.push_array_zeroed<T>( n ), n };
}

// The solution of the normal equations and the diagonal of A's inverse (for the standard errors);
// x.data is null if A is singular.
struct solution {
  col::slice<double> x;
  col::slice<double> inv_diag;
};

// Solves the normal equations A x = b (A symmetric positive definite, k x k, row-major) by
// Cholesky, on a copy of A, with the results in the arena.
static solution solve( mem::arena_ref w, col::slice<double> a_in, col::slice<double> b, int k ) {
  col::slice<double> a =
    col::slice<double>{ w.push_array<double>( a_in.data, a_in.count ), a_in.count };
  for( int j = 0; j < k; ++j ) {
    double d = a[j * k + j];
    for( int m = 0; m < j; ++m ) {
      d -= a[j * k + m] * a[j * k + m];
    }
    if( d <= 1e-12 ) {
      return solution{ col::slice<double>{ nullptr, 0 }, col::slice<double>{ nullptr, 0 } };
    }
    d            = std::sqrt( d );
    a[j * k + j] = d;
    for( int r = j + 1; r < k; ++r ) {
      double s = a[r * k + j];
      for( int m = 0; m < j; ++m ) {
        s -= a[r * k + m] * a[j * k + m];
      }
      a[r * k + j] = s / d;
    }
  }
  // L y = b, L^T x = y
  col::slice<double> x = zeros<double>( w, k );
  for( int r = 0; r < k; ++r ) {
    double s = b[r];
    for( int m = 0; m < r; ++m ) {
      s -= a[r * k + m] * x[m];
    }
    x[r] = s / a[r * k + r];
  }
  for( int r = k - 1; r >= 0; --r ) {
    double s = x[r];
    for( int m = r + 1; m < k; ++m ) {
      s -= a[m * k + r] * x[m];
    }
    x[r] = s / a[r * k + r];
  }
  // diag( A^-1 ) = squared column norms of L^-1
  col::slice<double> inv_diag = zeros<double>( w, k );
  col::slice<double> column   = zeros<double>( w, k );
  for( int c = 0; c < k; ++c ) {
    for( int r = 0; r < k; ++r ) {
      double s = r == c ? 1.0 : 0.0;
      for( int m = c; m < r; ++m ) {
        s -= a[r * k + m] * column[m];
      }
      column[r] = r < c ? 0.0 : s / a[r * k + r];
    }
    for( int r = c; r < k; ++r ) {
      inv_diag[r] += column[r] * column[r];
    }
  }
  return solution{ x, inv_diag };
}

template <class T> static void bench_precision( const char *precision ) {
  const bool is_float = sizeof( typename T::S ) == 4;
  MIXED_TYPES( T )
  // The inputs and the results in one block at fixed offsets (see bench_block.h).
  BenchBlock     block;
  Inputs<T>     *in = block.arena.push<Inputs<T>>();
  unsigned char *out =
    static_cast<unsigned char *>( block.arena.push_bytes( usize( NI ) * OUT_STRIDE, 64 ) );
  fill( *in );
  g_escape = in;
  g_escape = out;
  // Everything else: the times, the fit's matrices and the label.
  mem::growing_arena work( 1 << 20, 1 << 20, usize( 1 ) << 30 );
  mem::arena_ref     a = work;

  col::slice<double> ns       = zeros<double>( a, MIXED_PROGRAMS );
  col::slice<bool>   bad      = zeros<bool>( a, MIXED_PROGRAMS );
  int                excluded = 0;
  for( int p = 0; p < MIXED_PROGRAMS; ++p ) {
    memset( out, 0, usize( NI ) * OUT_STRIDE );
    mixed_run<T>( p, *in, out, 1 );
    bad[p] = !outputs_ok<S>( out );
    excluded += bad[p];
    double best = 1e300;
    for( int rep = 0; rep < REPS; ++rep ) {
      Clock::time_point t0 = Clock::now();
      mixed_run<T>( p, *in, out, PASSES );
      Clock::time_point t1 = Clock::now();
      double t = std::chrono::duration<double, std::nano>( t1 - t0 ).count() / ( PASSES * NI );
      if( t < best ) {
        best = t;
      }
    }
    ns[p]       = best;
    unsigned cs = 0;
    for( int k = 0; k < NI * OUT_STRIDE; ++k ) {
      cs += out[k];
    }
    g_checksum = g_checksum + cs;
  }

  // Least squares over the programs: one cost per operation, per load, per store, and per run.
  const int          k    = MIXED_OPS + 3;
  col::slice<double> ata  = zeros<double>( a, usize( k ) * k );
  col::slice<double> atb  = zeros<double>( a, k );
  col::slice<double> row  = zeros<double>( a, k );
  int                used = 0;
  double             sum = 0, sum2 = 0;
  for( int p = 0; p < MIXED_PROGRAMS; ++p ) {
    if( bad[p] ) {
      continue;
    }
    for( int j = 0; j < MIXED_OPS + 2; ++j ) {
      row[j] = mixed_counts[p][j];
    }
    row[k - 1] = 1;
    for( int r = 0; r < k; ++r ) {
      atb[r] += row[r] * ns[p];
      for( int c = 0; c < k; ++c ) {
        ata[r * k + c] += row[r] * row[c];
      }
    }
    used++;
    sum += ns[p];
    sum2 += ns[p] * ns[p];
  }
  const solution sol =
    used <= k ? solution{ col::slice<double>{ nullptr, 0 }, col::slice<double>{ nullptr, 0 } } :
                solve( a, ata, atb, k );
  const col::slice<double> x        = sol.x;
  const col::slice<double> inv_diag = sol.inv_diag;
  if( x.data == nullptr ) {
    printf( "note\t%s: the fit failed (%d usable programs)\n", precision, used );
    return;
  }
  double rss = 0;
  for( int p = 0; p < MIXED_PROGRAMS; ++p ) {
    if( bad[p] ) {
      continue;
    }
    double fit = x[k - 1];
    for( int j = 0; j < MIXED_OPS + 2; ++j ) {
      fit += x[j] * mixed_counts[p][j];
    }
    rss += ( ns[p] - fit ) * ( ns[p] - fit );
  }
  double mean  = sum / used;
  double tss   = sum2 - used * mean * mean;
  double sigma = std::sqrt( rss / ( used - k ) );
  double se_lo = 1e300, se_hi = 0;
  for( int j = 0; j < k; ++j ) {
    double se = sigma * std::sqrt( inv_diag[j] );
    se_lo     = se < se_lo ? se : se_lo;
    se_hi     = se > se_hi ? se : se_hi;
  }
  col::string_builder lb( a );
  lb.append( precision );
  lb.append( " (mixed)" );
  const col::str label = lb.finish();
  for( int j = 0; j < MIXED_OPS; ++j ) {
    printf(
      "%s\t%s\t%s\t%.3f\n", label.data, code_path( is_float, mixed_op_names[j] ), mixed_op_names[j],
      x[j]
    );
  }
  printf(
    "%s\t%s\t%s\t%.3f\n", label.data, code_path( is_float, "(input load)" ), "(input load)",
    x[MIXED_OPS]
  );
  printf(
    "%s\t%s\t%s\t%.3f\n", label.data, code_path( is_float, "(result store)" ), "(result store)",
    x[MIXED_OPS + 1]
  );
  printf(
    "%s\t%s\t%s\t%.3f\n", label.data, code_path( is_float, "(per program run)" ),
    "(per program run)", x[k - 1]
  );
  // Every program's time, left-out ones included, so all builds average the same programs.
  double all = 0;
  for( int p = 0; p < MIXED_PROGRAMS; ++p ) {
    all += ns[p];
  }
  printf(
    "%s\t%s\t%s\t%.3f\n", label.data, code_path( is_float, "(whole program)" ), "(whole program)",
    all / MIXED_PROGRAMS
  );
  printf(
    "note\t%s: %d programs fitted (%d left out: inf, NaN or denormal outputs), program "
    "%.1f ns on average, R^2 %.4f, residual %.2f ns, standard error per cost %.3f-%.3f ns\n",
    precision, used, excluded, mean, 1 - rss / tss, sigma, se_lo, se_hi
  );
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

int main() {
  bench_prefer_perf_core();
  const char *missing = missing_instructions();
  if( missing ) {
    printf( "level\t%s\tskipped: this CPU lacks %s\n", LEVEL, missing );
    return 0;
  }
  printf( "level\t%s\n", LEVEL );
  bench_precision<Float>( "float" );
  bench_precision<Double>( "double" );
  return 0;
}
