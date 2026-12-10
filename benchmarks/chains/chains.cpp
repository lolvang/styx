// Speed of styx's operations in real kernels (kernels.h): small computations from graphics,
// animation, physics, geometry and filtering, each a graph of dependent operations, timed whole on
// NI independent inputs per pass. Where mixed/ times random programs, these are the computations
// real code does, so the cost of each operation can be read off typical code.
//
// For every kernel the program prints:
//  - its measured time, in ns per kernel run (one input);
//  - a throughput model: the sum over its operations of each operation's cost measured alone with
//    independent iterations (below), which is what the kernel would cost if nothing in it waited
//    and nothing overlapped between operations;
//  - a latency model: its critical path, each operation weighted by its latency measured alone
//    (a chain where each result feeds the next), which is what one run would cost if nothing
//    overlapped across inputs.
// For every operation (cost class: count.h names them, e.g. "mat3 a*b"; a - b counts as a + b):
//  - "op throughput": the operation alone over NI_ISO independent inputs, minus the cost of a loop
//    that only copies a value of its result type (so loads and stores mostly drop out);
//  - "op latency": the operation alone in a dependent chain (operations that can't be chained
//    alone are chained with a cheap second one whose latency is subtracted; building values and
//    reading elements get their throughput, as the compiler folds such round trips);
//  - "op in kernels": its cost inside the kernels, by least squares over the kernels' times, with
//    each operation's throughput as a prior (PRIOR_WEIGHT, relative errors), so an operation the
//    kernels don't pin down stays near its throughput and one they do moves to what the kernels
//    say. Loads, stores and a per-run cost are fitted too, with a weak prior of 0.
//
// Each kernel is instantiated three times: for the float and double types, and for count.h's
// counting types, which record the operations it does and how they depend on each other (no
// hand-kept counts to go stale).
//
// Guards against the optimiser removing work, as in mixed/: the inputs come from a random
// generator and escape through a volatile pointer, a compiler barrier follows every pass, every
// result is stored, and the outputs are checksummed. Kernels whose outputs hold an infinity, NaN or
// denormal are counted in a note.
//
// Output: as simd_paths (so simd_paths/compare.cpp puts the levels side by side), with the
// precisions "float (kernels)", "float (throughput model)", "float (latency model)",
// "float (op throughput)", "float (op latency)" and "float (op in kernels)", and notes The three
// kernel tables end with the kernels as a whole: "(all kernels, mean)", the mean ns per kernel run
// (its speedup is that of running every kernel once), and "(all kernels, geomean)", the geometric
// mean (its speedup is the geometric mean of the kernels' speedups).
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
#else
#define LEVEL "scalar"
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <random>
#include <string>
#include <vector>

using namespace styx;
typedef std::chrono::steady_clock Clock;

static const int NI         = 16;   // kernel inputs per pass
static const int NI_ISO     = 64;   // inputs per pass of an operation timed alone
static const int OUT_STRIDE = 1024; // bytes of results per kernel input
static const int PASSES     = 2048; // passes per timed run (a run of the cheapest kernel: ~30 us)
static const int REPS       = 15;   // timed runs; the fastest counts
// How much an operation's throughput counts in the fit against one kernel's time (both as relative
// errors). At 1 the ~60 priors outweigh the 33 kernels and the fit stays at the throughputs (rms
// error over the kernels ~30%); at 0.01 cheap operations go negative to absorb what the additive
// model can't express (overlap); 0.1 gives ~17% (clang v3, 2026-12-07).
static const double PRIOR_WEIGHT = 0.1;
// The least an operation costs in the models and the fit's prior: some cheap operations time at or
// below the copy loop that is subtracted (scalar float builds).
static const double MIN_COST = 0.02;

#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#define CHAINS_CLOBBER() _ReadWriteBarrier()
#define CHAINS_NO_VECTORIZE __pragma( loop( no_vector ) )
#define CHAINS_NOINLINE __declspec( noinline )
#else
#define CHAINS_CLOBBER() __asm__ __volatile__( "" ::: "memory" )
#define CHAINS_NO_VECTORIZE _Pragma( "clang loop vectorize(disable) interleave(disable)" )
#define CHAINS_NOINLINE __attribute__( ( noinline ) )
#endif

#include "count.h"

// --- what the kernels call, for the real types ------------------------------------------------

// Results are written with styx::mem::copy rather than memcpy: MSVC's memcpy copies in 32-byte
// pieces even at v4, which splits a matrix the code built whole in a zmm (an extract per piece).
template <class X> inline void put( unsigned char *p, const X &x ) {
  styx::mem::copy<sizeof( X )>( p, &x );
}
// mat3f and mat3 whole, then their padding zeroed: the operations need not write it (see mixed/).
// Copied as the level writes it, so the copy's loads each read one store: whole at v4 (one zmm
// store), rows 0-1 and row 2 below (a 32-byte piece over row 2 and the unwritten padding made
// MSVC v3 build those bytes on the stack and wait: 2D scene graph 1.9 -> 4.0 ns).
inline void put( unsigned char *p, const mat3f &x ) {
#if defined( VECMATH_HAS_AVX512 )
  styx::mem::copy<sizeof( x )>( p, &x );
#else
  styx::mem::copy<sizeof( x._r ), 32>( p, &x );
#endif
  memset( p + sizeof( x._r ), 0, sizeof( x._pad ) );
}
// mat3 by rows, as every level writes it.
inline void put( unsigned char *p, const mat3 &x ) {
  styx::mem::copy<sizeof( x._r ), 32>( p, &x );
  memset( p + sizeof( x._r ), 0, sizeof( x._pad ) );
}

template <class X> inline const X &ld( const X &x ) { return x; }
template <class X> inline void     st( Out &o, const X &x ) {
  put( o.p, x );
  o.p += sizeof( X );
}

inline fp32 sqrt_( fp32 a ) { return std::sqrt( a ); }
inline fp64 sqrt_( fp64 a ) { return std::sqrt( a ); }
inline fp32 max_( fp32 a, fp32 b ) { return a > b ? a : b; }
inline fp64 max_( fp64 a, fp64 b ) { return a > b ? a : b; }
inline fp32 min_( fp32 a, fp32 b ) { return a < b ? a : b; }
inline fp64 min_( fp64 a, fp64 b ) { return a < b ? a : b; }
inline fp32 sign_of( fp32 a ) { return a < 0 ? -1.0f : 1.0f; }
inline fp64 sign_of( fp64 a ) { return a < 0 ? -1.0 : 1.0; }

inline fp32 get_x( const vec_union_f &v ) { return v.x; }
inline fp32 get_y( const vec_union_f &v ) { return v.y; }
inline fp32 get_z( const vec_union_f &v ) { return v.z; }
inline fp32 get_w( const vec_union_f &v ) { return v.w; }
inline fp64 get_x( const vec_union &v ) { return v.x; }
inline fp64 get_y( const vec_union &v ) { return v.y; }
inline fp64 get_z( const vec_union &v ) { return v.z; }
inline fp64 get_w( const vec_union &v ) { return v.w; }

inline vec2f make_v2( fp32 x, fp32 y ) { return vec2f( x, y ); }
inline vec2  make_v2( fp64 x, fp64 y ) { return vec2( x, y ); }
inline vec3f make_v3( fp32 x, fp32 y, fp32 z ) { return vec3f( x, y, z ); }
inline vec3  make_v3( fp64 x, fp64 y, fp64 z ) { return vec3( x, y, z ); }
inline vec4f make_v4( fp32 x, fp32 y, fp32 z, fp32 w ) { return vec4f( x, y, z, w ); }
inline vec4  make_v4( fp64 x, fp64 y, fp64 z, fp64 w ) { return vec4( x, y, z, w ); }
inline vec4f make_v4( const vec3f &v, fp32 w ) { return vec4f( v, w ); }
inline vec4  make_v4( const vec3 &v, fp64 w ) { return vec4( v, w ); }
inline vec3f xyz( const vec4f &v ) { return vec3f( v ); }
inline vec3  xyz( const vec4 &v ) { return vec3( v ); }
inline quatf make_q( const vec3f &v, fp32 s ) { return quatf( v, s ); }
inline quat  make_q( const vec3 &v, fp64 s ) { return quat( v, s ); }
inline quatf rot_x( fp32 a ) { return quatf::rotation_x( a ); }
inline quat  rot_x( fp64 a ) { return quat::rotation_x( a ); }
inline quatf rot_y( fp32 a ) { return quatf::rotation_y( a ); }
inline quat  rot_y( fp64 a ) { return quat::rotation_y( a ); }
inline mat2f make_m2( const vec2f &a, const vec2f &b ) { return mat2f( a, b ); }
inline mat2  make_m2( const vec2 &a, const vec2 &b ) { return mat2( a, b ); }
inline mat3f make_m3( const vec3f &a, const vec3f &b, const vec3f &c ) { return mat3f( a, b, c ); }
inline mat3  make_m3( const vec3 &a, const vec3 &b, const vec3 &c ) { return mat3( a, b, c ); }
inline vec3f get_row( const mat3f &m, int n ) { return m( uint32( n ) ); }
inline vec3  get_row( const mat3 &m, int n ) { return m( uint32( n ) ); }
inline mat4f make_m4( const vec4f &a, const vec4f &b, const vec4f &c, const vec4f &d ) {
  return mat4f( a, b, c, d );
}
inline mat4 make_m4( const vec4 &a, const vec4 &b, const vec4 &c, const vec4 &d ) {
  return mat4( a, b, c, d );
}

// The value types of one precision, and the counting types.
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
struct Count {
  typedef cnt::S  S;
  typedef cnt::V2 V2;
  typedef cnt::V3 V3;
  typedef cnt::V4 V4;
  typedef cnt::Q  Q;
  typedef cnt::M2 M2;
  typedef cnt::M3 M3;
  typedef cnt::M4 M4;
};

#include "kernels.h"

static void *volatile g_escape      = nullptr;
static volatile unsigned g_checksum = 0;

// --- inputs ----------------------------------------------------------------------------------

struct Rng {
  std::mt19937                     g;
  std::uniform_real_distribution<> u;
  Rng() : g( 12345 ), u( 0.0, 1.0 ) {}
  double any() { return 2 * u( g ) - 1; } // [-1, 1]
  double in( double lo, double hi ) { return lo + ( hi - lo ) * u( g ); }
};

// 16 elements of a matrix near the identity (off the diagonal up to 0.3).
static void near_identity( Rng &r, double e[16], int n ) {
  for( int j = 0; j < 16; ++j ) {
    e[j] = ( j / 4 == j % 4 ? 1.0 : 0.0 ) + 0.3 * r.any() * ( j / 4 < n && j % 4 < n );
  }
}
// An orthogonal n x n matrix (Gram-Schmidt on random rows), in the same layout.
static void orthogonal( Rng &r, double e[16], int n ) {
  for( int j = 0; j < 16; ++j ) {
    e[j] = 0;
  }
  for( int row = 0; row < n; ++row ) {
    double v[4] = { 0, 0, 0, 0 };
    for( int c = 0; c < n; ++c ) {
      v[c] = r.any() + ( c == row ? 2.0 : 0.0 );
    }
    for( int p = 0; p < row; ++p ) {
      double d = 0;
      for( int c = 0; c < n; ++c ) {
        d += v[c] * e[p * 4 + c];
      }
      for( int c = 0; c < n; ++c ) {
        v[c] -= d * e[p * 4 + c];
      }
    }
    double l = 0;
    for( int c = 0; c < n; ++c ) {
      l += v[c] * v[c];
    }
    l = std::sqrt( l );
    for( int c = 0; c < n; ++c ) {
      e[row * 4 + c] = v[c] / l;
    }
  }
}
template <class M2> static M2 mk2( const double *e ) {
  typedef decltype( get_x( M2()( 0 ) ) ) S;
  return M2( S( e[0] ), S( e[1] ), S( e[4] ), S( e[5] ) );
}
template <class M3> static M3 mk3( const double *e ) {
  typedef decltype( get_x( M3()._r[0] ) ) S;
  return M3(
    S( e[0] ), S( e[1] ), S( e[2] ), S( e[4] ), S( e[5] ), S( e[6] ), S( e[8] ), S( e[9] ),
    S( e[10] )
  );
}
template <class M4> static M4 mk4( const double *e ) {
  typedef decltype( get_x( M4()._r[0] ) ) S;
  return M4(
    S( e[0] ), S( e[1] ), S( e[2] ), S( e[3] ), S( e[4] ), S( e[5] ), S( e[6] ), S( e[7] ),
    S( e[8] ), S( e[9] ), S( e[10] ), S( e[11] ), S( e[12] ), S( e[13] ), S( e[14] ), S( e[15] )
  );
}
template <class V> static V unit3( Rng &r ) {
  double                           x = r.any(), y = r.any(), z = r.any() + 2;
  double                           l = std::sqrt( x * x + y * y + z * z );
  typedef decltype( get_x( V() ) ) S;
  return V( S( x / l ), S( y / l ), S( z / l ) );
}
template <class Q> static Q unit_q( Rng &r ) {
  double e[4], l = 0;
  for( int k = 0; k < 4; ++k ) {
    e[k] = r.any() + ( k == 3 ? 2.0 : 0.0 );
    l += e[k] * e[k];
  }
  l = std::sqrt( l );
  typedef decltype( get_x( Q() ) ) S;
  return Q( S( e[0] / l ), S( e[1] / l ), S( e[2] / l ), S( e[3] / l ) );
}

template <class T> static void fill( In<T> &in ) {
  KTYPES( T )
  Rng r;
  for( int i = 0; i < NI; ++i ) {
    for( int k = 0; k < 4; ++k ) {
      in.s[k][i]  = S( r.in( 0.5, 2.0 ) );
      in.v2[k][i] = V2( S( r.any() ), S( r.any() ) );
      in.q[k][i]  = unit_q<Q>( r );
      double e[16];
      near_identity( r, e, 2 );
      in.m2[k][i] = mk2<M2>( e );
      near_identity( r, e, 3 );
      in.m3[k][i] = mk3<M3>( e );
    }
    in.dt[i] = S( r.in( 0.005, 0.02 ) );
    for( int k = 0; k < 6; ++k ) {
      in.v3[k][i] = V3( S( r.any() ), S( r.any() ), S( r.any() ) );
    }
    for( int k = 0; k < 2; ++k ) {
      in.n3[k][i] = unit3<V3>( r );
    }
    for( int k = 0; k < 8; ++k ) {
      in.v4[k][i] = V4( S( r.any() ), S( r.any() ), S( r.any() ), S( r.any() ) );
    }
    for( int k = 0; k < 8; ++k ) {
      double e[16];
      near_identity( r, e, 4 );
      in.m4[k][i] = mk4<M4>( e );
    }
    const double tri[3][2] = { { 0, 0 }, { 1, 0 }, { 0, 1 } };
    for( int k = 0; k < 3; ++k ) {
      in.tri[k][i] = V2( S( tri[k][0] + 0.2 * r.any() ), S( tri[k][1] + 0.2 * r.any() ) );
    }
    const double tet[4][3] = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
    for( int k = 0; k < 4; ++k ) {
      in.tet[k][i] = V3(
        S( tet[k][0] + 0.2 * r.any() ), S( tet[k][1] + 0.2 * r.any() ),
        S( tet[k][2] + 0.2 * r.any() )
      );
    }
  }
}

// Whether every float or double in out is finite and normal or zero (unused bytes are zero).
template <class S> static bool outputs_ok( const unsigned char *out, size_t bytes ) {
  for( size_t k = 0; k + sizeof( S ) <= bytes; k += sizeof( S ) ) {
    S x;
    styx::mem::copy<sizeof( S )>( &x, out + k );
    int c = std::fpclassify( x );
    if( c != FP_ZERO && c != FP_NORMAL ) {
      return false;
    }
  }
  return true;
}

// The fastest of REPS runs of PASSES calls of f( in, out ), in ns per item (per_pass per call).
template <class F, class I>
static double time_it( F f, const I *in, unsigned char *out, int per_pass ) {
  double best = 1e300;
  for( int rep = 0; rep < REPS; ++rep ) {
    Clock::time_point t0 = Clock::now();
    for( int p = 0; p < PASSES; ++p ) {
      f( in, out );
      CHAINS_CLOBBER();
    }
    Clock::time_point t1 = Clock::now();
    double            t =
      std::chrono::duration<double, std::nano>( t1 - t0 ).count() / ( double( PASSES ) * per_pass );
    best = t < best ? t : best;
  }
  return best;
}

// --- kernels ---------------------------------------------------------------------------------

// One pass of a kernel over the NI inputs; each input's results go to its own OUT_STRIDE bytes.
#define CHAINS_RUNNER( F, NAME )                                                           \
  template <class T> CHAINS_NOINLINE void run_##F( const In<T> *in, unsigned char *out ) { \
    CHAINS_NO_VECTORIZE for( int i = 0; i < NI; ++i ) {                                    \
      Out o = { out + i * OUT_STRIDE };                                                    \
      F<T>( *in, i, o );                                                                   \
    }                                                                                      \
  }
CHAINS_KERNELS( CHAINS_RUNNER )
#undef CHAINS_RUNNER

template <class T> struct Kernel {
  const char *name;
  void ( *run )( const In<T> *, unsigned char * );
  void ( *count )( const In<Count> &, int, Out & );
};

template <class T> static std::vector<Kernel<T>> kernels() {
  std::vector<Kernel<T>> k;
#define CHAINS_ENTRY( F, NAME ) k.push_back( Kernel<T>{ NAME, &run_##F<T>, &F<Count> } );
  CHAINS_KERNELS( CHAINS_ENTRY )
#undef CHAINS_ENTRY
  return k;
}

// --- operations alone ------------------------------------------------------------------------

// Inputs for the operations timed alone: a, b any; p positive (divisors, [1, 2]); u near 1,
// alternating above and below so chains stay in range; n unit; lo / hi clamp bounds; r orthogonal
// (matrices whose products stay in range).
template <class T> struct IsoIn {
  KTYPES( T )
  S  sa[NI_ISO], sb[NI_ISO], sp[NI_ISO], su[NI_ISO];
  V2 va2[NI_ISO], vb2[NI_ISO], vp2[NI_ISO], vu2[NI_ISO], vn2[NI_ISO], vlo2[NI_ISO], vhi2[NI_ISO];
  V3 va3[NI_ISO], vb3[NI_ISO], vp3[NI_ISO], vu3[NI_ISO], vn3[NI_ISO], vlo3[NI_ISO], vhi3[NI_ISO];
  V4 va4[NI_ISO], vb4[NI_ISO], vp4[NI_ISO], vu4[NI_ISO], vn4[NI_ISO], vlo4[NI_ISO], vhi4[NI_ISO];
  Q  qa[NI_ISO], qb[NI_ISO];
  M2 ma2[NI_ISO], mb2[NI_ISO], mr2[NI_ISO];
  M3 ma3[NI_ISO], mb3[NI_ISO], mr3[NI_ISO];
  M4 ma4[NI_ISO], mb4[NI_ISO], mr4[NI_ISO];
};

template <class T> static void fill( IsoIn<T> &in ) {
  KTYPES( T )
  Rng r;
  for( int i = 0; i < NI_ISO; ++i ) {
    double near1 = 1 + 1e-3 * ( 1 + r.u( r.g ) );
    near1        = i % 2 ? near1 : 1 / near1;
    double e[4];
    for( int k = 0; k < 4; ++k ) {
      e[k] = 1 + 1e-3 * ( 1 + r.u( r.g ) );
      e[k] = i % 2 ? e[k] : 1 / e[k];
    }
    in.sa[i] = S( r.any() );
    in.sb[i] = S( r.any() );
    in.sp[i] = S( r.in( 1, 2 ) );
    in.su[i] = S( near1 );
    // Vectors from four scalars, whatever their size.
    struct Make {
      static V2 v( V2 *, S a, S b, S, S ) { return V2( a, b ); }
      static V3 v( V3 *, S a, S b, S c, S ) { return V3( a, b, c ); }
      static V4 v( V4 *, S a, S b, S c, S d ) { return V4( a, b, c, d ); }
    };
#define ISO_FILL_VEC( D, V )                                                                       \
  in.va##D[i] = Make::v( (V *)0, S( r.any() ), S( r.any() ), S( r.any() ), S( r.any() ) );         \
  in.vb##D[i] = Make::v( (V *)0, S( r.any() ), S( r.any() ), S( r.any() ), S( r.any() ) );         \
  in.vp##D[i] =                                                                                    \
    Make::v( (V *)0, S( r.in( 1, 2 ) ), S( r.in( 1, 2 ) ), S( r.in( 1, 2 ) ), S( r.in( 1, 2 ) ) ); \
  in.vu##D[i] = Make::v( (V *)0, S( e[0] ), S( e[1] ), S( e[2] ), S( e[3] ) );                     \
  in.vlo##D[i] =                                                                                   \
    Make::v( (V *)0, S( -r.u( r.g ) ), S( -r.u( r.g ) ), S( -r.u( r.g ) ), S( -r.u( r.g ) ) );     \
  in.vhi##D[i] =                                                                                   \
    Make::v( (V *)0, S( r.u( r.g ) ), S( r.u( r.g ) ), S( r.u( r.g ) ), S( r.u( r.g ) ) );
    ISO_FILL_VEC( 2, V2 )
    ISO_FILL_VEC( 3, V3 )
    ISO_FILL_VEC( 4, V4 )
#undef ISO_FILL_VEC
    {
      double x = r.any(), y = r.any() + 2, l = std::sqrt( x * x + y * y );
      in.vn2[i] = V2( S( x / l ), S( y / l ) );
    }
    in.vn3[i] = unit3<V3>( r );
    {
      double v[4], l = 0;
      for( int k = 0; k < 4; ++k ) {
        v[k] = r.any() + ( k == 0 ? 2 : 0 );
        l += v[k] * v[k];
      }
      l         = std::sqrt( l );
      in.vn4[i] = V4( S( v[0] / l ), S( v[1] / l ), S( v[2] / l ), S( v[3] / l ) );
    }
    in.qa[i] = unit_q<Q>( r );
    in.qb[i] = unit_q<Q>( r );
    double m[16];
    near_identity( r, m, 2 );
    in.ma2[i] = mk2<M2>( m );
    near_identity( r, m, 2 );
    in.mb2[i] = mk2<M2>( m );
    orthogonal( r, m, 2 );
    in.mr2[i] = mk2<M2>( m );
    near_identity( r, m, 3 );
    in.ma3[i] = mk3<M3>( m );
    near_identity( r, m, 3 );
    in.mb3[i] = mk3<M3>( m );
    orthogonal( r, m, 3 );
    in.mr3[i] = mk3<M3>( m );
    near_identity( r, m, 4 );
    in.ma4[i] = mk4<M4>( m );
    near_identity( r, m, 4 );
    in.mb4[i] = mk4<M4>( m );
    orthogonal( r, m, 4 );
    in.mr4[i] = mk4<M4>( m );
  }
}

// The cost of one operation class alone.
struct OpCost {
  std::string name;
  double      tp;  // throughput, ns per operation, the copy loop of its result type subtracted
  double      lat; // latency, ns
};

// The copy loop of a result type: ns per value, per precision.
template <class R> static double &copy_ns() {
  static double ns = 0;
  return ns;
}

template <class T>
static std::vector<OpCost> measure_ops( const IsoIn<T> *in, unsigned char *out ) {
  KTYPES( T )
  std::vector<OpCost>           ops;
  std::map<std::string, double> lat;
  // Throughput: R r = EXPR for every input, stored.
#define TP( NAME, R, EXPR )                                     \
  {                                                             \
    double ns = time_it(                                        \
      []( const IsoIn<T> *in, unsigned char *out ) {            \
        CHAINS_NO_VECTORIZE for( int i = 0; i < NI_ISO; ++i ) { \
          R r = EXPR;                                           \
          put( out + i * sizeof( R ), r );                      \
        }                                                       \
      },                                                        \
      in, out, NI_ISO                                           \
    );                                                          \
    OpCost c;                                                   \
    c.name = NAME;                                              \
    c.tp   = ns - copy_ns<R>();                                 \
    c.lat  = c.tp;                                              \
    ops.push_back( c );                                         \
  }
  // Latency: X x = INIT, then x = STEP for every input, carried from pass to pass through out;
  // EXTRA names an operation in STEP besides the timed one, whose latency is subtracted.
#define LAT( NAME, X, INIT, STEP, EXTRA )                                   \
  {                                                                         \
    *reinterpret_cast<X *>( out ) = INIT;                                   \
    double ns                     = time_it(                                \
      []( const IsoIn<T> *in, unsigned char *out ) {                        \
        X x = *reinterpret_cast<const X *>( out );                          \
        CHAINS_NO_VECTORIZE for( int i = 0; i < NI_ISO; ++i ) { x = STEP; } \
        *reinterpret_cast<X *>( out ) = x;                                  \
      },                                                                    \
      in, out, NI_ISO                                                       \
    );                                                                      \
    ns -= lat.count( EXTRA ) ? lat[EXTRA] : 0.0;                            \
    ops.back().lat = ns > 0 ? ns : 0;                                       \
    lat[NAME]      = ops.back().lat;                                        \
  }
  // The copy loops first: each value stored straight from its input, as the timed loops store their
  // results. Not through a copy in between: the scalar mat3f's copy constructor stores its rows 16
  // bytes at a time, and put's whole-matrix loads after it (32 bytes with AVX) then wait on store
  // forwarding, which made the copy cost 3-4 ns and every mat3f operation's throughput negative.
#define COPY( R, POOL )                                       \
  copy_ns<R>() = time_it(                                     \
    []( const IsoIn<T> *in, unsigned char *out ) {            \
      CHAINS_NO_VECTORIZE for( int i = 0; i < NI_ISO; ++i ) { \
        put( out + i * sizeof( R ), in->POOL[i] );            \
      }                                                       \
    },                                                        \
    in, out, NI_ISO                                           \
  );
  COPY( S, sa )
  COPY( V2, va2 )
  COPY( V3, va3 )
  COPY( V4, va4 )
  COPY( Q, qa )
  COPY( M2, ma2 )
  COPY( M3, ma3 )
  COPY( M4, ma4 )
#undef COPY

  TP( "scalar +-*", S, in->sa[i] * in->sb[i] )
  LAT( "scalar +-*", S, in->su[0], x * in->su[i], "" )
  TP( "scalar /", S, in->sa[i] / in->sp[i] )
  LAT( "scalar /", S, in->su[0], x / in->su[i], "" )
  TP( "scalar sqrt", S, sqrt_( in->sp[i] ) )
  LAT( "scalar sqrt", S, in->sp[0], sqrt_( x * in->sp[i] ), "scalar +-*" )
  TP( "scalar min/max", S, max_( in->sa[i], in->sb[i] ) )
  LAT( "scalar min/max", S, in->sa[0], max_( x, in->sa[i] ), "" )

#define ISO_VEC( D, V, P )                                                         \
  TP( P " a+b", V, in->va##D[i] + in->vb##D[i] )                                   \
  LAT( P " a+b", V, in->va##D[0], x + in->vb##D[i], "" )                           \
  TP( P " -a", V, -in->va##D[i] )                                                  \
  LAT( P " -a", V, in->va##D[0], -x + in->vb##D[i], P " a+b" )                     \
  TP( P " a*s", V, in->va##D[i] * in->sa[i] )                                      \
  LAT( P " a*s", V, in->va##D[0], x * in->su[i], "" )                              \
  TP( P " a/s", V, in->va##D[i] / in->sp[i] )                                      \
  LAT( P " a/s", V, in->va##D[0], x / in->su[i], "" )                              \
  TP( P " a*b", V, in->va##D[i] * in->vb##D[i] )                                   \
  LAT( P " a*b", V, in->va##D[0], x * in->vu##D[i], "" )                           \
  TP( P " a/b", V, in->va##D[i] / in->vp##D[i] )                                   \
  LAT( P " a/b", V, in->va##D[0], x / in->vu##D[i], "" )                           \
  TP( P " dot", S, dot( in->va##D[i], in->vb##D[i] ) )                             \
  LAT( P " dot", S, S( 1 ), dot( in->vn##D[i] * x, in->vn##D[i] ), P " a*s" )      \
  TP( P " len", S, len( in->va##D[i] ) )                                           \
  LAT( P " len", S, S( 1 ), len( in->vn##D[i] * x ), P " a*s" )                    \
  TP( P " norm", V, norm( in->va##D[i] ) )                                         \
  LAT( P " norm", V, in->va##D[0], norm( x ), "" )                                 \
  TP( P " clamp", V, clamp( in->va##D[i], in->vlo##D[i], in->vhi##D[i] ) )         \
  LAT( P " clamp", V, in->va##D[0], clamp( x, in->vlo##D[i], in->vhi##D[i] ), "" ) \
  TP( P " emin/emax", V, emin( in->va##D[i], in->vb##D[i] ) )                      \
  LAT( P " emin/emax", V, in->va##D[0], emin( x, in->vb##D[i] ), "" )              \
  TP( P " element", S, get_y( in->va##D[i] ) )
  ISO_VEC( 2, V2, "vec2" )
  TP( "vec2 build", V2, make_v2( in->sa[i], in->sb[i] ) )
  TP( "vec2 rot_90", V2, rot_90( in->va2[i] ) )
  LAT( "vec2 rot_90", V2, in->va2[0], rot_90( x ) + in->vb2[i], "vec2 a+b" )
  ISO_VEC( 3, V3, "vec3" )
  TP( "vec3 build", V3, make_v3( in->sa[i], in->sb[i], in->sp[i] ) )
  TP( "vec3 cross", V3, cross( in->va3[i], in->vb3[i] ) )
  LAT( "vec3 cross", V3, in->va3[0], norm( cross( x, in->vb3[i] ) ), "vec3 norm" )
  ISO_VEC( 4, V4, "vec4" )
  TP( "vec4 build", V4, make_v4( in->sa[i], in->sb[i], in->sp[i], in->su[i] ) )
  TP( "vec4 from vec3", V4, make_v4( in->va3[i], in->sa[i] ) )
  TP( "vec3 from vec4", V3, xyz( in->va4[i] ) )
#undef ISO_VEC

  TP( "quat a+b", Q, in->qa[i] + in->qb[i] )
  LAT( "quat a+b", Q, in->qa[0], x + in->qb[i], "" )
  TP( "quat a*s", Q, in->qa[i] * in->sa[i] )
  LAT( "quat a*s", Q, in->qa[0], x * in->su[i], "" )
  TP( "quat a*b", Q, in->qa[i] * in->qb[i] )
  LAT( "quat a*b", Q, in->qa[0], x * in->qb[i], "" )
  TP( "quat dot", S, dot( in->qa[i], in->qb[i] ) )
  LAT( "quat dot", S, S( 1 ), dot( in->qa[i] * x, in->qa[i] ), "quat a*s" )
  TP( "quat norm", Q, norm( in->qa[i] ) )
  LAT( "quat norm", Q, in->qa[0], norm( x ), "" )
  TP( "quat rotate", V3, rotate( in->va3[i], in->qa[i] ) )
  LAT( "quat rotate", V3, in->va3[0], rotate( x, in->qa[i] ), "" )
  TP( "quat rotate_fast", V3, rotate_fast( in->va3[i], in->qa[i] ) )
  LAT( "quat rotate_fast", V3, in->va3[0], rotate_fast( x, in->qa[i] ), "" )
  TP( "quat conj", Q, conj( in->qa[i] ) )
  LAT( "quat conj", Q, in->qa[0], conj( x ) * in->qb[i], "quat a*b" )
  TP( "quat build", Q, make_q( in->va3[i], in->sa[i] ) )
  // The angle chains through a dot product, which keeps it in [-1, 1].
  TP( "quat from angle", Q, rot_y( in->sa[i] ) )
  LAT( "quat from angle", S, S( 0.5 ), dot( rot_y( x ), in->qa[i] ), "quat dot" )

#define ISO_MAT( D, M, V, P )                                                     \
  TP( P " a+b", M, in->ma##D[i] + in->mb##D[i] )                                  \
  LAT( P " a+b", M, in->ma##D[0], x + in->mb##D[i], "" )                          \
  TP( P " a*s", M, in->ma##D[i] * in->sa[i] )                                     \
  LAT( P " a*s", M, in->ma##D[0], x * in->su[i], "" )                             \
  TP( P " a*b", M, in->ma##D[i] * in->mb##D[i] )                                  \
  LAT( P " a*b", M, in->mr##D[0], x * in->mr##D[i], "" )                          \
  TP( P " m*v", V, in->ma##D[i] * in->va##D[i] )                                  \
  LAT( P " m*v", V, in->va##D[0], in->mr##D[i] * x, "" )                          \
  TP( P " v*m", V, in->va##D[i] * in->ma##D[i] )                                  \
  LAT( P " v*m", V, in->va##D[0], x * in->mr##D[i], "" )                          \
  TP( P " transpose", M, transpose( in->ma##D[i] ) )                              \
  LAT( P " transpose", M, in->ma##D[0], transpose( x ) + in->mb##D[i], P " a+b" ) \
  TP( P " determinant", S, determinant( in->ma##D[i] ) )                          \
  LAT( P " determinant", S, S( 1 ), determinant( in->mr##D[i] * x ), P " a*s" )   \
  TP( P " inverse", M, inverse( in->ma##D[i] ) )                                  \
  LAT( P " inverse", M, in->ma##D[0], inverse( x ), "" )
  ISO_MAT( 2, M2, V2, "mat2" )
  TP( "mat2 build", M2, make_m2( in->va2[i], in->vb2[i] ) )
  ISO_MAT( 3, M3, V3, "mat3" )
  TP( "mat3 row", V3, get_row( in->ma3[i], 1 ) )
  TP( "mat3 build", M3, make_m3( in->va3[i], in->vb3[i], in->vn3[i] ) )
  ISO_MAT( 4, M4, V4, "mat4" )
  TP( "mat4 build", M4, make_m4( in->va4[i], in->vb4[i], in->vn4[i], in->vu4[i] ) )
#undef ISO_MAT
#undef TP
#undef LAT
  return ops;
}

// --- the fit ---------------------------------------------------------------------------------

// Solves the symmetric positive definite system A x = b (k x k, row-major) by Cholesky. False if
// A is singular.
static bool solve( std::vector<double> a, std::vector<double> b, int k, std::vector<double> &x ) {
  for( int j = 0; j < k; ++j ) {
    double d = a[j * k + j];
    for( int m = 0; m < j; ++m ) {
      d -= a[j * k + m] * a[j * k + m];
    }
    if( d <= 1e-12 ) {
      return false;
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
  x.assign( k, 0 );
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
  return true;
}

// Adds w * ( row . x - y )^2 to the normal equations.
static void add_row(
  std::vector<double> &ata, std::vector<double> &atb, const std::vector<double> &row, double y,
  double w
) {
  const int k = int( row.size() );
  for( int r = 0; r < k; ++r ) {
    if( row[r] == 0 ) {
      continue;
    }
    atb[r] += w * row[r] * y;
    for( int c = 0; c < k; ++c ) {
      ata[r * k + c] += w * row[r] * row[c];
    }
  }
}

static double median( std::vector<double> v ) {
  std::sort( v.begin(), v.end() );
  return v.empty()    ? 0 :
         v.size() % 2 ? v[v.size() / 2] :
                        0.5 * ( v[v.size() / 2 - 1] + v[v.size() / 2] );
}

template <class T> static void bench_precision( const char *precision ) {
  const bool is_float = sizeof( typename T::S ) == 4;
  KTYPES( T )
  BenchBlock     block;
  In<T>         *in  = block.arena.push<In<T>>();
  IsoIn<T>      *iso = block.arena.push<IsoIn<T>>();
  unsigned char *out =
    static_cast<unsigned char *>( block.arena.push_bytes( size_t( NI ) * OUT_STRIDE, 64 ) );
  fill( *in );
  fill( *iso );
  g_escape = in;
  g_escape = iso;
  g_escape = out;

  // The operations alone.
  std::vector<OpCost>        ops = measure_ops<T>( iso, out );
  std::map<std::string, int> op_index;
  for( size_t j = 0; j < ops.size(); ++j ) {
    op_index[ops[j].name] = int( j );
  }

  // Each kernel: its time, its operation counts and its critical path.
  std::vector<Kernel<T>>        ks = kernels<T>();
  const int                     nk = int( ks.size() );
  std::vector<double>           ns( nk ), tp_model( nk ), lat_model( nk );
  std::vector<std::vector<int>> counts( nk ); // [kernel][cnt::op_id]
  int                           bad = 0;
  std::string                   bad_names, unmeasured;
  static In<Count>              count_in;
  for( int k = 0; k < nk; ++k ) {
    memset( out, 0, size_t( NI ) * OUT_STRIDE );
    ks[k].run( in, out );
    if( !outputs_ok<S>( out, size_t( NI ) * OUT_STRIDE ) ) {
      bad++;
      bad_names += std::string( bad_names.empty() ? "" : ", " ) + ks[k].name;
    }
    ns[k]       = time_it( ks[k].run, in, out, NI );
    unsigned cs = 0;
    for( int b = 0; b < NI * OUT_STRIDE; ++b ) {
      cs += out[b];
    }
    g_checksum = g_checksum + cs;

    cnt::Graph g;
    cnt::graph() = &g;
    Out o        = { nullptr };
    ks[k].count( count_in, 0, o );
    cnt::graph() = nullptr;
    std::vector<double> finish( g.nodes.size(), 0.0 );
    double              crit = 0, sum = 0;
    for( size_t n = 0; n < g.nodes.size(); ++n ) {
      const cnt::Node   &node = g.nodes[n];
      const std::string &name = cnt::op_names()[node.op];
      if( (int)counts[k].size() <= node.op ) {
        counts[k].resize( node.op + 1, 0 );
      }
      counts[k][node.op]++;
      double start = 0;
      for( int d = 0; d < 4; ++d ) {
        if( node.dep[d] >= 0 ) {
          start = (std::max)( start, finish[node.dep[d]] );
        }
      }
      double                                     lat = 0, tp = 0;
      std::map<std::string, int>::const_iterator it = op_index.find( name );
      if( it != op_index.end() ) {
        lat = ops[it->second].lat;
        tp  = ops[it->second].tp;
      } else if( name[0] != '(' && unmeasured.find( name ) == std::string::npos ) {
        unmeasured += std::string( unmeasured.empty() ? "" : ", " ) + name;
      }
      finish[n] = start + lat;
      crit      = (std::max)( crit, finish[n] );
      sum += name[0] == '(' ? 0.0 : (std::max)( tp, MIN_COST );
    }
    tp_model[k]  = sum;
    lat_model[k] = crit;
  }

  // The fit: unknowns are the operations the kernels use, then the load, store and per-run terms.
  const int        nops = int( cnt::op_names().size() );
  std::vector<int> unknown_of( nops, -1 ), op_of;
  for( int k = 0; k < nk; ++k ) {
    for( int j = 0; j < (int)counts[k].size(); ++j ) {
      if( counts[k][j] && unknown_of[j] < 0 ) {
        unknown_of[j] = int( op_of.size() );
        op_of.push_back( j );
      }
    }
  }
  const int           u = int( op_of.size() ) + 1; // + per kernel run
  std::vector<double> ata( u * u, 0.0 ), atb( u, 0.0 ), row( u );
  for( int k = 0; k < nk; ++k ) {
    std::fill( row.begin(), row.end(), 0.0 );
    for( int j = 0; j < (int)counts[k].size(); ++j ) {
      if( counts[k][j] ) {
        row[unknown_of[j]] = counts[k][j];
      }
    }
    row[u - 1] = 1;
    add_row( ata, atb, row, ns[k], 1 / ( ns[k] * ns[k] ) );
  }
  const std::vector<double> ata_data = ata; // the kernels' part, for the data shares below
  std::vector<double>       prior( u, 0.0 ), prior_w( u, 0.0 );
  for( int c = 0; c < u; ++c ) {
    std::fill( row.begin(), row.end(), 0.0 );
    row[c]   = 1;
    double e = 0, w = PRIOR_WEIGHT * 1e-2; // the load, store and run terms: 0, weakly
    if( c < u - 1 ) {
      std::map<std::string, int>::const_iterator it = op_index.find( cnt::op_names()[op_of[c]] );
      if( it != op_index.end() ) {
        e = (std::max)( ops[it->second].tp, MIN_COST );
        w = PRIOR_WEIGHT / ( e * e );
      }
    }
    prior[c]   = e;
    prior_w[c] = w;
    add_row( ata, atb, row, e, w );
  }
  std::vector<double> fit;
  bool                fitted = solve( ata, atb, u, fit );

  // How sure the fit is of each cost. H (ata) is the data's part plus the priors' diagonal; with
  // its inverse, an unknown's data share is 1 - prior weight * H^-1[c][c]: 1 when the kernels alone
  // decide it, 0 when only its prior does (the shares sum to the fit's effective number of
  // parameters). Its standard error is sqrt( s^2 * H^-1[c][c] ), with s^2 the kernels' squared
  // relative residuals over their degrees of freedom left.
  std::vector<double> h_inv_diag( u, 0.0 ), share( u, 0.0 ), se( u, 0.0 );
  double              rss = 0, rss_ns = 0, edf = 0, r2 = 0;
  std::vector<double> fitted_ns( nk, 0.0 );
  if( fitted ) {
    for( int c = 0; c < u; ++c ) {
      std::vector<double> e( u, 0.0 ), col;
      e[c] = 1;
      solve( ata, e, u, col );
      h_inv_diag[c] = col[c];
      double d      = 0; // ( H^-1 H_data )[c][c]
      for( int m = 0; m < u; ++m ) {
        d += col[m] * ata_data[m * u + c];
      }
      share[c] = d;
      edf += d;
    }
    double mean = 0;
    for( int k = 0; k < nk; ++k ) {
      double f = fit[u - 1];
      for( int j = 0; j < (int)counts[k].size(); ++j ) {
        if( counts[k][j] ) {
          f += counts[k][j] * fit[unknown_of[j]];
        }
      }
      fitted_ns[k] = f;
      rss += ( ns[k] - f ) * ( ns[k] - f ) / ( ns[k] * ns[k] );
      rss_ns += ( ns[k] - f ) * ( ns[k] - f );
      mean += ns[k] / nk;
    }
    double tss = 0;
    for( int k = 0; k < nk; ++k ) {
      tss += ( ns[k] - mean ) * ( ns[k] - mean );
    }
    r2        = tss > 0 ? 1 - rss_ns / tss : 0;
    double s2 = rss / (std::max)( nk - edf, 1.0 );
    for( int c = 0; c < u; ++c ) {
      se[c] = std::sqrt( s2 * h_inv_diag[c] );
    }
  }

  // Output: each kernel, then the kernels as a whole: the mean (its speedup is that of running
  // every kernel once) and the geometric mean (its speedup is the geometric mean of the kernels'
  // speedups), in the measured table and in both models.
  struct Table {
    const char                *mode;
    const std::vector<double> *ns;
  };
  const Table tables[3] =
    { { "kernels", &ns }, { "throughput model", &tp_model }, { "latency model", &lat_model } };
  for( int t = 0; t < 3; ++t ) {
    const std::vector<double> &v   = *tables[t].ns;
    double                     sum = 0, logs = 0;
    for( int k = 0; k < nk; ++k ) {
      printf(
        "%s (%s)\t%s\t%s\t%.3f\n", precision, tables[t].mode, code_path( is_float, ks[k].name ),
        ks[k].name, v[k]
      );
      sum += v[k];
      logs += std::log( v[k] );
    }
    printf(
      "%s (%s)\t%s\t%s\t%.3f\n", precision, tables[t].mode,
      code_path( is_float, "(all kernels, mean)" ), "(all kernels, mean)", sum / nk
    );
    printf(
      "%s (%s)\t%s\t%s\t%.3f\n", precision, tables[t].mode,
      code_path( is_float, "(all kernels, geomean)" ), "(all kernels, geomean)",
      std::exp( logs / nk )
    );
  }
  for( size_t j = 0; j < ops.size(); ++j ) {
    printf(
      "%s (op throughput)\t%s\t%s\t%.3f\n", precision, code_path( is_float, ops[j].name.c_str() ),
      ops[j].name.c_str(), ops[j].tp
    );
  }
  for( size_t j = 0; j < ops.size(); ++j ) {
    printf(
      "%s (op latency)\t%s\t%s\t%.3f\n", precision, code_path( is_float, ops[j].name.c_str() ),
      ops[j].name.c_str(), ops[j].lat
    );
  }
  if( fitted ) {
    // In the order of the operations alone, then the other terms.
    for( size_t j = 0; j < ops.size(); ++j ) {
      int id = -1;
      for( int c = 0; c < u - 1; ++c ) {
        if( cnt::op_names()[op_of[c]] == ops[j].name ) {
          id = c;
        }
      }
      if( id >= 0 ) {
        printf(
          "%s (op in kernels)\t%s\t%s\t%.3f\n", precision,
          code_path( is_float, ops[j].name.c_str() ), ops[j].name.c_str(), fit[id]
        );
      }
    }
    for( int c = 0; c < u - 1; ++c ) {
      const std::string &name = cnt::op_names()[op_of[c]];
      if( name[0] == '(' ) {
        printf(
          "%s (op in kernels)\t%s\t%s\t%.3f\n", precision, code_path( is_float, name.c_str() ),
          name.c_str(), fit[c]
        );
      }
    }
    printf(
      "%s (op in kernels)\t%s\t%s\t%.3f\n", precision, code_path( is_float, "(per kernel run)" ),
      "(per kernel run)", fit[u - 1]
    );
  }

  // Notes: how well the models and the fit match the kernels.
  std::vector<double> r_tp, r_lat, r_fit;
  for( int k = 0; k < nk; ++k ) {
    r_tp.push_back( ns[k] / tp_model[k] );
    r_lat.push_back( ns[k] / lat_model[k] );
    if( fitted ) {
      r_fit.push_back( ns[k] / fitted_ns[k] );
    }
  }
  printf(
    "note\t%s: %d kernels; measured / throughput model: median %.2f (%.2f-%.2f); measured / "
    "latency "
    "model: median %.2f (%.2f-%.2f); measured / fit: median %.2f (%.2f-%.2f), rms relative error "
    "%.1f%%\n",
    precision, nk, median( r_tp ), *std::min_element( r_tp.begin(), r_tp.end() ),
    *std::max_element( r_tp.begin(), r_tp.end() ), median( r_lat ),
    *std::min_element( r_lat.begin(), r_lat.end() ),
    *std::max_element( r_lat.begin(), r_lat.end() ), fitted ? median( r_fit ) : 0,
    fitted ? *std::min_element( r_fit.begin(), r_fit.end() ) : 0,
    fitted ? *std::max_element( r_fit.begin(), r_fit.end() ) : 0,
    fitted ? 100 * std::sqrt( rss / nk ) : 0
  );
  if( !fitted ) {
    printf( "note\t%s: the fit failed\n", precision );
  } else {
    // The fit's quality, as mixed prints it, and which costs the kernels hardly decide.
    std::vector<double> op_se;
    std::string         from_prior;
    for( int c = 0; c < u - 1; ++c ) {
      const std::string &name = cnt::op_names()[op_of[c]];
      if( name[0] == '(' ) {
        continue;
      }
      op_se.push_back( se[c] );
      if( share[c] < 0.5 ) {
        char buf[96];
        snprintf(
          buf, sizeof buf, "%s%s %.0f%%", from_prior.empty() ? "" : ", ", name.c_str(),
          100 * share[c]
        );
        from_prior += buf;
      }
    }
    printf(
      "note\t%s: fit: R^2 %.4f, residual %.2f ns, %.1f effective parameters of %d, standard error "
      "per cost %.3f-%.3f ns (median %.3f)\n",
      precision, r2, std::sqrt( rss_ns / nk ), edf, u,
      *std::min_element( op_se.begin(), op_se.end() ),
      *std::max_element( op_se.begin(), op_se.end() ), median( op_se )
    );
    printf(
      "note\t%s: costs the kernels hardly decide (data share below 50%%, the rest is the prior): "
      "%s\n",
      precision, from_prior.empty() ? "none" : from_prior.c_str()
    );
  }
  if( bad ) {
    printf(
      "note\t%s: %d kernels have inf, NaN or denormal outputs: %s\n", precision, bad,
      bad_names.c_str()
    );
  }
  printf(
    "note\t%s: copy loops subtracted from the throughputs, ns per value: scalar %.2f, vec2 %.2f, "
    "vec3 %.2f, vec4 %.2f, quat %.2f, mat2 %.2f, mat3 %.2f, mat4 %.2f\n",
    precision, copy_ns<S>(), copy_ns<V2>(), copy_ns<V3>(), copy_ns<V4>(), copy_ns<Q>(),
    copy_ns<M2>(), copy_ns<M3>(), copy_ns<M4>()
  );
  if( !unmeasured.empty() ) {
    printf(
      "note\t%s: operations without a cost alone (0 in the models): %s\n", precision,
      unmeasured.c_str()
    );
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
  return 0;
}

int main() {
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
