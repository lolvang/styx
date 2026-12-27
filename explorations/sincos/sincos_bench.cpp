// sin/cos micro-benchmark for styx's SIMD sin/cos choices.
//
// Guards against the optimizer removing work:
//  - angles come from a time-seeded mt19937, so nothing is known at compile time;
//  - every lane of every sin and cos result is stored to an output buffer, and after
//    timing all of it is checked against a long-double reference (max error printed);
//  - the latency chain feeds the sum of ALL lanes of the previous result into the next
//    angle, so no lane can be dropped there either;
//  - loops are marked no-vectorize so the compiler can't turn scalar std::sin calls
//    in the loop into its own vector math calls.
// "identical lanes" variants broadcast one angle, like styx's quat rotation does; the
// compiler merging those 4 identical calls into 1 is legitimate and also happens in styx.
#include "sincos_poly.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <immintrin.h>
#include <random>
#include <vector>

#if defined( _MSC_VER ) && !defined( __clang__ )
#define HAVE_SVML 1
#define NOINLINE __declspec( noinline )
#define NOVEC __pragma( loop( no_vector ) )
#else
#define HAVE_SVML 0
#define NOINLINE __attribute__( ( noinline ) )
#define NOVEC _Pragma( "clang loop vectorize(disable)" )
#endif

static const int N    = 1 << 16;
static const int REPS = 100;

template <class V> struct SC {
  V s, c;
};
typedef SC<__m128>  SCf;
typedef SC<__m256d> SCd;

// ---- float variants (a = 4 angles; broadcast variants use only a[0]) --------------
static inline SCf f_scalar( const float *a ) {
  return { _mm_set1_ps( std::sin( a[0] ) ), _mm_set1_ps( std::cos( a[0] ) ) };
}
static inline SCf f_perlane_same( const float *a ) { // styx clang fallback on a broadcast
  float x = a[0];
  return {
    _mm_setr_ps( std::sin( x ), std::sin( x ), std::sin( x ), std::sin( x ) ),
    _mm_setr_ps( std::cos( x ), std::cos( x ), std::cos( x ), std::cos( x ) )
  };
}
static inline SCf f_perlane_distinct( const float *a ) {
  return {
    _mm_setr_ps( std::sin( a[0] ), std::sin( a[1] ), std::sin( a[2] ), std::sin( a[3] ) ),
    _mm_setr_ps( std::cos( a[0] ), std::cos( a[1] ), std::cos( a[2] ), std::cos( a[3] ) )
  };
}
#if HAVE_SVML
static inline SCf f_svml_same( const float *a ) {
  __m128 v = _mm_set1_ps( a[0] );
  return { _mm_sin_ps( v ), _mm_cos_ps( v ) };
}
static inline SCf f_sincos_same( const float *a ) {
  SCf r;
  r.s = _mm_sincos_ps( &r.c, _mm_set1_ps( a[0] ) );
  return r;
}
static inline SCf f_svml_distinct( const float *a ) {
  __m128 v = _mm_loadu_ps( a );
  return { _mm_sin_ps( v ), _mm_cos_ps( v ) };
}
static inline SCf f_sincos_distinct( const float *a ) {
  SCf r;
  r.s = _mm_sincos_ps( &r.c, _mm_loadu_ps( a ) );
  return r;
}
#endif

// ---- double variants --------------------------------------------------------------
static inline SCd d_scalar( const double *a ) {
  return { _mm256_set1_pd( std::sin( a[0] ) ), _mm256_set1_pd( std::cos( a[0] ) ) };
}
static inline SCd d_perlane_same( const double *a ) {
  double x = a[0];
  return {
    _mm256_setr_pd( std::sin( x ), std::sin( x ), std::sin( x ), std::sin( x ) ),
    _mm256_setr_pd( std::cos( x ), std::cos( x ), std::cos( x ), std::cos( x ) )
  };
}
static inline SCd d_perlane_distinct( const double *a ) {
  return {
    _mm256_setr_pd( std::sin( a[0] ), std::sin( a[1] ), std::sin( a[2] ), std::sin( a[3] ) ),
    _mm256_setr_pd( std::cos( a[0] ), std::cos( a[1] ), std::cos( a[2] ), std::cos( a[3] ) )
  };
}
#if HAVE_SVML
static inline SCd d_svml_same( const double *a ) {
  __m256d v = _mm256_set1_pd( a[0] );
  return { _mm256_sin_pd( v ), _mm256_cos_pd( v ) };
}
static inline SCd d_sincos_same( const double *a ) {
  SCd r;
  r.s = _mm256_sincos_pd( &r.c, _mm256_set1_pd( a[0] ) );
  return r;
}
static inline SCd d_svml_distinct( const double *a ) {
  __m256d v = _mm256_loadu_pd( a );
  return { _mm256_sin_pd( v ), _mm256_cos_pd( v ) };
}
static inline SCd d_sincos_distinct( const double *a ) {
  SCd r;
  r.s = _mm256_sincos_pd( &r.c, _mm256_loadu_pd( a ) );
  return r;
}
#endif


#if !HAVE_SVML
// x87 fsincos: ST0 = x  ->  ST0 = cos(x), ST1 = sin(x)
static inline void x87_sincos( double x, double &s, double &c ) {
  __asm__( "fsincos" : "=t"( c ), "=u"( s ) : "0"( x ) );
}
static inline SCf f_x87_same( const float *a ) {
  double s, c;
  x87_sincos( a[0], s, c );
  return { _mm_set1_ps( (float)s ), _mm_set1_ps( (float)c ) };
}
static inline SCd d_x87_same( const double *a ) {
  double s, c;
  x87_sincos( a[0], s, c );
  return { _mm256_set1_pd( s ), _mm256_set1_pd( c ) };
}
#endif


// ---- polynomial sincos variants (checked) ----
static inline SCf f_fred_same( const float *a ) {
  SCf r;
  poly::sincos_ps_checked( _mm_set1_ps( a[0] ), r.s, r.c );
  return r;
}
static inline SCf f_fred_dist( const float *a ) {
  SCf r;
  poly::sincos_ps_checked( _mm_loadu_ps( a ), r.s, r.c );
  return r;
}
static inline SCf f_dred_same( const float *a ) {
  SCf r;
  poly::sincos_ps_dred_checked( _mm_set1_ps( a[0] ), r.s, r.c );
  return r;
}
static inline SCf f_dred_dist( const float *a ) {
  SCf r;
  poly::sincos_ps_dred_checked( _mm_loadu_ps( a ), r.s, r.c );
  return r;
}
static inline SCf f_dred2_same( const float *a ) {
  SCf r;
  poly::sincos_ps_dred_sse2_checked( _mm_set1_ps( a[0] ), r.s, r.c );
  return r;
}
static inline SCf f_dred2_dist( const float *a ) {
  SCf r;
  poly::sincos_ps_dred_sse2_checked( _mm_loadu_ps( a ), r.s, r.c );
  return r;
}
static inline SCd d_ceph2_same( const double *a ) {
  __m128d s, c;
  poly::sincos_pd_checked( _mm_set1_pd( a[0] ), s, c );
  return { _mm256_set_m128d( s, s ), _mm256_set_m128d( c, c ) };
}
static inline SCd d_ceph2_dist( const double *a ) {
  __m128d s0, c0, s1, c1;
  poly::sincos_pd_checked( _mm_loadu_pd( a ), s0, c0 );
  poly::sincos_pd_checked( _mm_loadu_pd( a + 2 ), s1, c1 );
  return { _mm256_set_m128d( s1, s0 ), _mm256_set_m128d( c1, c0 ) };
}
static inline SCd d_split2_same( const double *a ) {
  __m128d s, c;
  poly::sincos_pd_split_checked( _mm_set1_pd( a[0] ), s, c );
  return { _mm256_set_m128d( s, s ), _mm256_set_m128d( c, c ) };
}
static inline SCd d_split2_dist( const double *a ) {
  __m128d s0, c0, s1, c1;
  poly::sincos_pd_split_checked( _mm_loadu_pd( a ), s0, c0 );
  poly::sincos_pd_split_checked( _mm_loadu_pd( a + 2 ), s1, c1 );
  return { _mm256_set_m128d( s1, s0 ), _mm256_set_m128d( c1, c0 ) };
}
static inline SCd d_fma2_same( const double *a ) {
  __m128d s, c;
  poly::sincos_pd_fma_checked( _mm_set1_pd( a[0] ), s, c );
  return { _mm256_set_m128d( s, s ), _mm256_set_m128d( c, c ) };
}
static inline SCd d_fma2p_same( const double *a ) {
  __m128d s, c;
  poly::sincos_pd_fma_fpoly_checked( _mm_set1_pd( a[0] ), s, c );
  return { _mm256_set_m128d( s, s ), _mm256_set_m128d( c, c ) };
}
static inline SCd d_fma2_dist( const double *a ) {
  __m128d s0, c0, s1, c1;
  poly::sincos_pd_fma_checked( _mm_loadu_pd( a ), s0, c0 );
  poly::sincos_pd_fma_checked( _mm_loadu_pd( a + 2 ), s1, c1 );
  return { _mm256_set_m128d( s1, s0 ), _mm256_set_m128d( c1, c0 ) };
}
static inline SCd d_ceph4_same( const double *a ) {
  SCd r;
  poly::sincos_pd4_checked( _mm256_set1_pd( a[0] ), r.s, r.c );
  return r;
}
static inline SCd d_ceph4_dist( const double *a ) {
  SCd r;
  poly::sincos_pd4_checked( _mm256_loadu_pd( a ), r.s, r.c );
  return r;
}
static inline SCd d_split4_same( const double *a ) {
  SCd r;
  poly::sincos_pd4_split_checked( _mm256_set1_pd( a[0] ), r.s, r.c );
  return r;
}
static inline SCd d_split4_dist( const double *a ) {
  SCd r;
  poly::sincos_pd4_split_checked( _mm256_loadu_pd( a ), r.s, r.c );
  return r;
}
static inline SCd d_fma4_same( const double *a ) {
  SCd r;
  poly::sincos_pd4_fma_checked( _mm256_set1_pd( a[0] ), r.s, r.c );
  return r;
}
static inline SCd d_fma4_dist( const double *a ) {
  SCd r;
  poly::sincos_pd4_fma_checked( _mm256_loadu_pd( a ), r.s, r.c );
  return r;
}

// ---- float through the double algorithm ----
static inline SCf f_viab_split_same( const float *a ) {
  SCf r;
  poly::sincos_ps_via_pd_broadcast<poly::sincos_pd_split_checked>( a[0], r.s, r.c );
  return r;
}
static inline SCf f_viab_fma_same( const float *a ) {
  SCf r;
  poly::sincos_ps_via_pd_broadcast<poly::sincos_pd_fma_checked>( a[0], r.s, r.c );
  return r;
}
static inline SCf f_via_split2_dist( const float *a ) {
  SCf r;
  poly::sincos_ps_via_split2( _mm_loadu_ps( a ), r.s, r.c );
  return r;
}
static inline SCf f_via_fma2_dist( const float *a ) {
  SCf r;
  poly::sincos_ps_via_fma2( _mm_loadu_ps( a ), r.s, r.c );
  return r;
}
static inline SCf f_via_split4_dist( const float *a ) {
  SCf r;
  poly::sincos_ps_via_split4( _mm_loadu_ps( a ), r.s, r.c );
  return r;
}
static inline SCf f_via_fma4_dist( const float *a ) {
  SCf r;
  poly::sincos_ps_via_fma4( _mm_loadu_ps( a ), r.s, r.c );
  return r;
}

static inline void store( float *p, __m128 v ) { _mm_storeu_ps( p, v ); }
static inline void store( double *p, __m256d v ) { _mm256_storeu_pd( p, v ); }

// Max abs error over every stored lane vs a long-double reference.
// distinct=false: all 4 lanes must equal sin/cos of angle lane 0.
template <class T>
double check(
  const std::vector<T> &ang, const std::vector<T> &os, const std::vector<T> &oc, bool distinct
) {
  double worst = 0;
  for( int i = 0; i < N; ++i ) {
    for( int k = 0; k < 4; ++k ) {
      long double x  = ang[i * 4 + ( distinct ? k : 0 )];
      double      es = std::fabs( (double)( os[i * 4 + k] - std::sin( x ) ) );
      double      ec = std::fabs( (double)( oc[i * 4 + k] - std::cos( x ) ) );
      if( !( es <= worst ) ) {
        worst = es; // also catches NaN
      }
      if( !( ec <= worst ) ) {
        worst = ec;
      }
    }
  }
  return worst;
}

struct Result {
  double tput, lat, err;
};

// Throughput: independent random angles; every result stored.
template <class T, class F>
NOINLINE double kit_run_tput(
  F f, const std::vector<T> &in, std::vector<T> &os, std::vector<T> &oc
) {
  double best = 1e30;
  for( int r = 0; r < REPS; ++r ) {
    auto t0 = std::chrono::steady_clock::now();
    NOVEC for( int i = 0; i < N; ++i ) {
      auto v = f( &in[i * 4] );
      store( &os[i * 4], v.s );
      store( &oc[i * 4], v.c );
    }
    auto   t1 = std::chrono::steady_clock::now();
    double ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count() / N;
    if( ns < best ) {
      best = ns;
    }
  }
  return best;
}

// Latency: next angles = random angles + small multiple of the sum of all 8 result lanes
// of the previous call, so each call waits on the previous one and no lane is dead.
template <class T, class F>
NOINLINE double kit_run_lat(
  F f, const std::vector<T> &in, std::vector<T> &ang, std::vector<T> &os, std::vector<T> &oc
) {
  double best = 1e30;
  for( int r = 0; r < REPS; ++r ) {
    T    carry = 0;
    auto t0    = std::chrono::steady_clock::now();
    NOVEC for( int i = 0; i < N; ++i ) {
      T *a   = &ang[i * 4];
      a[0]   = in[i * 4 + 0] + carry;
      a[1]   = in[i * 4 + 1] + carry;
      a[2]   = in[i * 4 + 2] + carry;
      a[3]   = in[i * 4 + 3] + carry;
      auto v = f( a );
      store( &os[i * 4], v.s );
      store( &oc[i * 4], v.c );
      const T *s = &os[i * 4];
      const T *c = &oc[i * 4];
      carry      = T( 1e-3 ) * ( s[0] + s[1] + s[2] + s[3] + c[0] + c[1] + c[2] + c[3] );
    }
    auto   t1 = std::chrono::steady_clock::now();
    double ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count() / N;
    if( ns < best ) {
      best = ns;
    }
  }
  return best;
}

template <class T, class F> Result bench( F f, const std::vector<T> &in, bool distinct ) {
  std::vector<T> os( N * 4 ), oc( N * 4 ), ang( N * 4 );
  Result         r;
  r.tput    = kit_run_tput<T>( f, in, os, oc );
  double e1 = check( in, os, oc, distinct );
  r.lat     = kit_run_lat<T>( f, in, ang, os, oc );
  double e2 = check( ang, os, oc, distinct );
  r.err     = e1 > e2 ? e1 : e2;
  return r;
}

static void row( const char *name, Result r ) {
  std::printf( "%-44s %10.2f %10.2f %12.2e\n", name, r.tput, r.lat, r.err );
}

int main() {
  unsigned seed = (unsigned)std::chrono::high_resolution_clock::now().time_since_epoch().count() ^
                  std::random_device{}();
  std::mt19937                           rng( seed );
  std::uniform_real_distribution<double> dist( -3.14159265358979, 3.14159265358979 );
  std::vector<float>                     inf( N * 4 );
  std::vector<double>                    ind( N * 4 );
  for( int i = 0; i < N * 4; ++i ) {
    ind[i] = dist( rng );
    inf[i] = float( ind[i] );
  }

#if defined( __clang__ )
  std::printf( "compiler: clang %s\n", __clang_version__ );
#elif defined( __GNUC__ )
  std::printf( "compiler: gcc %s\n", __VERSION__ );
#else
  std::printf( "compiler: MSVC %d\n", _MSC_FULL_VER );
#endif
  std::printf(
    "seed %u; ns per call (4 sin + 4 cos lanes), min of %d runs x %d calls\n", seed, REPS, N
  );
  std::printf( "%-44s %10s %10s %12s\n", "variant", "throughput", "latency", "max abs err" );

  row( "float  scalar std, broadcast", bench( f_scalar, inf, false ) );
  row( "float  per-lane std, identical lanes", bench( f_perlane_same, inf, false ) );
  row( "float  poly float reduction, same   ", bench( f_fred_same, inf, false ) );
  row( "float  poly double red. (AVX), same ", bench( f_dred_same, inf, false ) );
  row( "float  poly double red. (SSE2), same", bench( f_dred2_same, inf, false ) );
  row( "float  via double 2b, same (1 call) ", bench( f_viab_split_same, inf, false ) );
  row( "float  via double FMA, same (1 call)", bench( f_viab_fma_same, inf, false ) );
#if !HAVE_SVML
  row( "float  x87 fsincos (inline asm)", bench( f_x87_same, inf, false ) );
#endif
#if HAVE_SVML
  row( "float  SVML sin+cos, identical lanes", bench( f_svml_same, inf, false ) );
  row( "float  SVML sincos, identical lanes", bench( f_sincos_same, inf, false ) );
#endif
  row( "float  per-lane std, 4 distinct", bench( f_perlane_distinct, inf, true ) );
  row( "float  poly float reduction, 4 dist ", bench( f_fred_dist, inf, true ) );
  row( "float  poly double red. (AVX), 4 dist", bench( f_dred_dist, inf, true ) );
  row( "float  poly double red. (SSE2), 4 dist", bench( f_dred2_dist, inf, true ) );
  row( "float  via double 2b, 2xSSE2, 4 dist", bench( f_via_split2_dist, inf, true ) );
  row( "float  via double FMA, 2xSSE2, 4 dist", bench( f_via_fma2_dist, inf, true ) );
  row( "float  via double 2b, AVX2, 4 dist  ", bench( f_via_split4_dist, inf, true ) );
  row( "float  via double FMA, AVX2, 4 dist ", bench( f_via_fma4_dist, inf, true ) );
#if HAVE_SVML
  row( "float  SVML sin+cos, 4 distinct", bench( f_svml_distinct, inf, true ) );
  row( "float  SVML sincos, 4 distinct", bench( f_sincos_distinct, inf, true ) );
#endif
  row( "double scalar std, broadcast", bench( d_scalar, ind, false ) );
  row( "double per-lane std, identical lanes", bench( d_perlane_same, ind, false ) );
  row( "double poly SSE2 Cephes, same       ", bench( d_ceph2_same, ind, false ) );
  row( "double poly SSE2 split (2b), same   ", bench( d_split2_same, ind, false ) );
  row( "double poly SSE2 FMA (2), same      ", bench( d_fma2_same, ind, false ) );
  row( "double poly SSE2 FMA+poly, same     ", bench( d_fma2p_same, ind, false ) );
  row( "double poly AVX2 Cephes, same       ", bench( d_ceph4_same, ind, false ) );
  row( "double poly AVX2 split (2b), same   ", bench( d_split4_same, ind, false ) );
  row( "double poly AVX2 FMA (2), same      ", bench( d_fma4_same, ind, false ) );
#if !HAVE_SVML
  row( "double x87 fsincos (inline asm)", bench( d_x87_same, ind, false ) );
#endif
#if HAVE_SVML
  row( "double SVML sin+cos, identical lanes", bench( d_svml_same, ind, false ) );
  row( "double SVML sincos, identical lanes", bench( d_sincos_same, ind, false ) );
#endif
  row( "double per-lane std, 4 distinct", bench( d_perlane_distinct, ind, true ) );
  row( "double poly SSE2 Cephes, 4 dist     ", bench( d_ceph2_dist, ind, true ) );
  row( "double poly SSE2 split (2b), 4 dist ", bench( d_split2_dist, ind, true ) );
  row( "double poly SSE2 FMA (2), 4 dist    ", bench( d_fma2_dist, ind, true ) );
  row( "double poly AVX2 Cephes, 4 dist     ", bench( d_ceph4_dist, ind, true ) );
  row( "double poly AVX2 split (2b), 4 dist ", bench( d_split4_dist, ind, true ) );
  row( "double poly AVX2 FMA (2), 4 dist    ", bench( d_fma4_dist, ind, true ) );
#if HAVE_SVML
  row( "double SVML sin+cos, 4 distinct", bench( d_svml_distinct, ind, true ) );
  row( "double SVML sincos, 4 distinct", bench( d_sincos_distinct, ind, true ) );
#endif
}
