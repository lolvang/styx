// Accuracy of the polynomial sincos variants (sincos_poly.h) in ULPs, all lanes checked.
// float:  reference = std::sin/cos in double rounded to float (effectively exact for float).
//         The C library's float sinf/cosf are measured the same way as a baseline.
// double: reference = the C library's double sin/cos (itself within ~1 ulp), so the numbers
//         are the difference from the library in double ULPs.
#include "sincos_poly.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <vector>

struct Stat {
  double max_ulp = 0, sum_ulp = 0, worst_x = 0;
  long   n = 0, bad = 0;
  void   add( double x, double v, double ref, double ulp ) {
    if( !std::isfinite( v ) ) {
      ++bad;
      return;
    }
    double u = std::fabs( v - ref ) / ulp;
    if( u > max_ulp ) {
      max_ulp = u, worst_x = x;
    }
    sum_ulp += u, ++n;
  }
};
static double ulp_f( double r ) {
  float a = (float)std::fabs( r );
  if( a < std::numeric_limits<float>::min() ) {
    a = std::numeric_limits<float>::min();
  }
  return (double)std::nextafter( a, std::numeric_limits<float>::infinity() ) - a;
}
static double ulp_d( double r ) {
  double a = std::fabs( r );
  if( a < std::numeric_limits<double>::min() ) {
    a = std::numeric_limits<double>::min();
  }
  return std::nextafter( a, std::numeric_limits<double>::infinity() ) - a;
}
static void cell( const Stat &s ) {
  if( s.bad ) {
    std::printf( " %14s", "NON-FINITE" );
  } else {
    std::printf( " %7.1f/%-6.3f", s.max_ulp, s.n ? s.sum_ulp / s.n : 0.0 );
  }
}

typedef void ( *FnF )( __m128, __m128 &, __m128 & );
typedef void ( *FnD )( __m128d, __m128d &, __m128d & );
static void lib_ps( __m128 x, __m128 &s, __m128 &c ) {
  alignas( 16 ) float xs[4], ss[4], cs[4];
  _mm_store_ps( xs, x );
  for( int k = 0; k < 4; ++k ) {
    ss[k] = std::sin( xs[k] ), cs[k] = std::cos( xs[k] );
  }
  s = _mm_load_ps( ss ), c = _mm_load_ps( cs );
}

#if defined( _MSC_VER ) && !defined( __clang__ )
static void svml_ps( __m128 x, __m128 &s, __m128 &c ) { s = _mm_sincos_ps( &c, x ); }
static void svml_pd( __m128d x, __m128d &s, __m128d &c ) { s = _mm_sincos_pd( &c, x ); }
#endif
#if defined( __AVX2__ )
// 4-lane AVX2 versions run as 2 x 2 lanes through this adapter so one loop covers all
template <void ( *F4 )( __m256d, __m256d &, __m256d & )>
static void as2( __m128d x, __m128d &s, __m128d &c ) {
  __m256d s4, c4;
  F4( _mm256_set_m128d( x, x ), s4, c4 );
  s = _mm256_castpd256_pd128( s4 ), c = _mm256_castpd256_pd128( c4 );
}
#endif

int main() {
  unsigned seed = (unsigned)std::chrono::high_resolution_clock::now().time_since_epoch().count();
  std::mt19937_64 rng( seed );
  const int       N = 2000000;
#if defined( __AVX__ )
  const char *isa = "AVX build";
#else
  const char *isa = "SSE2 build (no AVX)";
#endif
  std::printf(
    "%s, seed %u, %d random angles per range; cells: max ulp / mean ulp\n", isa, seed, N
  );

  struct VF {
    const char *name;
    FnF         f;
  } vf[] = {
    { "C library sinf/cosf", lib_ps },
    { "poly, float reduction", poly::sincos_ps_checked },
    { "poly, double reduction", poly::sincos_ps_dred_checked },
    { "via double, 2b, 2xSSE2", poly::sincos_ps_via_split2 },
#if defined( POLY_HAVE_FMA )
    { "via double, FMA, 2xSSE2", poly::sincos_ps_via_fma2 },
    { "via double, FMA + poly, 2xSSE2", poly::sincos_ps_via_fma_fpoly2 },
#endif
#if defined( __AVX2__ )
    { "via double, 2b, AVX2", poly::sincos_ps_via_split4 },
    { "via double, FMA, AVX2", poly::sincos_ps_via_fma4 },
#endif
#if defined( _MSC_VER ) && !defined( __clang__ )
    { "MSVC SVML _mm_sincos_ps", svml_ps },
#endif
  };
  const double fr[] = { 3.14159265358979, 100, 8192, 1e5, 1e7 };
  std::printf( "\nfloat %-26s", "" );
  for( double R : fr ) {
    std::printf( "  |x| < %-7g", R );
  }
  std::printf( "\n" );
  for( const char *which : { "sin", "cos" } ) {
    for( auto &v : vf ) {
      std::printf( "  %s %-26s", which, v.name );
      for( double R : fr ) {
        std::uniform_real_distribution<double> d( -R, R );
        Stat                                   st;
        for( int i = 0; i < N; i += 4 ) {
          alignas( 16 ) float x[4], s[4], c[4];
          for( int k = 0; k < 4; ++k ) {
            x[k] = (float)d( rng );
          }
          __m128 vs, vc;
          v.f( _mm_load_ps( x ), vs, vc );
          _mm_store_ps( s, vs ), _mm_store_ps( c, vc );
          for( int k = 0; k < 4; ++k ) {
            bool   is_sin = which[0] == 's';
            double ref    = (float)( is_sin ? std::sin( (double)x[k] ) : std::cos( (double)x[k] ) );
            st.add( x[k], is_sin ? s[k] : c[k], ref, ulp_f( ref ) );
          }
        }
        cell( st );
      }
      std::printf( "\n" );
    }
  }

  struct VD {
    const char *name;
    FnD         f;
  } vd[] = {
#if defined( _MSC_VER ) && !defined( __clang__ )
    { "MSVC SVML _mm_sincos_pd", svml_pd },
#endif
    { "poly SSE2, Cephes reduction", poly::sincos_pd_checked },
    { "poly SSE2, exact split (2b)", poly::sincos_pd_split_checked },
#if defined( POLY_HAVE_FMA )
    { "poly SSE2, FMA reduction", poly::sincos_pd_fma_checked },
    { "poly SSE2, FMA red. + poly", poly::sincos_pd_fma_fpoly_checked },
#endif
#if defined( __AVX2__ )
    { "poly AVX2, Cephes reduction", as2<poly::sincos_pd4_checked> },
    { "poly AVX2, exact split (2b)", as2<poly::sincos_pd4_split_checked> },
    { "poly AVX2, FMA reduction", as2<poly::sincos_pd4_fma_checked> },
#endif
  };
  const double dr[] = { 3.14159265358979, 100, 1e6, 1e8, 1e9 };
  std::printf( "\ndouble (difference from C library) " );
  for( double R : dr ) {
    std::printf( "  |x| < %-7g", R );
  }
  std::printf( "\n" );
  for( const char *which : { "sin", "cos" } ) {
    for( auto &v : vd ) {
      std::printf( "  %s %-31s", which, v.name );
      for( double R : dr ) {
        std::uniform_real_distribution<double> d( -R, R );
        Stat                                   st;
        for( int i = 0; i < N; i += 2 ) {
          alignas( 16 ) double x[2], s[2], c[2];
          x[0] = d( rng ), x[1] = d( rng );
          __m128d vs, vc;
          v.f( _mm_load_pd( x ), vs, vc );
          _mm_store_pd( s, vs ), _mm_store_pd( c, vc );
          for( int k = 0; k < 2; ++k ) {
            bool   is_sin = which[0] == 's';
            double ref    = is_sin ? std::sin( x[k] ) : std::cos( x[k] );
            st.add( x[k], is_sin ? s[k] : c[k], ref, ulp_d( ref ) );
          }
        }
        cell( st );
      }
      std::printf( "\n" );
    }
  }

  // Worst case: angles within a few ulps of k*pi/2, where sin or cos is near 0 and the
  // reduction error is largest relative to the result. k*pi/2 is computed in long double.
  const long double HALF_PI = 1.570796326794896619231321691639751442L;
  std::printf(
    "\nnear zero crossings (x within 8 ulps of k*pi/2, random k); cells: max ulp / mean ulp\n"
  );
  std::printf( "float %-26s", "" );
  for( double R : fr ) {
    std::printf( "  |x| < %-7g", R );
  }
  std::printf( "\n" );
  for( auto &v : vf ) {
    std::printf( "  %-30s", v.name );
    for( double R : fr ) {
      std::uniform_int_distribution<long long> kd( 1, (long long)( R / 1.5707963 ) );
      std::uniform_int_distribution<int>       od( -8, 8 );
      Stat                                     st;
      for( int i = 0; i < N / 4; i += 4 ) {
        alignas( 16 ) float x[4], s[4], c[4];
        for( int k = 0; k < 4; ++k ) {
          float b = (float)( HALF_PI * (long double)kd( rng ) );
          for( int o = od( rng ); o != 0; o += ( o > 0 ? -1 : 1 ) ) {
            b = std::nextafter( b, o > 0 ? 1e30f : -1e30f );
          }
          x[k] = b;
        }
        __m128 vs, vc;
        v.f( _mm_load_ps( x ), vs, vc );
        _mm_store_ps( s, vs ), _mm_store_ps( c, vc );
        for( int k = 0; k < 4; ++k ) {
          double rs = (float)std::sin( (double)x[k] ), rc = (float)std::cos( (double)x[k] );
          st.add( x[k], s[k], rs, ulp_f( rs ) ), st.add( x[k], c[k], rc, ulp_f( rc ) );
        }
      }
      cell( st );
    }
    std::printf( "\n" );
  }
  std::printf( "double (difference from C library) " );
  for( double R : dr ) {
    std::printf( "  |x| < %-7g", R );
  }
  std::printf( "\n" );
  for( auto &v : vd ) {
    std::printf( "  %-34s", v.name );
    for( double R : dr ) {
      std::uniform_int_distribution<long long> kd( 1, (long long)( R / 1.5707963 ) );
      std::uniform_int_distribution<int>       od( -8, 8 );
      Stat                                     st;
      for( int i = 0; i < N / 4; i += 2 ) {
        alignas( 16 ) double x[2], s[2], c[2];
        for( int k = 0; k < 2; ++k ) {
          double b = (double)( HALF_PI * (long double)kd( rng ) );
          for( int o = od( rng ); o != 0; o += ( o > 0 ? -1 : 1 ) ) {
            b = std::nextafter( b, o > 0 ? 1e300 : -1e300 );
          }
          x[k] = b;
        }
        __m128d vs, vc;
        v.f( _mm_load_pd( x ), vs, vc );
        _mm_store_pd( s, vs ), _mm_store_pd( c, vc );
        for( int k = 0; k < 2; ++k ) {
          double rs = std::sin( x[k] ), rc = std::cos( x[k] );
          st.add( x[k], s[k], rs, ulp_d( rs ) ), st.add( x[k], c[k], rc, ulp_d( rc ) );
        }
      }
      cell( st );
    }
    std::printf( "\n" );
  }

  std::printf( "\nspecial values: float dred | double FMA (or Cephes)\n" );
  const double inf = std::numeric_limits<double>::infinity(),
               nan = std::numeric_limits<double>::quiet_NaN();
  for( double x :
       { 0.0, -0.0, 1e-30, 3.14159265358979323846 / 2, 3.14159265358979323846, inf, -inf, nan,
         2e9 } ) {
    __m128  fs, fc;
    __m128d ds, dc;
    poly::sincos_ps_dred_checked( _mm_set1_ps( (float)x ), fs, fc );
    vd[sizeof vd / sizeof vd[0] > 1 ? 1 : 0].f( _mm_set1_pd( x ), ds, dc );
    std::printf(
      "  x = %-10g sin %-13.6g cos %-13.6g | sin %-22.17g cos %-22.17g\n", x,
      (double)_mm_cvtss_f32( fs ), (double)_mm_cvtss_f32( fc ), _mm_cvtsd_f64( ds ),
      _mm_cvtsd_f64( dc )
    );
  }
}
