// norm( a ) = a / sqrt( s ), s = dot( a, a ): precision and speed of reciprocal variants.
// Error of each result element in ulps of that element against a / sqrt( s ) with the same s
// (the dot's rounding is common to all variants), from a reference with extra precision.
// For an AVX2 + FMA CPU: python zig.py explore fast-norm-variants, or msvc.py explore fast-norm-variants (MSVC).
#if defined( __clang__ )
#pragma clang fp contract( off ) // the variants are written out op by op; keep them that way
#endif
#include <chrono>
#include <cmath>
#include <cstdio>
#include <immintrin.h>
#include <random>
#include <vector>

#include "../compiler.h"

static const int N = 1024, PASSES = 256;

// ---------- float, sse only (no FMA) ----------
static inline __m128 dot_bc( __m128 a ) {
  __m128 p = _mm_mul_ps( a, a );
  __m128 s = _mm_add_ps( p, _mm_shuffle_ps( p, p, 0xB1 ) );
  return _mm_add_ps( s, _mm_shuffle_ps( s, s, 0x4E ) );
}
static inline __m128 nr( __m128 y, __m128 s ) { // y ( 1.5 - 0.5 s y^2 )
  __m128 hs = _mm_mul_ps( s, _mm_set1_ps( 0.5f ) );
  return _mm_mul_ps( y, _mm_sub_ps( _mm_set1_ps( 1.5f ), _mm_mul_ps( hs, _mm_mul_ps( y, y ) ) ) );
}
struct F0 {
  static __m128 f( __m128 a ) { return _mm_div_ps( a, _mm_sqrt_ps( dot_bc( a ) ) ); }
};
struct F1 {
  static __m128 f( __m128 a ) {
    return _mm_mul_ps( a, _mm_div_ps( _mm_set1_ps( 1.f ), _mm_sqrt_ps( dot_bc( a ) ) ) );
  }
};
struct F2 {
  static __m128 f( __m128 a ) { return _mm_mul_ps( a, _mm_rsqrt_ps( dot_bc( a ) ) ); }
};
struct F3 {
  static __m128 f( __m128 a ) {
    __m128 s = dot_bc( a );
    return _mm_mul_ps( a, nr( _mm_rsqrt_ps( s ), s ) );
  }
};
struct F3g { // guarded: positive normal finite s takes rsqrt + 1 Newton, everything else a / sqrt(
             // s )
  static __m128 f( __m128 a ) {
    __m128   s    = dot_bc( a );
    unsigned bits = (unsigned)_mm_cvtsi128_si32( _mm_castps_si128( s ) );
    if( LIKELY( bits - 0x00800000u < 0x7f800000u - 0x00800000u ) ) {
      return _mm_mul_ps( a, nr( _mm_rsqrt_ps( s ), s ) );
    }
    return _mm_div_ps( a, _mm_sqrt_ps( s ) );
  }
};
struct F4 {
  static __m128 f( __m128 a ) {
    __m128 s = dot_bc( a );
    return _mm_mul_ps( a, nr( nr( _mm_rsqrt_ps( s ), s ), s ) );
  }
};

// ---------- double, avx2 + FMA ----------
static inline __m256d dot_bc_d( __m256d a ) {
  __m256d p = _mm256_mul_pd( a, a );
  __m256d s = _mm256_add_pd( p, _mm256_permute_pd( p, 0x5 ) );
  return _mm256_add_pd( s, _mm256_permute2f128_pd( s, s, 1 ) );
}
static inline __m256d nr_d( __m256d y, __m256d s ) { // y + y ( 0.5 - 0.5 s y^2 )
  __m256d hs = _mm256_mul_pd( s, _mm256_set1_pd( 0.5 ) );
  __m256d r  = _mm256_fnmadd_pd( hs, _mm256_mul_pd( y, y ), _mm256_set1_pd( 0.5 ) );
  return _mm256_fmadd_pd( y, r, y );
}
static inline __m256d seed_d( __m256d s ) {
  return _mm256_cvtps_pd( _mm_rsqrt_ps( _mm256_cvtpd_ps( s ) ) );
}
struct D0 {
  static __m256d f( __m256d a ) { return _mm256_div_pd( a, _mm256_sqrt_pd( dot_bc_d( a ) ) ); }
};
struct D1 {
  static __m256d f( __m256d a ) {
    return _mm256_mul_pd(
      a, _mm256_div_pd( _mm256_set1_pd( 1.0 ), _mm256_sqrt_pd( dot_bc_d( a ) ) )
    );
  }
};
struct D3 {
  static __m256d f( __m256d a ) {
    __m256d s = dot_bc_d( a );
    return _mm256_mul_pd( a, nr_d( nr_d( nr_d( seed_d( s ), s ), s ), s ) );
  }
};
struct D4 {
  static __m256d f( __m256d a ) {
    __m256d s = dot_bc_d( a );
    return _mm256_mul_pd( a, nr_d( nr_d( nr_d( nr_d( seed_d( s ), s ), s ), s ), s ) );
  }
};

template <class V, class T> NOINL double kit_thr( const T *in, T *out ) {
  double best = 1e300;
  for( int rep = 0; rep < 15; ++rep ) {
    auto t0 = std::chrono::steady_clock::now();
    for( int p = 0; p < PASSES; ++p ) {
      NO_VECTORIZE
      for( int i = 0; i < N; ++i ) {
        out[i] = V::f( in[i] );
      }
      MEMORY_BARRIER();
    }
    double ns =
      std::chrono::duration<double, std::nano>( std::chrono::steady_clock::now() - t0 ).count();
    best = ns / ( N * PASSES ) < best ? ns / ( N * PASSES ) : best;
  }
  return best;
}
template <class V, class T>
NOINL double kit_lat( T start ) { // dependent chain: the result is normalised again
  T x = start; // a local: MSVC keeps an __m128 / __m256d parameter in memory (passed by reference)
  double best = 1e300;
  for( int rep = 0; rep < 15; ++rep ) {
    auto t0 = std::chrono::steady_clock::now();
    for( int i = 0; i < N * PASSES; ++i ) {
      x = V::f( x );
    }
    keep_value( x );
    double ns =
      std::chrono::duration<double, std::nano>( std::chrono::steady_clock::now() - t0 ).count();
    best = ns / ( N * PASSES ) < best ? ns / ( N * PASSES ) : best;
  }
  return best;
}

struct Stats {
  double max = 0, sum = 0, sumlen = 0, maxlen = 0;
  long   n = 0, same = 0, vecs = 0;
};

static double ulp_f( float x ) { return std::ldexp( 1.0, std::ilogb( x ) - 23 ); }
static double ulp_d( double x ) { return std::ldexp( 1.0, std::ilogb( x ) - 52 ); }

int main() {
  std::mt19937_64                        rng( 11 );
  std::uniform_real_distribution<double> u( -1, 1 );
  std::uniform_int_distribution<int>     ex( -30, 30 );
  const int                              M = 2000000;

  // float: reference a / sqrt( s ) in double (s is the float dot, exactly representable)
  Stats sf[5];
  for( int k = 0; k < M; ++k ) {
    int   e = ex( rng );
    float v[4];
    for( float &x : v ) {
      x = (float)std::ldexp( u( rng ), e );
    }
    __m128 a = _mm_loadu_ps( v ), s = dot_bc( a );
    double sd   = _mm_cvtss_f32( s );
    __m128 r[5] = { F0::f( a ), F1::f( a ), F2::f( a ), F3::f( a ), F4::f( a ) };
    for( int m = 0; m < 5; ++m ) {
      float o[4], o0[4];
      _mm_storeu_ps( o, r[m] );
      _mm_storeu_ps( o0, r[0] );
      double len2 = 0;
      for( int i = 0; i < 4; ++i ) {
        if( v[i] == 0 ) {
          continue;
        }
        double ref = v[i] / std::sqrt( sd );
        double err = std::fabs( o[i] - ref ) / ulp_f( (float)ref );
        sf[m].max  = err > sf[m].max ? err : sf[m].max;
        sf[m].sum += err;
        sf[m].n++;
        sf[m].same += o[i] == o0[i];
        len2 += (double)o[i] * o[i];
      }
      double le =
        std::fabs( std::sqrt( len2 ) - 1 ) / std::ldexp( 1.0, -23 ); // |len - 1| in float eps
      sf[m].maxlen = le > sf[m].maxlen ? le : sf[m].maxlen;
      sf[m].sumlen += le;
      sf[m].vecs++;
    }
  }
  // double: reference from double-double, v = a / sqrt( s ) = t + dt - t dq / q
  Stats sd4[4];
  for( int k = 0; k < M; ++k ) {
    int    e = ex( rng );
    double v[4];
    for( double &x : v ) {
      x = std::ldexp( u( rng ), e );
    }
    __m256d a    = _mm256_loadu_pd( v );
    double  s    = _mm256_cvtsd_f64( dot_bc_d( a ) );
    double  q    = std::sqrt( s );
    double  dq   = std::fma( -q, q, s ) / ( 2 * q );
    __m256d r[4] = { D0::f( a ), D1::f( a ), D3::f( a ), D4::f( a ) };
    double  o0[4];
    _mm256_storeu_pd( o0, r[0] );
    for( int m = 0; m < 4; ++m ) {
      double o[4];
      _mm256_storeu_pd( o, r[m] );
      double lensum = 0, lenc = 0; // |len - 1| via the deviation of sum o^2 from 1
      for( int i = 0; i < 4; ++i ) {
        double t   = v[i] / q;
        double dt  = std::fma( -t, q, v[i] ) / q;
        double err = std::fabs( ( o[i] - t ) - dt + t * dq / q ) / ulp_d( t );
        sd4[m].max = err > sd4[m].max ? err : sd4[m].max;
        sd4[m].sum += err;
        sd4[m].n++;
        sd4[m].same += o[i] == o0[i];
        lensum += o[i] * o[i];
        lenc += std::fma( o[i], o[i], -o[i] * o[i] );
      }
      double le     = std::fabs( ( lensum - 1 ) + lenc ) / 2 / std::ldexp( 1.0, -52 );
      sd4[m].maxlen = le > sd4[m].maxlen ? le : sd4[m].maxlen;
      sd4[m].sumlen += le;
      sd4[m].vecs++;
    }
  }

  std::vector<__m128>  fa( N ), fo( N );
  std::vector<__m256d> da( N ), dout( N );
  for( int i = 0; i < N; ++i ) {
    fa[i] = _mm_setr_ps( (float)u( rng ), (float)u( rng ), (float)u( rng ), (float)u( rng ) );
    da[i] = _mm256_setr_pd( u( rng ), u( rng ), u( rng ), u( rng ) );
  }
  const char *fn[5] =
    { "a / sqrt( s )        ", "a * ( 1 / sqrt( s ) )", "a * rsqrt( s )       ",
      "a * rsqrt + 1 Newton  ", "a * rsqrt + 2 Newton  " };
  double tf[5] =
    { kit_thr<F0>( fa.data(), fo.data() ), kit_thr<F1>( fa.data(), fo.data() ),
      kit_thr<F2>( fa.data(), fo.data() ), kit_thr<F3>( fa.data(), fo.data() ),
      kit_thr<F4>( fa.data(), fo.data() ) };
  __m128 x0    = _mm_setr_ps( 0.3f, -0.5f, 0.6f, 0.2f );
  double lf[5] = {
    kit_lat<F0>( x0 ), kit_lat<F1>( x0 ), kit_lat<F2>( x0 ), kit_lat<F3>( x0 ), kit_lat<F4>( x0 )
  };
  std::printf(
    "float (sse, no FMA)    elem ulp max / mean   |len-1| eps max / mean   same as "
    "a/sqrt   thr / lat ns\n"
  );
  for( int m = 0; m < 5; ++m ) {
    std::printf(
      "  %s  %8.3f / %.3f        %8.3f / %.3f           %6.2f%%       %.2f / %.2f\n", fn[m],
      sf[m].max, sf[m].sum / sf[m].n, sf[m].maxlen, sf[m].sumlen / sf[m].vecs,
      100.0 * sf[m].same / sf[m].n, tf[m], lf[m]
    );
  }
  const char *dn[4] =
    { "a / sqrt( s )        ", "a * ( 1 / sqrt( s ) )", "a * rsqrt + 3 Newton  ",
      "a * rsqrt + 4 Newton  " };
  double td[4] =
    { kit_thr<D0>( da.data(), dout.data() ), kit_thr<D1>( da.data(), dout.data() ),
      kit_thr<D3>( da.data(), dout.data() ), kit_thr<D4>( da.data(), dout.data() ) };
  __m256d y0    = _mm256_setr_pd( 0.3, -0.5, 0.6, 0.2 );
  double  ld[4] = { kit_lat<D0>( y0 ), kit_lat<D1>( y0 ), kit_lat<D3>( y0 ), kit_lat<D4>( y0 ) };
  {
    double t = kit_thr<F3g>( fa.data(), fo.data() ), l = kit_lat<F3g>( x0 );
    // fallback taken every time: tiny vectors (s denormal)
    std::vector<__m128> tiny( N );
    for( int i = 0; i < N; ++i ) {
      tiny[i] = _mm_mul_ps( fa[i], _mm_set1_ps( 1e-21f ) );
    }
    double tt = kit_thr<F3g>( tiny.data(), fo.data() );
    // fallback at random for 1 in 16 vectors: the predictor's worst case at a realistic rate
    std::vector<__m128> mix( fa );
    std::mt19937        r2( 3 );
    for( int i = 0; i < N; ++i ) {
      if( r2() % 16 == 0 ) {
        mix[i] = tiny[i];
      }
    }
    double tm = kit_thr<F3g>( mix.data(), fo.data() ), t0m = kit_thr<F0>( mix.data(), fo.data() );
    std::printf(
      "  guarded rsqrt + 1 Newton: thr %.2f / lat %.2f ns; all fallback %.2f; 1 in 16 "
      "at random %.2f "
      "(a / sqrt on the same data %.2f)\n",
      t, l, tt, tm, t0m
    );
  }
  std::printf( "double (avx2, FMA)\n" );
  for( int m = 0; m < 4; ++m ) {
    std::printf(
      "  %s  %8.3f / %.3f        %8.3f / %.3f           %6.2f%%       %.2f / %.2f\n", dn[m],
      sd4[m].max, sd4[m].sum / sd4[m].n, sd4[m].maxlen, sd4[m].sumlen / sd4[m].vecs,
      100.0 * sd4[m].same / sd4[m].n, td[m], ld[m]
    );
  }
}
