// Checks every mat4f operation of the library against the scalar formula it follows, bit for bit,
// and measures how far the plain and the fused a * b are from the exact product.
//
// With FMA (levels v3 and v4, and the scalar level on an FMA target) a * b fuses its sums:
// r = fma( a3, b3, fma( a2, b2, fma( a0, b0, a1 * b1 ) ) ) per element, the order clang fuses the
// scalar formula in on an FMA CPU. Without it it adds the four products unfused,
// ( ( a0 * b0 + a1 * b1 ) + a2 * b2 ) + a3 * b3. m * v and v * m are summed the same way, and
// the determinant and inverse fuse each a b - c d and a b + c d on its first product with FMA
// (src/vecmath/scalar/mat4_float.inl). The other operations follow the scalar formulas on every
// level: element-wise +, -, * and / (as a product with 1 / s), negation (0 - x on the SIMD levels,
// -x in the scalar code), the transpose, == and !=, the constructors and identity(). Every element
// must have the bits of its formula (any NaN counts as equal to any NaN).
//
// Accuracy of a * b: both formulas against the product in double (each product of two floats is
// exact in double, and the sums' rounding is far below a float ulp). The error is counted in ulps
// of the sum of the products' magnitudes, the scale of the formulas' error bounds; ulps of the
// result itself would blow up wherever the products cancel. Built with clang for an FMA CPU it
// also checks that clang's own fusion of the scalar formula gives the fused formula's bits.
//
// Build it once per CPU level (zig build mat4f-avx-exact runs v4, v3, avx, v2 and v1, each for
// its oldest CPU, and leaves out a level this machine lacks).
//
// Inputs: 1 000 000 random pairs (elements in [-10, 10]); every 5th has a zero or -0 element in
// each matrix, every 13th an infinity in one of them.
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
#define NOMINMAX // styx's timer includes windows.h; keep std::min / std::max usable
#include "../../src/styx.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>

#if defined( VECMATH_HAS_AVX512 )
static const char *path = "avx (avx512 branches)";
#elif defined( VECMATH_HAS_AVX2 )
static const char *path = "avx (avx2 branches)";
#elif defined( VECMATH_HAS_AVX )
static const char *path = "avx";
#elif defined( VECMATH_HAS_SSE4 )
static const char *path = "sse4";
#elif defined( VECMATH_HAS_SSE2 )
static const char *path = "sse2";
#else
static const char *path = "float";
#endif
// The library fuses a * b with VECMATH_HAS_FMA (v3, v4, and the scalar level on an FMA target).
#if defined( VECMATH_HAS_FMA )
static const bool fused = true;
#else
static const bool fused = false;
#endif

// The scalar library formula (src/vecmath/scalar/mat4_float.inl), unfused; a and b row-major.
static float plain( const float *a, const float *b, int i, int j ) {
  return a[i * 4] * b[j] + a[i * 4 + 1] * b[4 + j] + a[i * 4 + 2] * b[8 + j] +
         a[i * 4 + 3] * b[12 + j];
}

// The same, fused as the library fuses it with VECMATH_HAS_FMA (and as clang fuses it).
static float fused_formula( const float *a, const float *b, int i, int j ) {
  float s = std::fma( a[i * 4], b[j], a[i * 4 + 1] * b[4 + j] );
  s       = std::fma( a[i * 4 + 2], b[8 + j], s );
  return std::fma( a[i * 4 + 3], b[12 + j], s );
}

#if defined( __clang__ ) && defined( __FMA__ )
// The scalar formula as clang builds it by default (contraction on).
static float     clang_contracted( const float *a, const float *b, int i, int j ) {
#pragma clang fp contract( on )
  return a[i * 4] * b[j] + a[i * 4 + 1] * b[4 + j] + a[i * 4 + 2] * b[8 + j] +
         a[i * 4 + 3] * b[12 + j];
}
#endif

static double exact( const float *a, const float *b, int i, int j ) {
  return ( static_cast<double>( a[i * 4] ) * b[j] +
           static_cast<double>( a[i * 4 + 1] ) * b[4 + j] ) +
         ( static_cast<double>( a[i * 4 + 2] ) * b[8 + j] +
           static_cast<double>( a[i * 4 + 3] ) * b[12 + j] );
}

// Sum of the products' magnitudes, in double.
static double scale( const float *a, const float *b, int i, int j ) {
  double s = 0;
  for( int k = 0; k < 4; ++k ) {
    s += std::fabs( static_cast<double>( a[i * 4 + k] ) * b[k * 4 + j] );
  }
  return s;
}

// Distance of r from the exact value e, in float ulps of the scale s (finite results only).
static double ulps( float r, double e, double s ) {
  float  m   = static_cast<float>( s ) > 1e-30f ? static_cast<float>( s ) : 1e-30f;
  double ulp = std::nextafter( m, std::numeric_limits<float>::infinity() ) - m;
  return std::fabs( r - e ) / ulp;
}

// a * b + c and a * b - c as the library's fmadd and fmsub: fused with VECMATH_HAS_FMA.
static float mul_add( float a, float b, float c ) {
  return fused ? std::fma( a, b, c ) : a * b + c;
}
static float mul_sub( float a, float b, float c ) {
  return fused ? std::fma( a, b, -c ) : a * b - c;
}

// The scalar m * v and v * m: fma( x3, y3, fma( x2, y2, fma( x0, y0, x1 y1 ) ) ).
static float sum4(
  float x0, float y0, float x1, float y1, float x2, float y2, float x3, float y3
) {
  return mul_add( x3, y3, mul_add( x2, y2, mul_add( x0, y0, x1 * y1 ) ) );
}

// The scalar determinant: Laplace expansion along rows 0 and 1
// (src/vecmath/scalar/mat4_float.inl).
static float det_formula( const float *M ) {
  float m00 = M[0], m01 = M[1], m02 = M[2], m03 = M[3], m10 = M[4], m11 = M[5], m12 = M[6];
  float m13 = M[7], m20 = M[8], m21 = M[9], m22 = M[10], m23 = M[11], m30 = M[12], m31 = M[13];
  float m32 = M[14], m33 = M[15];
  float a01 = mul_sub( m00, m11, m01 * m10 ), a12 = mul_sub( m01, m12, m02 * m11 );
  float a23 = mul_sub( m02, m13, m03 * m12 ), a30 = mul_sub( m03, m10, m00 * m13 );
  float a02 = mul_sub( m00, m12, m02 * m10 ), a13 = mul_sub( m01, m13, m03 * m11 );
  float b01 = mul_sub( m20, m31, m21 * m30 ), b12 = mul_sub( m21, m32, m22 * m31 );
  float b23 = mul_sub( m22, m33, m23 * m32 ), b30 = mul_sub( m23, m30, m20 * m33 );
  float b02 = mul_sub( m20, m32, m22 * m30 ), b13 = mul_sub( m21, m33, m23 * m31 );
  float s0 = mul_sub( a01, b23, a02 * b13 ), s1 = mul_sub( a12, -b30, a13 * b02 );
  return mul_add( a23, b01, s0 ) + mul_add( a30, -b12, s1 );
}
// The scalar inverse: the 2x2 block method (src/vecmath/scalar/mat4_float.inl).
static void inverse_formula( const float *M, float *r ) {
  float a0 = M[0], a1 = M[1], b0 = M[2], b1 = M[3], a2 = M[4], a3 = M[5], b2 = M[6], b3 = M[7];
  float c0 = M[8], c1 = M[9], d0 = M[10], d1 = M[11], c2 = M[12], c3 = M[13], d2 = M[14];
  float d3    = M[15];
  float det_a = mul_sub( a0, a3, a1 * a2 ), det_b = mul_sub( b0, b3, b1 * b2 );
  float det_c = mul_sub( c0, c3, c1 * c2 ), det_d = mul_sub( d0, d3, d1 * d2 );
  float dc0 = mul_sub( d3, c0, d1 * c2 ), dc1 = mul_sub( d3, c1, d1 * c3 );
  float dc2 = mul_sub( d0, c2, d2 * c0 ), dc3 = mul_sub( d0, c3, d2 * c1 );
  float ab0 = mul_sub( a3, b0, a1 * b2 ), ab1 = mul_sub( a3, b1, a1 * b3 );
  float ab2 = mul_sub( a0, b2, a2 * b0 ), ab3 = mul_sub( a0, b3, a2 * b1 );
  float x0 = mul_sub( det_d, a0, mul_add( b0, dc0, b1 * dc2 ) );
  float x1 = mul_sub( det_d, a1, mul_add( b1, dc3, b0 * dc1 ) );
  float x2 = mul_sub( det_d, a2, mul_add( b2, dc0, b3 * dc2 ) );
  float x3 = mul_sub( det_d, a3, mul_add( b3, dc3, b2 * dc1 ) );
  float y0 = mul_sub( det_b, c0, mul_sub( d0, ab3, d1 * ab2 ) );
  float y1 = mul_sub( det_b, c1, mul_sub( d1, ab0, d0 * ab1 ) );
  float y2 = mul_sub( det_b, c2, mul_sub( d2, ab3, d3 * ab2 ) );
  float y3 = mul_sub( det_b, c3, mul_sub( d3, ab0, d2 * ab1 ) );
  float z0 = mul_sub( det_c, b0, mul_sub( a0, dc3, a1 * dc2 ) );
  float z1 = mul_sub( det_c, b1, mul_sub( a1, dc0, a0 * dc1 ) );
  float z2 = mul_sub( det_c, b2, mul_sub( a2, dc3, a3 * dc2 ) );
  float z3 = mul_sub( det_c, b3, mul_sub( a3, dc0, a2 * dc1 ) );
  float w0 = mul_sub( det_a, d0, mul_add( c0, ab0, c1 * ab2 ) );
  float w1 = mul_sub( det_a, d1, mul_add( c1, ab3, c0 * ab1 ) );
  float w2 = mul_sub( det_a, d2, mul_add( c2, ab0, c3 * ab2 ) );
  float w3 = mul_sub( det_a, d3, mul_add( c3, ab3, c2 * ab1 ) );
  float s  = 1.0f / ( mul_sub( a0, x3, a1 * x2 ) + mul_sub( b0, z3, b1 * z2 ) );
  // clang-format off
  float o[16] = {  x3 * s, -x1 * s,  y3 * s, -y1 * s,
               -x2 * s,  x0 * s, -y2 * s,  y0 * s,
                z3 * s, -z1 * s,  w3 * s, -w1 * s,
               -z2 * s,  z0 * s, -w2 * s,  w0 * s };
  // clang-format on
  for( int q = 0; q < 16; ++q ) {
    r[q] = o[q];
  }
}


static bool same( float a, float b ) {
  return std::memcmp( &a, &b, sizeof( a ) ) == 0 || ( a != a && b != b );
}

// Elements of m differing from the 16 values in o.
static long differ( const styx::mat4f &m, const float *o ) {
  long bad = 0;
  for( int k = 0; k < 16; ++k ) {
    bad += !same( m._r[k / 4].a[k % 4], o[k] );
  }
  return bad;
}

static long differ( const styx::vec4f &v, const float *o ) {
  long bad = 0;
  for( int k = 0; k < 4; ++k ) {
    bad += !same( v.a[k], o[k] );
  }
  return bad;
}

static styx::mat4f make( const float *m ) {
  // clang-format off
  return styx::mat4f(
    m[0],  m[1],  m[2],  m[3],
    m[4],  m[5],  m[6],  m[7],
    m[8],  m[9],  m[10], m[11],
    m[12], m[13], m[14], m[15]
  );
  // clang-format on
}

// Differing elements per operation.
struct Counts {
  const char *name[32];
  long        bad[32];
  int         n;
  Counts() : n( 0 ) {}
  void add( const char *op, long b ) {
    for( int k = 0; k < n; ++k ) {
      if( std::strcmp( name[k], op ) == 0 ) {
        bad[k] += b;
        return;
      }
    }
    name[n] = op;
    bad[n]  = b;
    ++n;
  }
};

int main() {
  const int                             count = 1000000;
  std::mt19937_64                       rng( 7 );
  std::uniform_real_distribution<float> u( -10.f, 10.f );
  const float                           inf = std::numeric_limits<float>::infinity();
  Counts                                counts;
  long                                  bad_clang = 0, compared = 0;
  long                                  plain_closer = 0, fused_closer = 0;
  double                                plain_max = 0, fused_max = 0, plain_sum = 0, fused_sum = 0;
  for( int n = 0; n < count; ++n ) {
    float a[16], b[16], v[4], o[16];
    for( int k = 0; k < 16; ++k ) {
      a[k] = u( rng );
      b[k] = u( rng );
    }
    for( int k = 0; k < 4; ++k ) {
      v[k] = u( rng );
    }
    float s = u( rng );
    if( n % 5 == 0 ) {
      float z   = ( n & 1 ) ? -0.f : 0.f;
      a[n % 16] = z;
      b[n % 7]  = z;
      v[n % 4]  = z;
    }
    if( n % 13 == 0 ) {
      float i = ( n & 2 ) ? -inf : inf;
      if( n & 4 ) {
        a[n % 16] = i;
      } else {
        b[n % 16] = i;
      }
    }
    styx::mat4f A = make( a ), B = make( b );
    styx::vec4f V( v[0], v[1], v[2], v[3] );

    // a * b and its accuracy
    styx::mat4f R = A * B;
    for( int i = 0; i < 4; ++i ) {
      for( int j = 0; j < 4; ++j ) {
        float p      = plain( a, b, i, j );
        float f      = fused_formula( a, b, i, j );
        o[i * 4 + j] = fused ? f : p;
#if defined( __clang__ ) && defined( __FMA__ )
        bad_clang += !same( clang_contracted( a, b, i, j ), f );
#endif
        if( std::isfinite( p ) && std::isfinite( f ) ) {
          double e  = exact( a, b, i, j );
          double sc = scale( a, b, i, j );
          double up = ulps( p, e, sc ), uf = ulps( f, e, sc );
          plain_max = up > plain_max ? up : plain_max;
          fused_max = uf > fused_max ? uf : fused_max;
          plain_sum += up;
          fused_sum += uf;
          plain_closer += std::fabs( p - e ) < std::fabs( f - e );
          fused_closer += std::fabs( f - e ) < std::fabs( p - e );
          ++compared;
        }
      }
    }
    counts.add( "a * b", differ( R, o ) );
    styx::mat4f C = A;
    C *= B;
    counts.add( "a *= b", differ( C, o ) );

    // element-wise
    for( int k = 0; k < 16; ++k ) {
      o[k] = a[k] + b[k];
    }
    counts.add( "a + b", differ( A + B, o ) );
    C = A;
    C += B;
    counts.add( "a += b", differ( C, o ) );
    for( int k = 0; k < 16; ++k ) {
      o[k] = a[k] - b[k];
    }
    counts.add( "a - b", differ( A - B, o ) );
    C = A;
    C -= B;
    counts.add( "a -= b", differ( C, o ) );
    for( int k = 0; k < 16; ++k ) {
      o[k] = a[k] * b[k];
    }
    counts.add( "per_elem_mul", differ( styx::per_elem_mul( A, B ), o ) );
    // The SIMD code negates as 0 - x (so -( +0 ) = +0), the scalar code as -x.
    for( int k = 0; k < 16; ++k ) {
#if defined( VECMATH_HAS_SSE2 )
      o[k] = 0.f - a[k];
#else
      o[k] = -a[k];
#endif
    }
    counts.add( "-a", differ( -A, o ) );
    counts.add( "+a", differ( +A, a ) );
    for( int k = 0; k < 16; ++k ) {
      o[k] = a[k] * s;
    }
    counts.add( "a * s", differ( A * s, o ) );
    counts.add( "s * a", differ( s * A, o ) );
    C = A;
    C *= s;
    counts.add( "a *= s", differ( C, o ) );
    for( int k = 0; k < 16; ++k ) {
      o[k] = a[k] * ( 1 / s );
    }
    counts.add( "a / s", differ( A / s, o ) );
    C = A;
    C /= s;
    counts.add( "a /= s", differ( C, o ) );

    // transpose, m * v, v * m
    for( int k = 0; k < 16; ++k ) {
      o[k] = a[( k % 4 ) * 4 + k / 4];
    }
    counts.add( "transpose", differ( styx::transpose( A ), o ) );
    for( int i = 0; i < 4; ++i ) {
      o[i] = sum4( a[i * 4], v[0], a[i * 4 + 1], v[1], a[i * 4 + 2], v[2], a[i * 4 + 3], v[3] );
    }
    counts.add( "m * v", differ( A * V, o ) );
    for( int j = 0; j < 4; ++j ) {
      o[j] = sum4( v[0], a[j], v[1], a[4 + j], v[2], a[8 + j], v[3], a[12 + j] );
    }
    counts.add( "v * m", differ( V * A, o ) );

    // determinant, inverse
    float det = det_formula( a );
    counts.add( "determinant", !same( styx::determinant( A ), det ) );
    inverse_formula( a, o );
    counts.add( "inverse", differ( styx::inverse( A ), o ) );

    // comparisons: against a copy, against b, and with one element changed
    bool eq_ab = true;
    for( int k = 0; k < 16; ++k ) {
      eq_ab = eq_ab && a[k] == b[k];
    }
    bool eq_aa = true;
    for( int k = 0; k < 16; ++k ) {
      eq_aa = eq_aa && a[k] == a[k];
    }
    C = A;
    C._r[n % 4].a[( n / 4 ) % 4] += 1.f;
    float c_k   = C._r[n % 4].a[( n / 4 ) % 4];
    bool  eq_ac = eq_aa && c_k == a[( n % 4 ) * 4 + ( n / 4 ) % 4];
    counts.add( "==", ( ( A == B ) != eq_ab ) + ( ( A == A ) != eq_aa ) + ( ( A == C ) != eq_ac ) );
    counts.add( "!=", ( ( A != B ) == eq_ab ) + ( ( A != A ) == eq_aa ) + ( ( A != C ) == eq_ac ) );

    // constructors and identity()
    for( int k = 0; k < 16; ++k ) {
      o[k] = s;
    }
    counts.add( "mat4f( s )", differ( styx::mat4f( s ), o ) );
    counts.add( "mat4f( 16 floats )", differ( A, a ) );
    // clang-format off
    styx::mat4f rows(
      styx::vec4f( a[0], a[1], a[2], a[3] ),
      styx::vec4f( a[4], a[5], a[6], a[7] ),
      styx::vec4f( a[8], a[9], a[10], a[11] ),
      styx::vec4f( a[12], a[13], a[14], a[15] )
    );
    // clang-format on
    counts.add( "mat4f( 4 rows )", differ( rows, a ) );
    double d[16];
    for( int k = 0; k < 16; ++k ) {
      d[k] = static_cast<double>( u( rng ) ) * ( 1 + 1e-9 * k );
      o[k] = static_cast<float>( d[k] );
    }
    // clang-format off
    styx::mat4 D(
      d[0],  d[1],  d[2],  d[3],
      d[4],  d[5],  d[6],  d[7],
      d[8],  d[9],  d[10], d[11],
      d[12], d[13], d[14], d[15]
    );
    // clang-format on
    counts.add( "mat4f( mat4 )", differ( styx::mat4f( D ), o ) );
    for( int k = 0; k < 16; ++k ) {
      o[k] = k % 5 == 0 ? 1.f : 0.f;
    }
    counts.add( "identity", differ( styx::mat4f::identity(), o ) );
  }
  std::printf( "mat4f path: %s; a * b %s\n", path, fused ? "fused" : "plain" );
  long total = 0;
  std::printf( "elements (comparisons for == and !=) differing from the scalar formulas:\n" );
  for( int k = 0; k < counts.n; ++k ) {
    std::printf( "  %-20s %ld\n", counts.name[k], counts.bad[k] );
    total += counts.bad[k];
  }
#if defined( __clang__ ) && defined( __FMA__ )
  std::printf(
    "elements where clang's fusion of the scalar formula differs from the fused one: %ld\n",
    bad_clang
  );
#endif
  std::printf(
    "a * b error against the exact product (%ld finite elements), in ulps of sum |products|:\n"
    "  plain: max %.2f, mean %.4f; closer than fused in %ld\n"
    "  fused: max %.2f, mean %.4f; closer than plain in %ld\n",
    compared, plain_max, plain_sum / compared, plain_closer, fused_max, fused_sum / compared,
    fused_closer
  );
  return total != 0 || bad_clang != 0;
}
