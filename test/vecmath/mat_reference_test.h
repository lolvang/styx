#pragma once
// mat2 and mat3 and their float versions: a * b, *=, v * m, m * v, determinant, inverse, the
// element-wise operations, transpose, == and != against a copy of the scalar formulas over random
// inputs, at whatever level the tests are built for.
//
// Every level must give the scalar formulas' bits, so the results are compared bit for bit (equal
// bits, or both NaN), the unused lanes included (+0). The references fuse exactly where the
// library does with VECMATH_HAS_FMA (see vec_reference_test.h for the helpers and the inputs).
#include "./vec_reference_test.h"

namespace styx {
  namespace mat_reference_test {
    using vec_reference_test::make;
    using vec_reference_test::mul_add;
    using vec_reference_test::mul_sub;
    using vec_reference_test::random_elements;
    using vec_reference_test::same_bits;

    inline mat2  make_m( const fp64 *e, const mat2 * ) { return mat2( e[0], e[1], e[2], e[3] ); }
    inline mat2f make_m( const fp32 *e, const mat2f * ) { return mat2f( e[0], e[1], e[2], e[3] ); }
    inline mat3  make_m( const fp64 *e, const mat3 * ) {
      return mat3( e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8] );
    }
    inline mat3f make_m( const fp32 *e, const mat3f * ) {
      return mat3f( e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8] );
    }

    // x0 y0 + x1 y1 (+ x2 y2) as the library adds them: fmadd( x0, y0, x1 y1 ), then x2 y2 fused
    // into the sum.
    template <typename T> T sum_ref( const T *x, const T *y, int n ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
      T s = mul_add( x[0], y[0], x[1] * y[1] );
      if( n == 3 ) {
        s = mul_add( x[2], y[2], s );
      }
      return s;
    }

    template <typename T> T det_ref( const T *m, int n ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
      if( n == 2 ) {
        return mul_sub( m[0], m[3], m[1] * m[2] );
      }
      T a = m[0], b = m[1], c = m[2], d = m[3], e = m[4], f = m[5], g = m[6], h = m[7], i = m[8];
      T s = mul_add( a * e, i, b * f * g );
      s   = mul_add( c * d, h, s );
      s   = mul_add( -( c * e ), g, s );
      s   = mul_add( -( b * d ), i, s );
      return mul_add( -( a * f ), h, s );
    }

    // mat2: [ m11 -m01 ] [ -m10 m00 ] / det; mat3: the crosses of the columns over
    // det = dot( x0, cross( x1, x2 ) ), fused as the library's dot and cross.
    template <typename T> void inverse_ref( const T *m, int n, T *r ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
      if( n == 2 ) {
        T det = mul_sub( m[0], m[3], m[1] * m[2] );
        r[0]  = m[3] / det;
        r[1]  = -m[1] / det;
        r[2]  = -m[2] / det;
        r[3]  = m[0] / det;
        return;
      }
      T x[3][3], c[3][3];
      for( int j = 0; j < 3; ++j ) {
        for( int i = 0; i < 3; ++i ) {
          x[j][i] = m[i * 3 + j];
        }
      }
      for( int k = 0; k < 3; ++k ) {
        const T *a = x[( k + 1 ) % 3], *b = x[( k + 2 ) % 3];
        c[k][0] = mul_sub( a[1], b[2], a[2] * b[1] );
        c[k][1] = mul_sub( a[2], b[0], a[0] * b[2] );
        c[k][2] = mul_sub( a[0], b[1], a[1] * b[0] );
      }
      T z   = x[0][2] * c[0][2];
      T det = mul_add( x[0][0], c[0][0], x[0][1] * c[0][1] ) + z;
      for( int k = 0; k < 3; ++k ) {
        for( int i = 0; i < 3; ++i ) {
          r[k * 3 + i] = c[k][i] / det;
        }
      }
    }

    // a / b element by element: mat3 and mat3f only (never called for mat2).
    inline mat2  div_elements( const mat2 &a, const mat2 & ) { return a; }
    inline mat2f div_elements( const mat2f &a, const mat2f & ) { return a; }
    inline mat3  div_elements( const mat3 &a, const mat3 &b ) { return a / b; }
    inline mat3f div_elements( const mat3f &a, const mat3f &b ) { return a / b; }

    struct Bad {
      int mul = 0, mul_assign = 0, vm = 0, mv = 0, det = 0, inverse = 0;
    };

    // Row i of m (4 lanes) against e[i * N ..] (N used lanes, the rest +0).
    template <typename T, typename M, int N> bool same_m( const M &m, const T *e ) {
      for( int i = 0; i < N; ++i ) {
        for( int j = 0; j < 4; ++j ) {
          if( !same_bits( m( uint32( i ) ).a[j], j < N ? e[i * N + j] : T( 0 ) ) ) {
            return false;
          }
        }
      }
      return true;
    }
    template <typename T, typename V, int N> bool same_v( const V &v, const T *e ) {
      for( int j = 0; j < 4; ++j ) {
        if( !same_bits( v.a[j], j < N ? e[j] : T( 0 ) ) ) {
          return false;
        }
      }
      return true;
    }

    template <typename T, typename M, typename V, int N> Bad check( int n ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
      std::mt19937_64 rng( 0x3a7 + N );
      Bad             bad;
      for( int k = 0; k < n; ++k ) {
        T ea[12], eb[12], ev[4];
        for( int i = 0; i < 3; ++i ) {
          random_elements( rng, k + i, ea + 4 * i );
          random_elements( rng, k + 5 + i, eb + 4 * i );
        }
        random_elements( rng, k + 9, ev );
        // well-conditioned inputs half the time, so the inverse isn't mostly inf and NaN
        if( k & 1 ) {
          std::uniform_real_distribution<T> u( -1, 1 );
          for( int i = 0; i < N * N; ++i ) {
            ea[i] = u( rng );
          }
        }
        const M a = make_m( ea, (const M *)nullptr ), b = make_m( eb, (const M *)nullptr );
        const V v = make( ev, (const V *)nullptr );
        T       e[9], x[3], y[3];
        for( int i = 0; i < N; ++i ) {
          for( int j = 0; j < N; ++j ) {
            for( int q = 0; q < N; ++q ) {
              x[q] = ea[i * N + q];
              y[q] = eb[q * N + j];
            }
            e[i * N + j] = sum_ref( x, y, N );
          }
        }
        if( !same_m<T, M, N>( a * b, e ) ) {
          ++bad.mul;
        }
        M t = a;
        t *= b;
        if( !same_m<T, M, N>( t, e ) ) {
          ++bad.mul_assign;
        }
        for( int j = 0; j < N; ++j ) {
          for( int q = 0; q < N; ++q ) {
            y[q] = ea[q * N + j];
          }
          e[j] = sum_ref( ev, y, N );
        }
        if( !same_v<T, V, N>( v * a, e ) ) {
          ++bad.vm;
        }
        for( int i = 0; i < N; ++i ) {
          e[i] = sum_ref( ea + i * N, ev, N );
        }
        if( !same_v<T, V, N>( a * v, e ) ) {
          ++bad.mv;
        }
        if( !same_bits( determinant( a ), det_ref( ea, N ) ) ) {
          ++bad.det;
        }
        inverse_ref( ea, N, e );
        if( !same_m<T, M, N>( inverse( a ), e ) ) {
          ++bad.inverse;
        }
      }
      return bad;
    }

    // The element-wise operations, transpose, == and != against the scalar formulas, element by
    // element (the unused lanes must stay +0). Returns the number of inputs with a wrong result.
    template <typename T, typename M, int N> int check_elementwise( int n ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
      std::mt19937_64 rng( 0x5e1 + N );
      const T         special[] = { T( 0 ), -T( 0 ), T( INFINITY ), -T( INFINITY ), T( NAN ) };
      int             bad       = 0;
      for( int k = 0; k < n; ++k ) {
        T ea[12], eb[12], es[4];
        for( int i = 0; i < 3; ++i ) {
          random_elements( rng, k + i, ea + 4 * i );
          random_elements( rng, k + 5 + i, eb + 4 * i );
        }
        if( k % 7 == 0 ) {
          for( int i = 0; i < N * N; i += 2 ) {
            eb[i] = ea[i]; // some equal elements for == and !=
          }
        }
        if( k % 9 == 0 ) {
          for( int i = 0; i < N * N; ++i ) {
            eb[i] = ea[i];
          }
        }
        random_elements( rng, k + 3, es );
        T s = k % 5 == 0 ? special[( k / 5 ) % 5] : es[0];

        const M a = make_m( ea, (const M *)nullptr ), b = make_m( eb, (const M *)nullptr );
        T       e[9];
        bool    ok = true;
        // clang-format off
#define STYX_ELEMENTWISE( LIB, EXPR )                                                              \
  for( int q = 0; q < N * N; ++q ) {                                                               \
    e[q] = EXPR;                                                                                   \
  }                                                                                                \
  ok = ok && same_m<T, M, N>( LIB, e );
        // clang-format on
        STYX_ELEMENTWISE( -a, -ea[q] )
        STYX_ELEMENTWISE( a + b, ea[q] + eb[q] )
        STYX_ELEMENTWISE( a - b, ea[q] - eb[q] )
        STYX_ELEMENTWISE( a * s, ea[q] * s )
        STYX_ELEMENTWISE( s * a, ea[q] * s )
        STYX_ELEMENTWISE( a / s, ea[q] / s )
        STYX_ELEMENTWISE( per_elem_mul( a, b ), ea[q] * eb[q] )
        if( N == 3 ) {
          STYX_ELEMENTWISE( div_elements( a, b ), ea[q] / eb[q] )
        }
        STYX_ELEMENTWISE( transpose( a ), ea[( q % N ) * N + q / N] )
        M t = a;
        t += b;
        STYX_ELEMENTWISE( t, ea[q] + eb[q] )
        t = a;
        t -= b;
        STYX_ELEMENTWISE( t, ea[q] - eb[q] )
        t = a;
        t *= s;
        STYX_ELEMENTWISE( t, ea[q] * s )
        t = a;
        t /= s;
        STYX_ELEMENTWISE( t, ea[q] / s )
#undef STYX_ELEMENTWISE
        bool eq = true, ne = false, self = true;
        for( int q = 0; q < N * N; ++q ) {
          eq   = eq && ea[q] == eb[q];
          ne   = ne || ea[q] != eb[q];
          self = self && ea[q] == ea[q];
        }
        ok = ok && ( a == b ) == eq && ( a != b ) == ne && ( a == a ) == self;
        if( !ok ) {
          ++bad;
        }
      }
      return bad;
    }

    template <typename T, typename M, typename V, int N> void check_type( int n ) {
      CHECK( check_elementwise<T, M, N>( n ) == 0 );
      Bad bad = check<T, M, V, N>( n );
      CHECK( bad.mul == 0 );
      CHECK( bad.mul_assign == 0 );
      CHECK( bad.vm == 0 );
      CHECK( bad.mv == 0 );
      CHECK( bad.det == 0 );
      CHECK( bad.inverse == 0 );
    }

    inline void mat_match( int n ) {
      check_type<fp64, mat2, vec2, 2>( n );
      check_type<fp64, mat3, vec3, 3>( n );
    }

    TEST_CASE( "mat2 and mat3 match the scalar formulas" ) { mat_match( 2000 ); }

    inline void matf_match( int n ) {
      check_type<fp32, mat2f, vec2f, 2>( n );
      check_type<fp32, mat3f, vec3f, 3>( n );
    }

    TEST_CASE( "mat2f and mat3f match the scalar formulas" ) { matf_match( 2000 ); }
  } // namespace mat_reference_test
} // namespace styx
