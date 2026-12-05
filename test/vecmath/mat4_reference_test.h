#pragma once
// mat4 and mat4f determinant and inverse, and the mat4f a * b, m * v and v * m, against a copy of
// the scalar formulas over random matrices, at whatever level the tests are built for.
//
// Every level must give the scalar formulas' bits, so the results are compared bit for bit (equal
// bits, or both NaN). Two builds compare within an error bound instead:
// - VECMATH_FAST_SIMD for the operations it may compute in another order (the README lists them):
//   mat4 determinant and inverse.
// - The scalar level on a target with FMA, for mat4 determinant and inverse: clang still fuses
//   their plain a * b - c * d there, until they are written with fmadd.
// The references fuse exactly where the library does with VECMATH_HAS_FMA (std::fma here; mat4f
// only, mat4 is not fused yet) and nowhere else (clang's pragma below; MSVC does not fuse at
// -fp:precise).
#include <cmath>
#include <cstring>
#include <random>

namespace styx {
  namespace mat4_reference_test {
#if defined( VECMATH_SCALAR ) && defined( __clang__ ) && defined( __FMA__ )
    const bool scalar_fused = true;
#else
    const bool scalar_fused = false;
#endif
#if defined( VECMATH_FAST_SIMD_ON )
    const bool fast_mat4 = true;
#else
    const bool fast_mat4 = false;
#endif

    // Row-major 4x4, element ( i, j ) at x[4 * i + j].
    template <typename T> struct M16 {
      T x[16];
    };

#if defined( VECMATH_HAS_FMA )
    const bool lib_fma = true;
#else
    const bool lib_fma = false;
#endif

    // a b + c and a b - c, fused when F (mat4f with VECMATH_HAS_FMA) as the library's fmadd and
    // fmsub, else rounded twice.
    template <typename T> T ma( bool f, T a, T b, T c ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
      return f ? std::fma( a, b, c ) : a * b + c;
    }

    template <typename T> T ms( bool f, T a, T b, T c ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
      return f ? std::fma( a, b, -c ) : a * b - c;
    }

    // f: fuse as the library does with FMA (the mat4f code since the FMA step for mat4f).
    template <typename T> T det_ref( const M16<T> &m, bool f ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
      // clang-format off
      T m00 = m.x[0],  m01 = m.x[1],  m02 = m.x[2],  m03 = m.x[3];
      T m10 = m.x[4],  m11 = m.x[5],  m12 = m.x[6],  m13 = m.x[7];
      T m20 = m.x[8],  m21 = m.x[9],  m22 = m.x[10], m23 = m.x[11];
      T m30 = m.x[12], m31 = m.x[13], m32 = m.x[14], m33 = m.x[15];
      // clang-format on
      T a01 = ms( f, m00, m11, m01 * m10 );
      T a12 = ms( f, m01, m12, m02 * m11 );
      T a23 = ms( f, m02, m13, m03 * m12 );
      T a30 = ms( f, m03, m10, m00 * m13 );
      T a02 = ms( f, m00, m12, m02 * m10 );
      T a13 = ms( f, m01, m13, m03 * m11 );
      T b01 = ms( f, m20, m31, m21 * m30 );
      T b12 = ms( f, m21, m32, m22 * m31 );
      T b23 = ms( f, m22, m33, m23 * m32 );
      T b30 = ms( f, m23, m30, m20 * m33 );
      T b02 = ms( f, m20, m32, m22 * m30 );
      T b13 = ms( f, m21, m33, m23 * m31 );
      T s0  = ms( f, a01, b23, a02 * b13 );
      T s1  = ms( f, a12, -b30, a13 * b02 );
      return ma( f, a23, b01, s0 ) + ma( f, a30, -b12, s1 );
    }

    template <typename T> M16<T> inv_ref( const M16<T> &m, bool f ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
      // clang-format off
      T a0 = m.x[0],  a1 = m.x[1],  b0 = m.x[2],  b1 = m.x[3];
      T a2 = m.x[4],  a3 = m.x[5],  b2 = m.x[6],  b3 = m.x[7];
      T c0 = m.x[8],  c1 = m.x[9],  d0 = m.x[10], d1 = m.x[11];
      T c2 = m.x[12], c3 = m.x[13], d2 = m.x[14], d3 = m.x[15];
      // clang-format on
      T det_a = ms( f, a0, a3, a1 * a2 );
      T det_b = ms( f, b0, b3, b1 * b2 );
      T det_c = ms( f, c0, c3, c1 * c2 );
      T det_d = ms( f, d0, d3, d1 * d2 );
      T dc0   = ms( f, d3, c0, d1 * c2 );
      T dc1   = ms( f, d3, c1, d1 * c3 );
      T dc2   = ms( f, d0, c2, d2 * c0 );
      T dc3   = ms( f, d0, c3, d2 * c1 );
      T ab0   = ms( f, a3, b0, a1 * b2 );
      T ab1   = ms( f, a3, b1, a1 * b3 );
      T ab2   = ms( f, a0, b2, a2 * b0 );
      T ab3   = ms( f, a0, b3, a2 * b1 );
      T x0    = ms( f, det_d, a0, ma( f, b0, dc0, b1 * dc2 ) );
      T x1    = ms( f, det_d, a1, ma( f, b1, dc3, b0 * dc1 ) );
      T x2    = ms( f, det_d, a2, ma( f, b2, dc0, b3 * dc2 ) );
      T x3    = ms( f, det_d, a3, ma( f, b3, dc3, b2 * dc1 ) );
      T y0    = ms( f, det_b, c0, ms( f, d0, ab3, d1 * ab2 ) );
      T y1    = ms( f, det_b, c1, ms( f, d1, ab0, d0 * ab1 ) );
      T y2    = ms( f, det_b, c2, ms( f, d2, ab3, d3 * ab2 ) );
      T y3    = ms( f, det_b, c3, ms( f, d3, ab0, d2 * ab1 ) );
      T z0    = ms( f, det_c, b0, ms( f, a0, dc3, a1 * dc2 ) );
      T z1    = ms( f, det_c, b1, ms( f, a1, dc0, a0 * dc1 ) );
      T z2    = ms( f, det_c, b2, ms( f, a2, dc3, a3 * dc2 ) );
      T z3    = ms( f, det_c, b3, ms( f, a3, dc0, a2 * dc1 ) );
      T w0    = ms( f, det_a, d0, ma( f, c0, ab0, c1 * ab2 ) );
      T w1    = ms( f, det_a, d1, ma( f, c1, ab3, c0 * ab1 ) );
      T w2    = ms( f, det_a, d2, ma( f, c2, ab0, c3 * ab2 ) );
      T w3    = ms( f, det_a, d3, ma( f, c3, ab3, c2 * ab1 ) );
      T r     = T( 1 ) / ( ms( f, a0, x3, a1 * x2 ) + ms( f, b0, z3, b1 * z2 ) );
      // clang-format off
      M16<T> o = { {
         x3 * r, -x1 * r,  y3 * r, -y1 * r,
        -x2 * r,  x0 * r, -y2 * r,  y0 * r,
         z3 * r, -z1 * r,  w3 * r, -w1 * r,
        -z2 * r,  z0 * r, -w2 * r,  w0 * r
      } };
      // clang-format on
      return o;
    }

    template <typename T> bool same_bits( T a, T b ) {
      if( a != a && b != b ) {
        return true;
      }
      return std::memcmp( &a, &b, sizeof( T ) ) == 0;
    }

    template <typename T> T abs_of( T a ) { return a < 0 ? -a : a; }

    // Random matrices with entries in [ -1, 1 ]. Diagonally dominant ones (4 added to the diagonal)
    // are well conditioned (condition number below 10), which the error bounds rely on; the
    // others, every 5th with an element set to +0 or -0, are only compared bit for bit.
    template <typename T> M16<T> random_matrix( std::mt19937_64 &rng, int k, bool dominant ) {
      std::uniform_real_distribution<double> u( -1.0, 1.0 );
      M16<T>                                 m;
      for( int i = 0; i < 16; ++i ) {
        m.x[i] = T( u( rng ) );
      }
      if( dominant ) {
        for( int i = 0; i < 4; ++i ) {
          m.x[5 * i] += m.x[5 * i] < 0 ? T( -4 ) : T( 4 );
        }
      } else if( k % 5 == 0 ) {
        m.x[k % 16] = ( k / 5 ) % 2 == 0 ? T( 0 ) : -T( 0 );
      }
      return m;
    }

    // Runs n matrices through determinant and inverse of the matrix type MT and compares them
    // with the reference: bit for bit when exact, else within the bounds below (eps = the type's
    // epsilon):
    //   determinant: 64 eps times the product of the rows' absolute sums (a bound on |det|)
    //   inverse:     64 eps times the largest absolute element of the reference inverse
    // A wrong lane or term is off by far more than either.
    template <typename T, typename MT> void check( bool exact, bool fused, T eps, int n ) {
      std::mt19937_64 rng( 0x5eed );
      int             det_bad = 0, inv_bad = 0;
      for( int k = 0; k < n; ++k ) {
        bool   dominant = !exact || k % 2 == 0;
        M16<T> a        = random_matrix<T>( rng, k, dominant );
        // clang-format off
        MT m( a.x[0],  a.x[1],  a.x[2],  a.x[3],
              a.x[4],  a.x[5],  a.x[6],  a.x[7],
              a.x[8],  a.x[9],  a.x[10], a.x[11],
              a.x[12], a.x[13], a.x[14], a.x[15] );
        // clang-format on
        T      det     = determinant( m );
        MT     inv     = inverse( m );
        T      det_r   = det_ref( a, fused );
        M16<T> inv_r   = inv_ref( a, fused );
        T      row_sum = 1;
        T      inv_max = 0;
        for( int i = 0; i < 4; ++i ) {
          T s = 0;
          for( int j = 0; j < 4; ++j ) {
            s += abs_of( a.x[4 * i + j] );
            inv_max =
              abs_of( inv_r.x[4 * i + j] ) > inv_max ? abs_of( inv_r.x[4 * i + j] ) : inv_max;
          }
          row_sum *= s;
        }
        if( exact ? !same_bits( det, det_r ) : !( abs_of( det - det_r ) <= 64 * eps * row_sum ) ) {
          ++det_bad;
        }
        bool inv_ok = true;
        for( int i = 0; i < 4; ++i ) {
          for( int j = 0; j < 4; ++j ) {
            T x = inv( i, j ), r = inv_r.x[4 * i + j];
            if( exact ? !same_bits( x, r ) : !( abs_of( x - r ) <= 64 * eps * inv_max ) ) {
              inv_ok = false;
            }
          }
        }
        if( !inv_ok ) {
          ++inv_bad;
        }
      }
      CHECK( det_bad == 0 );
      CHECK( inv_bad == 0 );
    }

    TEST_CASE( "mat4 determinant and inverse match the scalar formulas" ) {
      check<fp64, mat4>( !fast_mat4 && !scalar_fused, false, fp64( 2.220446049250313e-16 ), 20000 );
    }

    TEST_CASE( "mat4f determinant and inverse match the scalar formulas" ) {
      check<fp32, mat4f>( true, lib_fma, fp32( 1.1920929e-07 ), 20000 );
    }

    // a * b + c as the library computes it.
    inline fp32 mul_add_ref( fp32 a, fp32 b, fp32 c ) { return ma( lib_fma, a, b, c ); }

    TEST_CASE( "mat4f a * b matches the scalar formula" ) {
      std::mt19937_64 rng( 0x5eed );
      int             bad = 0;
      for( int k = 0; k < 20000; ++k ) {
        M16<fp32> a = random_matrix<fp32>( rng, k, false );
        M16<fp32> b = random_matrix<fp32>( rng, k + 1, false );
        // clang-format off
        mat4f ma( a.x[0],  a.x[1],  a.x[2],  a.x[3],  a.x[4],  a.x[5],  a.x[6],  a.x[7],
                  a.x[8],  a.x[9],  a.x[10], a.x[11], a.x[12], a.x[13], a.x[14], a.x[15] );
        mat4f mb( b.x[0],  b.x[1],  b.x[2],  b.x[3],  b.x[4],  b.x[5],  b.x[6],  b.x[7],
                  b.x[8],  b.x[9],  b.x[10], b.x[11], b.x[12], b.x[13], b.x[14], b.x[15] );
        // clang-format on
        mat4f p  = ma * mb;
        bool  ok = true;
        for( int i = 0; i < 4; ++i ) {
          for( int j = 0; j < 4; ++j ) {
            // fma( a3, b3, fma( a2, b2, fma( a0, b0, a1 b1 ) ) )
            fp32 a1b1 = a.x[4 * i + 1] * b.x[4 + j];
            fp32 s    = mul_add_ref( a.x[4 * i], b.x[j], a1b1 );
            s         = mul_add_ref( a.x[4 * i + 2], b.x[8 + j], s );
            s         = mul_add_ref( a.x[4 * i + 3], b.x[12 + j], s );
            if( !same_bits( p( i, j ), s ) ) {
              ok = false;
            }
          }
        }
        if( !ok ) {
          ++bad;
        }
      }
      CHECK( bad == 0 );
    }

    TEST_CASE( "mat4f m * v and v * m match the scalar formulas" ) {
      std::mt19937_64 rng( 0x5eed );
      int             bad = 0;
      for( int k = 0; k < 20000; ++k ) {
        M16<fp32> a = random_matrix<fp32>( rng, k, false );
        M16<fp32> b = random_matrix<fp32>( rng, k + 1, false );
        // clang-format off
        mat4f m( a.x[0],  a.x[1],  a.x[2],  a.x[3],  a.x[4],  a.x[5],  a.x[6],  a.x[7],
                 a.x[8],  a.x[9],  a.x[10], a.x[11], a.x[12], a.x[13], a.x[14], a.x[15] );
        // clang-format on
        fp32  v[4] = { b.x[0], b.x[1], b.x[2], b.x[3] };
        vec4f vv( v[0], v[1], v[2], v[3] );
        vec4f mv = m * vv;
        vec4f vm = vv * m;
        bool  ok = true;
        for( int i = 0; i < 4; ++i ) {
          // fma( mi3, v3, fma( mi2, v2, fma( mi0, v0, mi1 v1 ) ) ) and the same with column i
          fp32 s = mul_add_ref( a.x[4 * i], v[0], a.x[4 * i + 1] * v[1] );
          s      = mul_add_ref( a.x[4 * i + 2], v[2], s );
          s      = mul_add_ref( a.x[4 * i + 3], v[3], s );
          fp32 t = mul_add_ref( v[0], a.x[i], v[1] * a.x[4 + i] );
          t      = mul_add_ref( v[2], a.x[8 + i], t );
          t      = mul_add_ref( v[3], a.x[12 + i], t );
          if( !same_bits( mv.a[i], s ) || !same_bits( vm.a[i], t ) ) {
            ok = false;
          }
        }
        if( !ok ) {
          ++bad;
        }
      }
      CHECK( bad == 0 );
    }
  } // namespace mat4_reference_test
} // namespace styx
