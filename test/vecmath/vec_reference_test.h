#pragma once
// dot, len_sqr, len and norm of the vectors and quaternions, vec3 cross, and the quaternion
// product, rotate and rotate_fast, against a copy of the scalar formulas over random inputs, at
// whatever level the tests are built for.
//
// Every level must give the scalar formulas' bits, so the results are compared bit for bit (equal
// bits, or both NaN). The references fuse exactly where the library does with VECMATH_HAS_FMA
// (std::fma here) and nowhere else (clang's pragma below; MSVC does not fuse at -fp:precise).
#include <cmath>
#include <cstring>
#include <random>

namespace styx {
  namespace vec_reference_test {
    template <typename T> bool same_bits( T a, T b ) {
      return std::memcmp( &a, &b, sizeof( T ) ) == 0 || ( a != a && b != b );
    }

    // a * b + c and a * b - c as the library computes them (fmadd, fmsub).
    template <typename T> T mul_add( T a, T b, T c ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
#if defined( VECMATH_HAS_FMA )
      return std::fma( a, b, c );
#else
      return a * b + c;
#endif
    }
    template <typename T> T mul_sub( T a, T b, T c ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
#if defined( VECMATH_HAS_FMA )
      return std::fma( a, b, -c );
#else
      return a * b - c;
#endif
    }

    // The scalar formulas: fmadd( a0, b0, a1 b1 ), then the further products added plain, except
    // the float 4-element types, which add the two fused pairs: the order of their sse code.
    template <typename T> T dot_ref( const T *a, const T *b, int n ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
      if( n == 4 && sizeof( T ) == 4 ) {
        return mul_add( a[0], b[0], a[1] * b[1] ) + mul_add( a[2], b[2], a[3] * b[3] );
      }
      T s = mul_add( a[0], b[0], a[1] * b[1] );
      for( int i = 2; i < n; ++i ) {
        s = s + a[i] * b[i];
      }
      return s;
    }

    inline fp32 sqrt_ref( fp32 x ) { return std::sqrt( x ); }
    inline fp64 sqrt_ref( fp64 x ) { return std::sqrt( x ); }

    // Elements in [-100, 100] scaled by 2^-15 .. 2^15, with zeros of both signs, infinities, NaN,
    // a denormal and a large value mixed in, and every 13th vector all -0 (a dot of -0 products is
    // -0, unless a +0 from an unused lane slips into the sum).
    template <typename T> void random_elements( std::mt19937_64 &rng, int k, T *x ) {
      std::uniform_real_distribution<T>  u( -100, 100 );
      std::uniform_int_distribution<int> e( -15, 15 );
      const T                            special[] =
        { T( 0 ),
          -T( 0 ),
          T( INFINITY ),
          -T( INFINITY ),
          T( NAN ),
          sizeof( T ) == 4 ? T( 1e-40f ) : T( 1e-310 ),
          sizeof( T ) == 4 ? T( 3e38f ) : T( 1e308 ) };
      for( int i = 0; i < 4; ++i ) {
        x[i] = std::ldexp( u( rng ), e( rng ) );
      }
      if( k % 11 == 0 ) {
        x[k % 4] = special[( k / 11 ) % 7];
      }
      if( k % 13 == 0 ) {
        for( int i = 0; i < 4; ++i ) {
          x[i] = -T( 0 );
        }
      }
    }

    inline vec2  make( const fp64 *x, const vec2 * ) { return vec2( x[0], x[1] ); }
    inline vec3  make( const fp64 *x, const vec3 * ) { return vec3( x[0], x[1], x[2] ); }
    inline vec4  make( const fp64 *x, const vec4 * ) { return vec4( x[0], x[1], x[2], x[3] ); }
    inline quat  make( const fp64 *x, const quat * ) { return quat( x[0], x[1], x[2], x[3] ); }
    inline vec2f make( const fp32 *x, const vec2f * ) { return vec2f( x[0], x[1] ); }
    inline vec3f make( const fp32 *x, const vec3f * ) { return vec3f( x[0], x[1], x[2] ); }
    inline vec4f make( const fp32 *x, const vec4f * ) { return vec4f( x[0], x[1], x[2], x[3] ); }
    inline quatf make( const fp32 *x, const quatf * ) { return quatf( x[0], x[1], x[2], x[3] ); }

    struct Bad {
      int dot = 0, len_sqr = 0, len = 0, norm = 0;
    };

    // n random pairs of the N-element type V through dot, len_sqr, len and norm; norm's unused
    // lanes must stay +0.
    template <typename T, typename V, int N> Bad check( int n ) {
      std::mt19937_64 rng( 0x5eed + N );
      Bad             bad;
      for( int k = 0; k < n; ++k ) {
        T a[4], b[4];
        random_elements( rng, k, a );
        random_elements( rng, k + 5, b );
        for( int i = N; i < 4; ++i ) {
          a[i] = 0;
          b[i] = 0;
        }
        V va = make( a, (const V *)nullptr );
        V vb = make( b, (const V *)nullptr );
        T aa = dot_ref( a, a, N );
        if( !same_bits( dot( va, vb ), dot_ref( a, b, N ) ) ) {
          ++bad.dot;
        }
        if( !same_bits( len_sqr( va ), aa ) ) {
          ++bad.len_sqr;
        }
        T l = sqrt_ref( aa );
        if( !same_bits( len( va ), l ) ) {
          ++bad.len;
        }
        V    r  = norm( va );
        bool ok = true;
        for( int i = 0; i < 4; ++i ) {
          if( !same_bits( r.a[i], i < N ? a[i] / l : T( 0 ) ) ) {
            ok = false;
          }
        }
        if( !ok ) {
          ++bad.norm;
        }
      }
      return bad;
    }

    template <typename T, typename V> int check_cross( int n ) {
      std::mt19937_64 rng( 0xc055 );
      int             bad = 0;
      for( int k = 0; k < n; ++k ) {
        T a[4], b[4];
        random_elements( rng, k, a );
        random_elements( rng, k + 5, b );
        V r = cross( make( a, (const V *)nullptr ), make( b, (const V *)nullptr ) );
        T ref[] =
          { mul_sub( a[1], b[2], a[2] * b[1] ), mul_sub( a[2], b[0], a[0] * b[2] ),
            mul_sub( a[0], b[1], a[1] * b[0] ), T( 0 ) };
        bool ok = true;
        for( int i = 0; i < 4; ++i ) {
          if( !same_bits( r.a[i], ref[i] ) ) {
            ok = false;
          }
        }
        if( !ok ) {
          ++bad;
        }
      }
      return bad;
    }

    // The quaternion product a * b and *=: each lane ( ro + io ) + ( jo + ko ), each pair fused on
    // its first product.
    template <typename T, typename Q> int check_quat_mul( int n ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
      std::mt19937_64 rng( 0x9a7 );
      int             bad = 0;
      for( int k = 0; k < n; ++k ) {
        T a[4], b[4];
        random_elements( rng, k, a );
        random_elements( rng, k + 5, b );
        const T ai = a[0], aj = a[1], ak = a[2], ar = a[3];
        const T bi = b[0], bj = b[1], bk = b[2], br = b[3];
        T       ref[] =
          { mul_add( ar, bi, ai * br ) + mul_add( aj, bk, -ak * bj ),
            mul_add( ar, bj, -ai * bk ) + mul_add( aj, br, ak * bi ),
            mul_add( ar, bk, ai * bj ) + mul_add( -aj, bi, ak * br ),
            mul_add( ar, br, -ai * bi ) + mul_add( -aj, bj, -ak * bk ) };
        Q qa = make( a, (const Q *)nullptr ), qb = make( b, (const Q *)nullptr );
        Q r = qa * qb;
        Q t = qa;
        t *= qb;
        bool ok = true;
        for( int i = 0; i < 4; ++i ) {
          if( !same_bits( r.a[i], ref[i] ) || !same_bits( t.a[i], ref[i] ) ) {
            ok = false;
          }
        }
        if( !ok ) {
          ++bad;
        }
      }
      return bad;
    }

    // rotate( v, r ): every product of t and of the result fused into its sum, tr as vec3's dot;
    // w must be +0.
    template <typename T, typename Q, typename V> int check_rotate( int n ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
      std::mt19937_64 rng( 0x707 );
      int             bad = 0;
      for( int k = 0; k < n; ++k ) {
        T q[4], v[4];
        random_elements( rng, k, q );
        random_elements( rng, k + 5, v );
        v[3]       = 0;
        const T ri = q[0], rj = q[1], rk = q[2], rr = q[3];
        T       ti = mul_add( -rk, v[1], mul_add( rr, v[0], rj * v[2] ) );
        T       tj = mul_add( -ri, v[2], mul_add( rr, v[1], rk * v[0] ) );
        T       tk = mul_add( -rj, v[0], mul_add( rr, v[2], ri * v[1] ) );
        T       tr = -( mul_add( ri, v[0], rj * v[1] ) + rk * v[2] );
        T       ref[] =
          { mul_add( tk, rj, mul_add( -tj, rk, mul_sub( ti, rr, tr * ri ) ) ),
            mul_add( ti, rk, mul_add( -tk, ri, mul_sub( tj, rr, tr * rj ) ) ),
            mul_add( tj, ri, mul_add( -ti, rj, mul_sub( tk, rr, tr * rk ) ) ), T( 0 ) };
        V    r  = rotate( make( v, (const V *)nullptr ), make( q, (const Q *)nullptr ) );
        bool ok = true;
        for( int i = 0; i < 4; ++i ) {
          if( !same_bits( r.a[i], ref[i] ) ) {
            ok = false;
          }
        }
        if( !ok ) {
          ++bad;
        }
      }
      return bad;
    }

    // rotate_fast( v, r ): t = 2 cross( u, v ) (cross's fused form, doubled), then
    // fmadd( rr, t, v ) + cross( u, t ); w must be +0.
    template <typename T, typename Q, typename V> int check_rotate_fast( int n ) {
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
      std::mt19937_64 rng( 0x70f );
      int             bad = 0;
      for( int k = 0; k < n; ++k ) {
        T q[4], v[4];
        random_elements( rng, k, q );
        random_elements( rng, k + 5, v );
        v[3]       = 0;
        const T ri = q[0], rj = q[1], rk = q[2], rr = q[3];
        T       tx = mul_sub( rj, v[2], rk * v[1] );
        T       ty = mul_sub( rk, v[0], ri * v[2] );
        T       tz = mul_sub( ri, v[1], rj * v[0] );
        tx         = tx + tx;
        ty         = ty + ty;
        tz         = tz + tz;
        T cx       = mul_sub( rj, tz, rk * ty );
        T cy       = mul_sub( rk, tx, ri * tz );
        T cz       = mul_sub( ri, ty, rj * tx );
        T ref[] =
          { mul_add( rr, tx, v[0] ) + cx, mul_add( rr, ty, v[1] ) + cy,
            mul_add( rr, tz, v[2] ) + cz, T( 0 ) };
        V    r  = rotate_fast( make( v, (const V *)nullptr ), make( q, (const Q *)nullptr ) );
        bool ok = true;
        for( int i = 0; i < 4; ++i ) {
          if( !same_bits( r.a[i], ref[i] ) ) {
            ok = false;
          }
        }
        if( !ok ) {
          ++bad;
        }
      }
      return bad;
    }

    template <typename T, typename V, int N> void check_type( int n ) {
      Bad bad = check<T, V, N>( n );
      CHECK( bad.dot == 0 );
      CHECK( bad.len_sqr == 0 );
      CHECK( bad.len == 0 );
      CHECK( bad.norm == 0 );
    }

    inline void vec_match( int n ) {
      check_type<fp64, vec2, 2>( n );
      check_type<fp64, vec3, 3>( n );
      check_type<fp64, vec4, 4>( n );
      check_type<fp64, quat, 4>( n );
      CHECK( check_cross<fp64, vec3>( n ) == 0 );
      CHECK( check_quat_mul<fp64, quat>( n ) == 0 );
      CHECK( check_rotate<fp64, quat, vec3>( n ) == 0 );
      CHECK( check_rotate_fast<fp64, quat, vec3>( n ) == 0 );
    }

    TEST_CASE( "double vectors and quat match the scalar formulas" ) { vec_match( 2000 ); }

    inline void vecf_match( int n ) {
      check_type<fp32, vec2f, 2>( n );
      check_type<fp32, vec3f, 3>( n );
      check_type<fp32, vec4f, 4>( n );
      check_type<fp32, quatf, 4>( n );
      CHECK( check_cross<fp32, vec3f>( n ) == 0 );
      CHECK( check_quat_mul<fp32, quatf>( n ) == 0 );
      CHECK( check_rotate<fp32, quatf, vec3f>( n ) == 0 );
      CHECK( check_rotate_fast<fp32, quatf, vec3f>( n ) == 0 );
    }

    TEST_CASE( "float vectors and quatf match the scalar formulas" ) { vecf_match( 2000 ); }

    // emin, emax and clamp of zeros of both signs, against the scalar rule: the least is "a below
    // b, then a, else b", the most is "a above b, then a, else b", and clamp is the least of
    // ( the most of lo and a ) and hi. The zeros compare equal, so the second one comes out, at
    // every level. A level whose minimum and maximum order -0 below +0 gives other bits.
    template <typename T, typename V, int N> int signed_zero_min_max_wrong() {
      const T zeros[2] = { T( 0 ), -T( 0 ) };
      int     wrong    = 0;
      for( int i = 0; i < 8; ++i ) {
        T a[4], b[4], c[4];
        for( int k = 0; k < 4; ++k ) {
          // every pairing of signs in every lane, in some round
          a[k] = k < N ? zeros[( i + k ) & 1] : T( 0 );
          b[k] = k < N ? zeros[( ( i >> 1 ) + k ) & 1] : T( 0 );
          c[k] = k < N ? zeros[( ( i >> 2 ) + k ) & 1] : T( 0 );
        }
        const V va = make( a, (V *)nullptr ), vb = make( b, (V *)nullptr ),
                vc    = make( c, (V *)nullptr );
        const V least = emin( va, vb ), most = emax( va, vb ), held = clamp( va, vb, vc );
        for( int k = 0; k < N; ++k ) {
          const T l = a[k] < b[k] ? a[k] : b[k];
          const T m = a[k] > b[k] ? a[k] : b[k];
          const T t = b[k] > a[k] ? b[k] : a[k];
          const T h = t < c[k] ? t : c[k];
          wrong += same_bits( T( least.a[k] ), l ) ? 0 : 1;
          wrong += same_bits( T( most.a[k] ), m ) ? 0 : 1;
          wrong += same_bits( T( held.a[k] ), h ) ? 0 : 1;
        }
      }
      return wrong;
    }

    TEST_CASE( "emin_emax_clamp_of_signed_zeros_match_the_scalar_rule" ) {
      CHECK( ( signed_zero_min_max_wrong<fp64, vec2, 2>() ) == 0 );
      CHECK( ( signed_zero_min_max_wrong<fp64, vec3, 3>() ) == 0 );
      CHECK( ( signed_zero_min_max_wrong<fp64, vec4, 4>() ) == 0 );
      CHECK( ( signed_zero_min_max_wrong<fp64, quat, 4>() ) == 0 );
      CHECK( ( signed_zero_min_max_wrong<fp32, vec2f, 2>() ) == 0 );
      CHECK( ( signed_zero_min_max_wrong<fp32, vec3f, 3>() ) == 0 );
      CHECK( ( signed_zero_min_max_wrong<fp32, vec4f, 4>() ) == 0 );
      CHECK( ( signed_zero_min_max_wrong<fp32, quatf, 4>() ) == 0 );
    }
  } // namespace vec_reference_test
} // namespace styx
