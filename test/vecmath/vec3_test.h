#pragma once
#include <type_traits>

namespace styx {
  namespace vec3_test {
    TEST_CASE( "vec3_to_from_128_256" ) {
      fp64 sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
           sd = fp32( 4.8893727 );
      vec3 a( sa, sb, sc );
      CHECK( vec3( a.to256d() ) == a );
      CHECK( vec3( a.to256d() ).x == sa );
      CHECK( vec3( a.to256d() ).y == sb );
      CHECK( vec3( a.to256d() ).z == sc );
      CHECK( vec3( a.to128() ) == a );
      CHECK( vec3( a.to128() ).x == sa );
      CHECK( vec3( a.to128() ).y == sb );
      CHECK( vec3( a.to128() ).z == sc );
    }

    // Conversions between all vector/quat types (any length, either precision) are explicit
    // only: T( u ) works, but no implicit conversion and no cross-type assignment (t = u).
    template <class T, class U> constexpr bool conversion_rules() {
      return std::is_constructible<T, const U &>::value &&
             ( std::is_same<T, U>::value || ( !std::is_convertible<const U &, T>::value &&
                                              !std::is_assignable<T &, const U &>::value ) );
    }
    template <class T, class... Us> constexpr bool conversion_row() { // C++14: no fold expressions
      const bool ok[] = { conversion_rules<T, Us>()... };
      for( bool b : ok ) {
        if( !b ) {
          return false;
        }
      }
      return true;
    }
    static_assert(
      conversion_row<vec2, vec2, vec3, vec4, quat, vec2f, vec3f, vec4f, quatf>(),
      "conversions to vec2 must be explicit-only"
    );
    static_assert(
      conversion_row<vec3, vec2, vec3, vec4, quat, vec2f, vec3f, vec4f, quatf>(),
      "conversions to vec3 must be explicit-only"
    );
    static_assert(
      conversion_row<vec4, vec2, vec3, vec4, quat, vec2f, vec3f, vec4f, quatf>(),
      "conversions to vec4 must be explicit-only"
    );
    static_assert(
      conversion_row<quat, vec2, vec3, vec4, quat, vec2f, vec3f, vec4f, quatf>(),
      "conversions to quat must be explicit-only"
    );
    static_assert(
      conversion_row<vec2f, vec2, vec3, vec4, quat, vec2f, vec3f, vec4f, quatf>(),
      "conversions to vec2f must be explicit-only"
    );
    static_assert(
      conversion_row<vec3f, vec2, vec3, vec4, quat, vec2f, vec3f, vec4f, quatf>(),
      "conversions to vec3f must be explicit-only"
    );
    static_assert(
      conversion_row<vec4f, vec2, vec3, vec4, quat, vec2f, vec3f, vec4f, quatf>(),
      "conversions to vec4f must be explicit-only"
    );
    static_assert(
      conversion_row<quatf, vec2, vec3, vec4, quat, vec2f, vec3f, vec4f, quatf>(),
      "conversions to quatf must be explicit-only"
    );

    // x, y, z, w of any vector type, as doubles
    template <class V> void lanes( const V &v, fp64 out[4] ) {
      out[0] = v.x;
      out[1] = v.y;
      out[2] = v.z;
      out[3] = v.w;
    }
    // Converting src (4 lanes a, b, c, d; lanes beyond its length are 0) to T must keep the first
    // n lanes and zero the rest.
    template <class T, class S> void check_conversion( const S &src, int n ) {
      fp64 in[4], out[4];
      lanes( src, in );
      lanes( T( src ), out );
      for( int k = 0; k < 4; ++k ) {
        CHECK( out[k] == ( k < n ? in[k] : 0.0 ) );
      }
    }

    TEST_CASE( "vector_length_and_precision_conversion" ) {
      // values exact in float, so float <-> double round trips compare exactly
      vec2  d2( 1.5, -2.25 );
      vec3  d3( 1.5, -2.25, 3.125 );
      vec4  d4( 1.5, -2.25, 3.125, -4.75 );
      vec2f f2( 1.5f, -2.25f );
      vec3f f3( 1.5f, -2.25f, 3.125f );
      vec4f f4( 1.5f, -2.25f, 3.125f, -4.75f );
      // clang-format off
      // to vec2 / vec2f: keep x, y
      check_conversion<vec2>( d3, 2 ); check_conversion<vec2>( d4, 2 ); check_conversion<vec2>( f4, 2 );
      check_conversion<vec2f>( f3, 2 ); check_conversion<vec2f>( f4, 2 ); check_conversion<vec2f>( d4, 2 );
      // to vec3 / vec3f: keep x, y, z (from vec2 z is already 0)
      check_conversion<vec3>( d2, 2 ); check_conversion<vec3>( d4, 3 ); check_conversion<vec3>( f4, 3 );
      check_conversion<vec3f>( f2, 2 ); check_conversion<vec3f>( f4, 3 ); check_conversion<vec3f>( d4, 3 );
      // to vec4 / vec4f: keep everything (lanes beyond the source's length are already 0)
      check_conversion<vec4>( d2, 2 ); check_conversion<vec4>( d3, 3 ); check_conversion<vec4>( f3, 3 );
      check_conversion<vec4f>( f2, 2 ); check_conversion<vec4f>( f3, 3 ); check_conversion<vec4f>( d3, 3 );
      // same length, other precision
      check_conversion<vec4>( f4, 4 ); check_conversion<vec4f>( d4, 4 );
      check_conversion<vec3>( f3, 3 ); check_conversion<vec3f>( d3, 3 );
      check_conversion<vec2>( f2, 2 ); check_conversion<vec2f>( d2, 2 );
      // clang-format on

      // assigning across types needs the explicit conversion
      vec3 e( 9, 9, 9 );
      e = vec3( d4 );
      CHECK( e == vec3( 1.5, -2.25, 3.125 ) );
      CHECK( e.w == 0 );
    }

    // Matrices change precision only explicitly too; there are no mixed-precision operators.
    static_assert(
      conversion_rules<mat2, mat2f>() && conversion_rules<mat2f, mat2>(),
      "mat2 <-> mat2f must be explicit-only"
    );
    static_assert(
      conversion_rules<mat3, mat3f>() && conversion_rules<mat3f, mat3>(),
      "mat3 <-> mat3f must be explicit-only"
    );
    static_assert(
      conversion_rules<mat4, mat4f>() && conversion_rules<mat4f, mat4>(),
      "mat4 <-> mat4f must be explicit-only"
    );

    // The generators take their seed only explicitly.
    static_assert(
      !std::is_convertible<uint32, xor_shift::Rng32>::value &&
        !std::is_convertible<uint64, xor_shift::Rng64>::value &&
        !std::is_convertible<uint32, split_mix::Rng32>::value &&
        !std::is_convertible<uint64, split_mix::Rng64>::value,
      "Rng32 and Rng64 from a seed must be explicit"
    );

#if defined( __x86_64__ ) || defined( _M_X64 ) || defined( __i386__ ) || defined( _M_IX86 )
    // Every type is built from a register only explicitly, so a register can't reach another
    // type's explicit constructors through one (mat3( q ) through a quat, vec4( v3, w ) through a
    // vec3). gcc warns that a register type as a template argument drops its attributes
    // (-Wignored-attributes), which doesn't matter to these checks.
#if defined( __GNUC__ ) && !defined( __clang__ )
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wignored-attributes"
#endif
    static_assert(
      !std::is_convertible<const __m128 &, quatf>::value &&
        !std::is_convertible<const __m128 &, quat>::value &&
        !std::is_convertible<const __m128 &, vec2f>::value &&
        !std::is_convertible<const __m128 &, vec3f>::value &&
        !std::is_convertible<const __m128 &, vec4f>::value &&
        !std::is_convertible<const __m128 &, vec2>::value &&
        !std::is_convertible<const __m128 &, vec3>::value &&
        !std::is_convertible<const __m128 &, vec4>::value,
      "the vectors and quaternions from __m128 must be explicit"
    );
    static_assert(
      !std::is_constructible<mat3f, const __m128 &>::value &&
        !std::is_constructible<mat4f, const __m128 &>::value &&
        !std::is_constructible<mat3, const __m128 &>::value &&
        !std::is_constructible<mat4, const __m128 &>::value,
      "no matrix from one register"
    );
#if defined( VECMATH_HAS_AVX )
    static_assert(
      !std::is_convertible<const __m256d &, quat>::value &&
        !std::is_convertible<const __m256d &, vec2>::value &&
        !std::is_convertible<const __m256d &, vec3>::value &&
        !std::is_convertible<const __m256d &, vec4>::value &&
        !std::is_constructible<mat3, const __m256d &>::value &&
        !std::is_constructible<mat4, const __m256d &>::value,
      "the double types from __m256d must be explicit"
    );
#endif
    // The storage holds only the registers of the level, and hands them out only explicitly:
    // __m128 from v1 up, __m256d from avx up.
#if defined( VECMATH_HAS_SSE2 )
    static_assert(
      std::is_constructible<__m128, const vec3f &>::value &&
        std::is_constructible<__m128, const vec_union_f &>::value &&
        !std::is_convertible<const vec3f &, __m128>::value &&
        !std::is_convertible<const vec_union_f &, __m128>::value,
      "vec_union_f to __m128 must be explicit"
    );
#else
    static_assert(
      !std::is_constructible<__m128, const vec_union_f &>::value,
      "no __m128 from the storage below v1"
    );
#endif
#if defined( VECMATH_HAS_AVX )
    static_assert(
      std::is_constructible<__m256d, const vec_union &>::value &&
        !std::is_convertible<const vec_union &, __m256d>::value,
      "vec_union to __m256d must be explicit"
    );
#else
    static_assert(
      !std::is_constructible<__m256d, const vec_union &>::value,
      "no __m256d from the storage below avx"
    );
#endif
#if defined( __GNUC__ ) && !defined( __clang__ )
#pragma GCC diagnostic pop
#endif
#elif defined( __aarch64__ ) || defined( _M_ARM64 )
    static_assert(
      !std::is_convertible<const float32x4_t &, quatf>::value &&
        !std::is_convertible<const float32x4_t &, quat>::value &&
        !std::is_convertible<const float32x4_t &, vec2f>::value &&
        !std::is_convertible<const float32x4_t &, vec3f>::value &&
        !std::is_convertible<const float32x4_t &, vec4f>::value &&
        !std::is_convertible<const float32x4_t &, vec2>::value &&
        !std::is_convertible<const float32x4_t &, vec3>::value &&
        !std::is_convertible<const float32x4_t &, vec4>::value,
      "the vectors and quaternions from float32x4_t must be explicit"
    );
    static_assert(
      !std::is_constructible<mat3f, const float32x4_t &>::value &&
        !std::is_constructible<mat4f, const float32x4_t &>::value &&
        !std::is_constructible<mat3, const float32x4_t &>::value &&
        !std::is_constructible<mat4, const float32x4_t &>::value,
      "no matrix from one register"
    );
#if defined( VECMATH_HAS_NEON )
    static_assert(
      std::is_constructible<float32x4_t, const vec3f &>::value &&
        std::is_constructible<float32x4_t, const vec_union_f &>::value &&
        !std::is_convertible<const vec3f &, float32x4_t>::value &&
        !std::is_convertible<const vec_union_f &, float32x4_t>::value,
      "vec_union_f to float32x4_t must be explicit"
    );
#else
    static_assert(
      !std::is_constructible<float32x4_t, const vec_union_f &>::value,
      "no float32x4_t from the storage in scalar build"
    );
#endif
#endif

    TEST_CASE( "matrix_precision_conversion" ) {
      // values exact in float, so both directions compare exactly
      // clang-format off
      mat2f a2( 1.5f,  -2.25f,
                3.125f, -4.75f );
      mat2  e2( 1.5,   -2.25,
                3.125, -4.75 );
      mat3  a3( 1.5,   -2.25, 3.125,
               -4.75,   5.5, -6.25,
                7.125, -8.5,  9.75 );
      mat3f e3( 1.5f,   -2.25f, 3.125f,
               -4.75f,   5.5f, -6.25f,
                7.125f, -8.5f,  9.75f );
      mat4  a4( 1.5,   -2.25,   3.125, -4.75,
                5.5,   -6.25,   7.125, -8.5,
                9.75,  -10.5,  11.25, -12.125,
               13.5,   -14.25, 15.75, -16.5 );
      mat2f m2f( 1, 2,
                 3, 4 );
      // clang-format on
      CHECK( mat2f( mat2( a2 ) ) == a2 );
      CHECK( mat2( a2 ) == e2 );
      CHECK( mat3( mat3f( a3 ) ) == a3 );
      CHECK( mat3f( a3 ) == e3 );
      CHECK( mat4( mat4f( a4 ) ) == a4 );

      // convert, then use the same-precision operators
      vec2f v( 2, 1 );
      CHECK( vec2( m2f * v ) == mat2( m2f ) * vec2( v ) );

      // close() for vec4 / vec4f (their declarations used to name vec3f)
      CHECK( close( vec4( 1, 2, 3, 4 ), vec4( 1, 2, 3, 4 ) ) );
      CHECK( close( vec4f( 1, 2, 3, 4 ), vec4f( 1, 2, 3, 4 ) ) );
    }

    TEST_CASE( "vec3_get_set" ) {
      fp64 sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
           sd = fp32( 4.8893727 );
      vec3 a( sa, sb, sc );
      CHECK( a.x == sa );
      CHECK( a.y == sb );
      CHECK( a.z == sc );
      CHECK( a.x == a( 0 ) );
      CHECK( a.y == a( 1 ) );
      CHECK( a.z == a( 2 ) );
      a.x = sd;
      a.y = sc;
      a.z = sb;
      CHECK( a.x == sd );
      CHECK( a.y == sc );
      CHECK( a.z == sb );
      CHECK( a.x == a( 0 ) );
      CHECK( a.y == a( 1 ) );
      CHECK( a.z == a( 2 ) );
    }

    TEST_CASE( "vec3_function_test" ) {
      using xor_shift::Rng32;
      Rng32 rng = Rng32( (unsigned long)time( NULL ) );
      fp64  EPS = fp64( 5e-8 );
      fp64  s1 = fp64( 1 ), s2 = fp64( 2 ), s3 = fp64( 3 ), s4 = fp64( 4 ), s5 = fp64( 5 );
      fp64  s05 = fp64( 0.5 );
      vec3  a( s1, s2, s3 );
      vec3  b( s4, s3, s2 );
      vec3  d( s1 );
      CHECK( len_sqr( d ) == s3 );
      /* need eps as sqrt is an aproximation */
      CHECK( len( d ) * len( d ) <= s3 + EPS );
      CHECK( len( d ) * len( d ) >= s3 - EPS );
      CHECK( len( norm( a ) ) <= s1 + EPS );
      CHECK( len( norm( a ) ) >= s1 - EPS );
      vec3 e = d;
      e /= s2;
      CHECK( len_sqr( e ) == s05 * s05 * s3 );
      CHECK( len_sqr( d / e ) == s2 * s2 * s3 );
      CHECK( clamp( a - b, emin( a, b ), emax( a, b ) ) == vec3( a.x, a.y, b.z ) );
      CHECK( dot( a, b ) == s1 * s4 + s2 * s3 + s3 * s2 );

      CHECK( cross( vec3( 1, 0, 0 ), vec3( 0, 1, 0 ) ) == vec3( 0, 0, 1 ) );
      vec3 x = norm( cross( a, b ) );
      vec3 y = norm( cross( x, a ) );
      vec3 z = norm( cross( x, y ) );
      CHECK( abs( dot( x, y ) ) <= EPS );
      CHECK( abs( dot( x, z ) ) <= EPS );
      CHECK( abs( dot( y, z ) ) <= EPS );

      CHECK( sgn( vec3( 0.0 ) ) == vec3( 1.0 ) );
      CHECK( sgn( vec3( -0.0 ) ) == vec3( -1.0 ) );
      vec3 r(
        fp64( rng.frand( -8.0e10, 8.0e10 ) ), fp64( rng.frand( -8.0e10, 8.0e10 ) ),
        fp64( rng.frand( -8.0e10, 8.0e10 ) )
      );
      vec3 sr = sgn( r );
      CHECK( sgn( r( 0 ) ) == sr( 0 ) );
      CHECK( sgn( r( 1 ) ) == sr( 1 ) );
      CHECK( sgn( r( 2 ) ) == sr( 2 ) );
    }

    TEST_CASE( "vec3_operator_test" ) {
      fp64 s1 = fp64( 1 ), s2 = fp64( 2 ), s3 = fp64( 3 ), s4 = fp64( 4 ), s5 = fp64( 5 ),
           s6 = fp64( 6 );

      vec3 a( s1, s2, s3 );
      vec3 b( s3, s4, s5 );

      CHECK( a / b == vec3( a.x / b.x, a.y / b.y, a.z / b.z ) );
      CHECK( b / a == vec3( b.x / a.x, b.y / a.y, b.z / a.z ) );
      CHECK( s5 / a == vec3( s5 / s1, s5 / s2, s5 / s3 ) );
      CHECK( a / s5 == vec3( s1 / s5, s2 / s5, s3 / s5 ) );

      CHECK( a * b == vec3( a.x * b.x, a.y * b.y, a.z * b.z ) );
      CHECK( b * a == vec3( b.x * a.x, b.y * a.y, b.z * a.z ) );
      CHECK( s5 * a == vec3( s5 * s1, s5 * s2, s5 * s3 ) );
      CHECK( a * s5 == vec3( s1 * s5, s2 * s5, s3 * s5 ) );

      CHECK( a + b == vec3( a.x + b.x, a.y + b.y, a.z + b.z ) );
      CHECK( b + a == vec3( b.x + a.x, b.y + a.y, b.z + a.z ) );
      CHECK( s5 + a == vec3( s5 + a.x, s5 + a.y, s5 + a.z ) );
      CHECK( a + s5 == vec3( s1 + s5, s2 + s5, s3 + s5 ) );

      CHECK( a - b == vec3( a.x - b.x, a.y - b.y, a.z - b.z ) );
      CHECK( b - a == vec3( b.x - a.x, b.y - a.y, b.z - a.z ) );
      CHECK( s5 - a == vec3( s5 - s1, s5 - s2, s5 - s3 ) );
      CHECK( a - s5 == vec3( s1 - s5, s2 - s5, s3 - s5 ) );
    }

    TEST_CASE( "vec3_asignment_test" ) {
      fp64 s1 = fp64( 1 ), s2 = fp64( 2 ), s3 = fp64( 3 ), s4 = fp64( 4 ), s5 = fp64( 5 ),
           s6 = fp64( 6 );
      vec3 a( s1, s2, s3 );
      vec3 b( s4, s3, s2 );
      vec3 c = a;
      CHECK( a == c );
      c = a;
      c *= s2;
      CHECK( a * s2 == c );
      CHECK( s2 * a == c );
      c = a;
      c += s3 / s2;
      CHECK( s3 / s2 + a == c );
      CHECK( a + s3 / s2 == c );
      c = a;
      c -= s5 / s2;
      CHECK( a - s5 / s2 == c );
      c = a;
      c /= s2;
      CHECK( a / s2 == c );

      c = a;
      c += b;
      CHECK( a + b == c );
      c = a;
      c -= b;
      CHECK( a - b == c );
      c = a;
      c *= b;
      CHECK( a * b == c );
      c = a;
      c /= b;
      CHECK( a / b == c );
    }

    // vec3 doesn't use w, but it must stay +0 (explicit conversions to vec4 keep it). A
    // negative or infinite scalar times w (0) is -0 or NaN, so it must be cleared.
    TEST_CASE( "vec3_unused_lane_stays_zero" ) {
      vec3 a( 1, -2, 3 );
      fp64 inf = std::numeric_limits<fp64>::infinity();
      for( fp64 t : { fp64( 5 ), fp64( -5 ), fp64( -0.0 ), inf, -inf } ) {
        vec3 c = a;
        c *= t;
        CHECK( ( c.w == 0 && !std::signbit( c.w ) ) );
        c = a;
        c /= t;
        CHECK( ( c.w == 0 && !std::signbit( c.w ) ) );
        vec3 p = a * t, q = t * a, r = a / t;
        CHECK( ( p.w == 0 && !std::signbit( p.w ) ) );
        CHECK( ( q.w == 0 && !std::signbit( q.w ) ) );
        CHECK( ( r.w == 0 && !std::signbit( r.w ) ) );
      }
    }

    // A NaN element makes == false and != true on every CPU level, as in the scalar code.
    TEST_CASE( "vec3_compare_nan" ) {
      fp64 n = std::nan( "" );
      {
        vec3 a( n, 2, 3 );
        CHECK_FALSE( a == a );
        CHECK( a != a );
      }
      {
        vec3 a( 1, n, 3 );
        CHECK_FALSE( a == a );
        CHECK( a != a );
      }
      {
        vec3 a( 1, 2, n );
        CHECK_FALSE( a == a );
        CHECK( a != a );
      }
    }

    TEST_CASE( "vec3_all_at_most" ) {
      const vec3 a( 1, 2, 3 );
      CHECK( all_at_most( a, a ) );
      CHECK( all_at_most( a, vec3( 1, 2, 4 ) ) );
      const fp64 nan = std::numeric_limits<fp64>::quiet_NaN();
      for( uint32 k = 0; k < 3; ++k ) {
        vec3 b = a, c = a;
        b.a[k] -= 1;
        c.a[k] = nan;
        CHECK( !all_at_most( a, b ) );
        CHECK( all_at_most( b, a ) );
        CHECK( !all_at_most( a, c ) );
        CHECK( !all_at_most( c, a ) );
      }
    }

    TEST_CASE( "vec3_float_below" ) {
      xor_shift::Rng32 rng( 3 );
      uint32           wrong = 0;
      for( uint32 i = 0; i < 10000; ++i ) {
        const fp64  size = std::exp2( rng.drand( -60, 100 ) );
        const vec3  v( rng.drand( -size, size ), rng.drand( -size, size ), rng.drand( -1, 1 ) );
        const vec3f f = float_below( v );
        for( uint32 k = 0; k < 3; ++k ) {
          const fp32 closest = fp32( v.a[k] );
          fp32       lowest  = closest;
          for( uint32 s = 0; s < 2; ++s ) {
            lowest = std::nextafter( lowest, -std::numeric_limits<fp32>::infinity() );
          }
          const bool fine =
            fp64( closest ) <= v.a[k] ? f.a[k] == closest : f.a[k] < closest && f.a[k] >= lowest;
          wrong += fine && fp64( f.a[k] ) <= v.a[k] ? 0 : 1;
        }
        wrong += f.w != 0 ? 1 : 0;
      }
      CHECK( wrong == 0 );
      CHECK( float_below( vec3( 0, 1, -2 ) ) == vec3f( 0, 1, -2 ) );
    }

    TEST_CASE( "vec3_is_finite_clamp_len" ) {
      CHECK( is_finite( vec3( 1, -2, 1e300 ) ) );
      for( uint32 k = 0; k < 3; ++k ) {
        vec3 a( 1, 2, 3 ), b = a;
        a.a[k] = std::numeric_limits<fp64>::quiet_NaN();
        b.a[k] = -std::numeric_limits<fp64>::infinity();
        CHECK( !is_finite( a ) );
        CHECK( !is_finite( b ) );
      }
      CHECK( clamp_len( vec3( 3, 0, 4 ), 5 ) == vec3( 3, 0, 4 ) );
      CHECK( len( clamp_len( vec3( 3, 0, 4 ), 2.5 ) - vec3( 1.5, 0, 2 ) ) < 1e-15 );
      CHECK( clamp_len( vec3( 0, 0, 0 ), 0 ) == vec3( 0, 0, 0 ) );
    }

    // The compares look at x, y and z alone, whatever w holds.
    TEST_CASE( "vec3_compares_ignore_the_unused_lane" ) {
      const fp64 lanes[4] = { -0.0, -1, 1, std::numeric_limits<fp64>::quiet_NaN() };
      for( fp64 w : lanes ) {
        CAPTURE( w );
        const vec3 a( 1, -2, 3 );
        vec3       b = a, more( 1, -2, 4 );
        b.w = more.w = w;
        CHECK( ( a == b && b == a && b == b ) );
        CHECK_FALSE( ( a != b || b != a || b != b ) );
        CHECK( ( all_at_most( a, b ) && all_at_most( b, a ) && all_at_most( b, more ) ) );
        CHECK( ( b != more && more != b && !all_at_most( more, b ) ) );
      }
    }

    // Assignment overwrites all four lanes, whatever w held before: vec3 doesn't use w, but it
    // must stay +0 (see vec2_unused_lanes_stay_zero).
    TEST_CASE( "vec3_assignment_clears_unused_lane" ) {
      const vec3 a( 1, -2, 3 );
      vec3       c( 7, 7, 7 );
      std::memset( static_cast<void *>( &c ), 0xFF, sizeof( c ) );
      c = a;
      CHECK( c == a );
      CHECK( !( c != a ) );
      CHECK( c.w == 0 );
      CHECK( !std::signbit( c.w ) );
      CHECK( std::memcmp( static_cast<const void *>( &c ), &a, sizeof( c ) ) == 0 );

      // What is built from it has a clean lane too.
      const vec_union u = c.to256d();
      CHECK( ( u.a[3] == 0 && !std::signbit( u.a[3] ) ) );
      const vec3 d = c + a;
      CHECK( ( d.w == 0 && !std::signbit( d.w ) ) );
    }
  } // namespace vec3_test
} // namespace styx
