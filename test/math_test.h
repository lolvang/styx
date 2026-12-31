#pragma once

namespace styx {
  namespace math_test {

    // styx assumes fp32 / fp64 are IEEE 754 binary32 / binary64 (as on every mainstream compiler);
    // the SIMD code and the trig constants depend on it. The library doesn't enforce this, so this
    // test is where an unusual platform shows up.
    TEST_CASE( "fp32_fp64_are_ieee_binary32_binary64" ) {
      CHECK( sizeof( fp32 ) == 4 );
      CHECK( std::numeric_limits<fp32>::is_iec559 );
      CHECK( std::numeric_limits<fp32>::radix == 2 );
      CHECK( std::numeric_limits<fp32>::digits == 24 );
      CHECK( std::numeric_limits<fp32>::max_exponent == 128 );
      CHECK( sizeof( fp64 ) == 8 );
      CHECK( std::numeric_limits<fp64>::is_iec559 );
      CHECK( std::numeric_limits<fp64>::radix == 2 );
      CHECK( std::numeric_limits<fp64>::digits == 53 );
      CHECK( std::numeric_limits<fp64>::max_exponent == 1024 );
    }

    // int8..uint64 are exact-width unless USE_FAST_INTS picks the "fast" types, which are only
    // guaranteed to be at least that wide.
    TEST_CASE( "integer_type_sizes" ) {
#if defined( USE_FAST_INTS )
      CHECK( sizeof( int8 ) >= 1 );
      CHECK( sizeof( int16 ) >= 2 );
      CHECK( sizeof( int32 ) >= 4 );
      CHECK( sizeof( int64 ) >= 8 );
      CHECK( sizeof( uint8 ) >= 1 );
      CHECK( sizeof( uint16 ) >= 2 );
      CHECK( sizeof( uint32 ) >= 4 );
      CHECK( sizeof( uint64 ) >= 8 );
#else
      CHECK( sizeof( int8 ) == 1 );
      CHECK( sizeof( int16 ) == 2 );
      CHECK( sizeof( int32 ) == 4 );
      CHECK( sizeof( int64 ) == 8 );
      CHECK( sizeof( uint8 ) == 1 );
      CHECK( sizeof( uint16 ) == 2 );
      CHECK( sizeof( uint32 ) == 4 );
      CHECK( sizeof( uint64 ) == 8 );
#endif
    }

    TEST_CASE( "fp_exponent and error" ) {
      fp32 f  = 878236623.0923827f;
      fp64 d  = 878236623.0923827;
      fp32 f2 = 878236623.0923827e-43f;
      fp64 d2 = 878236623.0923827e-43;
      // printf("reps=%e in the visinity of fp32(%e)\n", reps(f), f);
      // printf("reps=%e in the visinity of fp64(%e)\n", reps(d), d);
      // printf("reps=%e in the visinity of fp32(%e)\n", reps(f2), f2);
      // printf("reps=%e in the visinity of fp64(%e)\n", reps(d2), d2);
      CHECK( reps( f ) > reps( d ) );
      CHECK( reps( f2 ) > reps( d2 ) );
      CHECK( reps( d2 ) < reps( d ) );
      CHECK( reps( f2 ) < reps( f ) );
    }

    TEST_CASE( "fp_bit_manipulation_sign" ) {
      using xor_shift::Rng32;
      Rng32  rng = Rng32( (unsigned long)time( NULL ) );
      uint64 o   = 0x3ff0000000000000;
      uint32 of  = 0x3f800000;
      uint64 a   = 0xa000000000000000;
      uint32 af  = 0xa0000000;

      double d1   = rng.drand( -82667819282892.0, 82667819282892.0 );
      double d2   = -d1;
      float  f1   = float( d1 );
      float  f2   = float( d2 );
      uint64 uid1 = *(uint64*)&d1, uid2 = *(uint64*)&d2;
      uint32 uif1 = *(uint32*)&f1, uif2 = *(uint32*)&f2;
      uid1       = ( uid1 & a ) | o;
      uid2       = ( uid2 & a ) | o;
      uif1       = ( uif1 & af ) | of;
      uif2       = ( uif2 & af ) | of;
      double ds1 = *(double*)&uid1;
      double ds2 = *(double*)&uid2;
      float  fs1 = *(float*)&uif1;
      float  fs2 = *(float*)&uif2;
      CHECK( sgn( d1 ) == ds1 );
      CHECK( sgn( d2 ) == ds2 );
      CHECK( sgn( f1 ) == fs1 );
      CHECK( sgn( f2 ) == fs2 );
    }

    // Uses SSE intrinsics directly, so only built from v1 up.
#if defined( VECMATH_HAS_SSE2 )
    TEST_CASE( "sse_bit_mask_sign" ) {
      using xor_shift::Rng32;
      Rng32  rng = Rng32( (uint32)time( NULL ) );
      __m128 a =
        { rng.frand( -82667819.0f, 8266781.0f ), rng.frand( -82667819.0f, 8266781.0f ),
          rng.frand( -82667819.0f, 8266781.0f ), rng.frand( -82667819.0f, 8266781.0f ) };
      __m128 s = _mm_setr_ps( -0.f, -0.f, -0.f, -0.f );
      __m128 o = _mm_setr_ps( 1.f, 1.f, 1.f, 1.f );
      __m128 b = _mm_and_ps( a, s );
      __m128 c = _mm_or_ps( b, o );
      CHECK( sgn( lane( a, 0 ) ) == lane( c, 0 ) );
      CHECK( sgn( lane( a, 1 ) ) == lane( c, 1 ) );
      CHECK( sgn( lane( a, 2 ) ) == lane( c, 2 ) );
      CHECK( sgn( lane( a, 3 ) ) == lane( c, 3 ) );
    }
#endif

    // Uses AVX intrinsics directly, so only built from the AVX level up (clang needs AVX enabled).
#if defined( VECMATH_HAS_AVX )
    TEST_CASE( "avx_bit_mask_sign" ) {
      using xor_shift::Rng32;
      Rng32   rng = Rng32( (unsigned long)time( NULL ) );
      __m256d a   = {
        rng.drand( -82667819282892.0, 82667819282892.0 ),
        rng.drand( -82667819282892.0, 82667819282892.0 ),
        rng.drand( -82667819282892.0, 82667819282892.0 ),
        rng.drand( -82667819282892.0, 82667819282892.0 ),
      };
      __m256d s = _mm256_setr_pd( -0.0, -0.0, -0.0, -0.0 );
      __m256d o = _mm256_setr_pd( 1.0, 1.0, 1.0, 1.0 );
      __m256d b = _mm256_and_pd( a, s );
      __m256d c = _mm256_or_pd( b, o );
      CHECK( sgn( lane( a, 0 ) ) == lane( c, 0 ) );
      CHECK( sgn( lane( a, 1 ) ) == lane( c, 1 ) );
      CHECK( sgn( lane( a, 2 ) ) == lane( c, 2 ) );
      CHECK( sgn( lane( a, 3 ) ) == lane( c, 3 ) );
    }
#endif

    // A number is close to itself, and to its nearest neighbour, however large it is: the
    // tolerance goes by the exponent, also where 2 to that power is more than an integer holds.
    TEST_CASE( "close_holds_for_large_values" ) {
      for( int e : { 29, 30, 31, 32, 40, 62, 63, 64, 100, 127 } ) {
        const fp32 x    = std::ldexp( 1.0f, e );
        const fp32 next = std::nextafter( x, std::numeric_limits<fp32>::infinity() );
        INFO( "fp32, 2^" << e );
        CHECK( close( x, x ) );
        CHECK( close( -x, -x ) );
        CHECK( close( x, next ) );
        CHECK( reps( x ) > 0 );
      }
      for( int e : { 30, 31, 32, 62, 63, 64, 65, 100, 500, 1023 } ) {
        const fp64 x    = std::ldexp( 1.0, e );
        const fp64 next = std::nextafter( x, std::numeric_limits<fp64>::infinity() );
        INFO( "fp64, 2^" << e );
        CHECK( close( x, x ) );
        CHECK( close( -x, -x ) );
        CHECK( close( x, next ) );
        CHECK( reps( x ) >= next - x );
      }
    }

    // Whether two numbers are close does not depend on which is given first, also for a pair on
    // either side of a power of two.
    TEST_CASE( "close_is_symmetric" ) {
      {
        const fp64 a = 1, b = 1 - 1.5 * DEPS;
        CHECK( close( a, b ) == close( b, a ) );
      }
      {
        const fp32 a = 1, b = 1 - 1.5f * FEPS;
        CHECK( close( a, b ) == close( b, a ) );
      }
      {
        const fp64 a = 1024, b = 1024 - 1024 * 1.5 * DEPS;
        CHECK( close( a, b ) == close( b, a ) );
      }
    }

    // abs_def of an expression is its absolute value.
    TEST_CASE( "abs_def_of_an_expression" ) {
      const fp64 x = 1, y = 3;
      CHECK( abs_def( x - y ) == 2 );
      CHECK( abs_def( y - x ) == 2 );
    }
  } // namespace math_test
} // namespace styx
