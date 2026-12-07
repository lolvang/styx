#pragma once
// Unary minus and quaternion conj flip the sign bit, as the scalar version's -x does, so
// -( +0 ) = -0 and -( -0 ) = +0 on every level. Lanes past a type's elements (the z and w of a
// vec2, the w of a vec3 and of each mat3 row, and so on) stay +0.
#include <cmath>
#include <cstddef>
#include <cstring>

namespace styx {
  namespace negation_test {

    // Whether every element of v has the sign s (true: -0) and every unused lane is +0. The first
    // bytes of v are read as rows of equal width (all of v, or mat3f's rows without its padding);
    // the first cols lanes of each row are elements.
    template <typename F, typename T>
    bool zeros( const T &v, int rows, int cols, bool s, std::size_t bytes ) {
      const std::size_t lanes = bytes / sizeof( F );
      const std::size_t width = lanes / std::size_t( rows );
      F                 x[64];
      std::memcpy( x, &v, bytes );
      for( std::size_t i = 0; i < lanes; ++i ) {
        const bool used = i % width < std::size_t( cols );
        if( x[i] != F( 0 ) || std::signbit( x[i] ) != ( used && s ) ) {
          return false;
        }
      }
      return true;
    }

    template <typename F, typename T>
    bool flips( const T &zero, int rows, int cols, std::size_t bytes = sizeof( T ) ) {
      T neg  = -zero;
      T back = -neg;
      return zeros<F>( zero, rows, cols, false, bytes ) &&
             zeros<F>( neg, rows, cols, true, bytes ) && zeros<F>( back, rows, cols, false, bytes );
    }

    TEST_CASE( "negation gives -0 for +0, as the scalar version" ) {
      CHECK( flips<fp32>( vec2f( 0, 0 ), 1, 2 ) );
      CHECK( flips<fp32>( vec3f( 0, 0, 0 ), 1, 3 ) );
      CHECK( flips<fp32>( vec4f( 0, 0, 0, 0 ), 1, 4 ) );
      CHECK( flips<fp32>( quatf( 0, 0, 0, 0 ), 1, 4 ) );
      CHECK( flips<fp64>( vec2( 0, 0 ), 1, 2 ) );
      CHECK( flips<fp64>( vec3( 0, 0, 0 ), 1, 3 ) );
      CHECK( flips<fp64>( vec4( 0, 0, 0, 0 ), 1, 4 ) );
      CHECK( flips<fp64>( quat( 0, 0, 0, 0 ), 1, 4 ) );

      vec3f z3f( 0, 0, 0 );
      vec4f z4f( 0, 0, 0, 0 );
      vec3  z3( 0, 0, 0 );
      vec4  z4( 0, 0, 0, 0 );
      CHECK( flips<fp32>( mat2f( 0, 0, 0, 0 ), 2, 2 ) );
      CHECK( flips<fp32>( mat3f( z3f, z3f, z3f ), 3, 3, sizeof( mat3f::_r ) ) );
      CHECK( flips<fp32>( mat4f( z4f, z4f, z4f, z4f ), 4, 4 ) );
      CHECK( flips<fp64>( mat2( 0, 0, 0, 0 ), 2, 2 ) );
      CHECK( flips<fp64>( mat3( z3, z3, z3 ), 3, 3, sizeof( mat3::_r ) ) );
      CHECK( flips<fp64>( mat4( z4, z4, z4, z4 ), 4, 4 ) );
    }

    TEST_CASE( "conj gives -0 for a +0 vector part and keeps w" ) {
      quatf cf = conj( quatf( 0, 0, 0, 0 ) );
      quat  cd = conj( quat( 0, 0, 0, 0 ) );
      CHECK( std::signbit( cf.i ) );
      CHECK( std::signbit( cf.j ) );
      CHECK( std::signbit( cf.k ) );
      CHECK( !std::signbit( cf.r ) );
      CHECK( std::signbit( cd.i ) );
      CHECK( std::signbit( cd.j ) );
      CHECK( std::signbit( cd.k ) );
      CHECK( !std::signbit( cd.r ) );
      quatf nf = conj( quatf( -0.f, -0.f, -0.f, -0.f ) );
      CHECK( !std::signbit( nf.i ) );
      CHECK( std::signbit( nf.r ) );
    }

  } // namespace negation_test
} // namespace styx
