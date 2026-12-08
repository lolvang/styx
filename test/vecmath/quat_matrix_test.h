#pragma once
// The rotation matrices from quaternions: mat3( q ), mat4( q ) and mat4( q, t ), against rotate and
// known rotations, in both precisions.
#include <cmath>
#include <limits>
#include <random>

namespace styx {
  namespace quat_matrix_test {
    template <class V> bool within( const V &a, const V &b, double tol ) {
      return len( a - b ) <= tol;
    }

    template <class S, class Q> Q random_unit( std::mt19937_64 &rng ) {
      std::uniform_real_distribution<double> u( -1.0, 1.0 );
      double                                 e[4], l = 0;
      for( int k = 0; k < 4; ++k ) {
        e[k] = u( rng );
        l += e[k] * e[k];
      }
      l = std::sqrt( l );
      return Q( S( e[0] / l ), S( e[1] / l ), S( e[2] / l ), S( e[3] / l ) );
    }

    template <class S, class V3, class V4, class Q, class M3, class M4> void check() {
      const double eps = std::numeric_limits<S>::epsilon();

      // a quarter turn about x takes y to z and z to -y
      Q  qx = Q::rotation_x( S( M_PI * 0.5 ) );
      M3 mx = M3( qx );
      CHECK( within( mx * V3( 0, 1, 0 ), V3( 0, 0, 1 ), 4 * eps ) );
      CHECK( within( mx * V3( 0, 0, 1 ), V3( 0, -1, 0 ), 4 * eps ) );
      CHECK( within( mx * V3( 1, 0, 0 ), V3( 1, 0, 0 ), 4 * eps ) );
      CHECK( M3( Q( 0, 0, 0, 1 ) ) == M3::identity() );
      CHECK( M4( Q( 0, 0, 0, 1 ) ) == M4::identity() );

      std::mt19937_64                        rng( 0x51 );
      std::uniform_real_distribution<double> u( -1.0, 1.0 );
      int bad_m3 = 0, bad_m4 = 0, bad_tr = 0, bad_orth = 0, bad_scaled = 0, bad_w = 0;
      for( int n = 0; n < 2000; ++n ) {
        Q  q = random_unit<S, Q>( rng );
        V3 v( S( u( rng ) ), S( u( rng ) ), S( u( rng ) ) );
        V3 t( S( u( rng ) ), S( u( rng ) ), S( u( rng ) ) );
        V3 r = rotate( v, q );
        // m * v against the sandwich product: both a few roundings from the exact rotation
        if( !within( M3( q ) * v, r, 16 * eps ) ) {
          ++bad_m3;
        }
        V4 p4 = M4( q ) * V4( v, 0 );
        if( !within( V3( p4 ), r, 16 * eps ) || p4.w != 0 ) {
          ++bad_m4;
        }
        V4 w4 = M4( q, t ) * V4( v, 1 );
        if( !within( V3( w4 ), r + t, 32 * eps ) ) {
          ++bad_tr;
        }
        if( w4.w != 1 ) {
          ++bad_w;
        }
        // orthonormal: m m^T = I
        M3 m = M3( q );
        M3 i = m * transpose( m );
        for( int row = 0; row < 3; ++row ) {
          for( int col = 0; col < 3; ++col ) {
            if( std::fabs( double( i( row, col ) ) - ( row == col ? 1.0 : 0.0 ) ) > 16 * eps ) {
              ++bad_orth;
            }
          }
        }
        // a quaternion of length 2 gives the rotation scaled by 4, as rotate does
        Q q2 = q * S( 2 );
        if( !within( M3( q2 ) * v, rotate( v, q2 ), 64 * eps ) ) {
          ++bad_scaled;
        }
      }
      CHECK( bad_m3 == 0 );
      CHECK( bad_m4 == 0 );
      CHECK( bad_tr == 0 );
      CHECK( bad_w == 0 );
      CHECK( bad_orth == 0 );
      CHECK( bad_scaled == 0 );
    }

    TEST_CASE( "quat to rotation matrix, double" ) { check<fp64, vec3, vec4, quat, mat3, mat4>(); }
    TEST_CASE( "quat to rotation matrix, float" ) {
      check<fp32, vec3f, vec4f, quatf, mat3f, mat4f>();
    }
  } // namespace quat_matrix_test
} // namespace styx
