#pragma once
#include <cmath>
#include <cstring>

namespace styx {
  namespace physics_test {
    // The same value, zeros of both signs apart; any NaN for a NaN.
    inline bool same_lane( fp64 a, fp64 b ) {
      return ( a != a && b != b ) || std::memcmp( &a, &b, sizeof( a ) ) == 0;
    }

    template <class F> struct lane_numbers {
      F    f;
      fp64 v[F::width];
    };

    // Random numbers, and now and then a zero of either sign, an infinity or a NaN.
    template <class F> inline lane_numbers<F> random_lanes( split_mix::Rng64 &rng, bool odd ) {
      const fp64      special[5] = { 0.0, -0.0, INFINITY, -INFINITY, NAN };
      lane_numbers<F> r;
      for( uint32 i = 0; i < F::width; ++i ) {
        r.v[i] = odd && rng.next() % 3 == 0 ? special[rng.next() % 5] : rng.drand( -3, 3 );
        ph::set_lane( r.f, i, r.v[i] );
      }
      return r;
    }

    // Every operation of a lane type against the same one on doubles.
    template <class F> inline uint32 wrong_lane_operations() {
      split_mix::Rng64 rng( 3 );
      uint32           wrong = 0;
      for( uint32 round = 0; round < 300; ++round ) {
        const bool            odd = round % 2 != 0;
        const lane_numbers<F> a = random_lanes<F>( rng, odd ), b = random_lanes<F>( rng, odd );
        const lane_numbers<F> c   = random_lanes<F>( rng, odd );
        const F               sum = a.f + b.f, less = a.f - b.f, times = a.f * b.f, by = a.f / b.f;
        const F               lower = ph::lower( a.f, b.f ), higher = ph::higher( a.f, b.f );
        const F               size = ph::size_of( a.f ), root = ph::root( ph::size_of( a.f ) );
        const F added = ph::mul_add( a.f, b.f, c.f ), taken = ph::mul_take( a.f, b.f, c.f );
        const typename F::mask m = ph::above( a.f, b.f ), n = ph::above( b.f, c.f );
        const F                picked = ph::pick( m, a.f, b.f ), only = ph::only( m, a.f );
        const uint32           bits = ph::bits_of( m ), both = ph::bits_of( ph::both( m, n ) );
        const uint32           either   = ph::bits_of( ph::either( m, n ) );
        const uint32           only_not = ph::bits_of( ph::only_not( m, n ) );
        const F                inverse  = ph::inverse_or_0( a.f );
        const F                all( a.v[0] );
        for( uint32 i = 0; i < F::width; ++i ) {
          const fp64 x = a.v[i], y = b.v[i], z = c.v[i];
          const bool p = x > y, q = y > z;
          const bool ok =
            same_lane( ph::lane( a.f, i ), x ) && same_lane( ph::lane( all, i ), a.v[0] ) &&
            same_lane( ph::lane( sum, i ), x + y ) && same_lane( ph::lane( less, i ), x - y ) &&
            same_lane( ph::lane( times, i ), x * y ) && same_lane( ph::lane( by, i ), x / y ) &&
            same_lane( ph::lane( lower, i ), x < y ? x : y ) &&
            same_lane( ph::lane( higher, i ), x > y ? x : y ) &&
            same_lane( ph::lane( size, i ), std::fabs( x ) ) &&
            same_lane( ph::lane( root, i ), std::sqrt( std::fabs( x ) ) ) &&
            same_lane( ph::lane( added, i ), styx::helpers::fmadd( x, y, z ) ) &&
            same_lane( ph::lane( taken, i ), styx::helpers::fnmadd( x, y, z ) ) &&
            same_lane( ph::lane( picked, i ), p ? x : y ) &&
            same_lane( ph::lane( only, i ), p ? x : 0.0 ) &&
            same_lane( ph::lane( inverse, i ), x > 0 ? 1 / x : 0.0 ) &&
            ( bits >> i & 1 ) == ( p ? 1u : 0u ) && ( both >> i & 1 ) == ( p && q ? 1u : 0u ) &&
            ( either >> i & 1 ) == ( p || q ? 1u : 0u ) &&
            ( only_not >> i & 1 ) == ( p && !q ? 1u : 0u );
          wrong += ok ? 0 : 1;
        }
        wrong += ( ( bits | either ) >> F::width ) == 0 ? 0 : 1;
      }
      return wrong;
    }

    // The vectors in lanes against vecmath's, and there and back again.
    template <class F> inline fp64 worst_lane_vectors() {
      split_mix::Rng64 rng( 4 );
      fp64             worst = 0;
      for( uint32 round = 0; round < 100; ++round ) {
        vec3        a[F::width], b[F::width], back[F::width];
        quat        q[F::width];
        mat3        m[F::width];
        const vec3 *pa[F::width], *pb[F::width], *rows[3][F::width];
        const quat *pq[F::width];
        vec3       *out[F::width];
        F           s;
        for( uint32 i = 0; i < F::width; ++i ) {
          a[i]         = random_vec3( rng );
          b[i]         = random_vec3( rng );
          q[i]         = random_turn( rng );
          const vec3 c = random_vec3( rng );
          m[i] =
            mat3( vec3( a[i].x, c.x, c.y ), vec3( c.x, a[i].y, c.z ), vec3( c.y, c.z, a[i].z ) );
          pa[i] = &a[i];
          pb[i] = &b[i];
          pq[i] = &q[i];
          for( int k = 0; k < 3; ++k ) {
            rows[k][i] = reinterpret_cast<const vec3 *>( &m[i] ) + k;
          }
          out[i] = &back[i];
          ph::set_lane( s, i, b[i].x );
        }
        const ph::vec3x<F> x = ph::take_vec3<F>( pa ), y = ph::take_vec3<F>( pb );
        const ph::vec3x<F> r0 = ph::take_vec3<F>( rows[0] ), r1 = ph::take_vec3<F>( rows[1] );
        const ph::sym3x<F> sym{ r0.x, r0.y, r0.z, r1.y, r1.z, ph::take_vec3<F>( rows[2] ).z };
        const F            along = ph::dot( x, y );
        for( uint32 which = 0; which < 9; ++which ) {
          ph::vec3x<F> got = x;
          switch( which ) {
            case 1: {
              got = x + y;
            } break;
            case 2: {
              got = x - y;
            } break;
            case 3: {
              got = x * s;
            } break;
            case 4: {
              got = ph::cross( x, y );
            } break;
            case 5: {
              got = ph::mul_add( x, s, y );
            } break;
            case 6: {
              got = ph::mul_take( x, s, y );
            } break;
            case 7: {
              got = ph::rotate_back( x, ph::take_quat<F>( pq ) );
            } break;
            case 8: {
              got = ph::mul( sym, y );
            } break;
          }
          ph::give_vec3( out, got );
          for( uint32 i = 0; i < F::width; ++i ) {
            const fp64 t = b[i].x;
            const vec3 expect[9] =
              { a[i],
                a[i] + b[i],
                a[i] - b[i],
                a[i] * t,
                cross( a[i], b[i] ),
                b[i] + a[i] * t,
                b[i] - a[i] * t,
                rotate( a[i], conj( q[i] ) ),
                m[i] * b[i] };
            const fp64 off = len( back[i] - expect[which] );
            // taken and given back as they were
            worst = std::fmax( worst, which == 0 && off != 0 ? 1 : off );
            worst = std::fmax( worst, std::fabs( ph::lane( along, i ) - dot( a[i], b[i] ) ) );
          }
        }
      }
      return worst;
    }

    TEST_CASE( "physics_lane_operations" ) {
      CHECK( wrong_lane_operations<ph::f64x4>() == 0 );
      CHECK( worst_lane_vectors<ph::f64x4>() < 1e-14 );
#if defined( VECMATH_HAS_AVX512 )
      CHECK( wrong_lane_operations<ph::f64x8>() == 0 );
      CHECK( worst_lane_vectors<ph::f64x8>() < 1e-14 );
#endif
      const fp64 run[5] = { 9, 1, 2, 4, 8 };
      CHECK( ph::total_of( ph::take_run( run + 1 ) ) == 15 );
    }
  } // namespace physics_test
} // namespace styx
