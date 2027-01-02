#pragma once

namespace styx {
  namespace physics_lanes_test {
    namespace wide = batch::wide;

    inline vec3 lane_vec3( split_mix::Rng64 &rng ) {
      const fp64 x = rng.drand( -1, 1 ), y = rng.drand( -1, 1 );
      return vec3( x, y, rng.drand( -1, 1 ) );
    }

#if defined( _MSC_VER )
#pragma warning( push )
#pragma warning( disable : 4324 ) // padded for its vectors' alignment
#endif
    struct lane_struct {
      fp64 number;
      vec3 before, vector;
      mat3 matrix;
    };
#if defined( _MSC_VER )
#pragma warning( pop )
#endif

    // Fields read from a struct per lane, and written back to another.
    template <class F> inline uint32 wrong_lane_fields() {
      split_mix::Rng64   rng( 5 );
      lane_struct        from[F::width], to[F::width];
      const lane_struct *p[F::width];
      lane_struct       *out[F::width];
      for( uint32 i = 0; i < F::width; ++i ) {
        const vec3 d = lane_vec3( rng ), e = lane_vec3( rng );
        from[i].number = rng.drand( -1, 1 );
        from[i].before = to[i].before = vec3( 7, 8, 9 );
        from[i].vector                = lane_vec3( rng );
        from[i].matrix =
          mat3( vec3( d.x, e.x, e.y ), vec3( e.x, d.y, e.z ), vec3( e.y, e.z, d.z ) );
        p[i]   = &from[i];
        out[i] = &to[i];
      }
      const F              number = physics::helpers::take_field<F>( p, &lane_struct::number );
      const wide::vec3x<F> vector = physics::helpers::take_field<F>( p, &lane_struct::vector );
      const wide::vec3x<F> turned =
        wide::mul( physics::helpers::take_field<F>( p, &lane_struct::matrix ), vector );
      physics::helpers::give_field( out, &lane_struct::vector, vector );
      uint32 wrong = 0;
      for( uint32 i = 0; i < F::width; ++i ) {
        const vec3 got(
          wide::lane( turned.x, i ), wide::lane( turned.y, i ), wide::lane( turned.z, i )
        );
        const bool ok = wide::lane( number, i ) == from[i].number &&
                        len( got - from[i].matrix * from[i].vector ) < 1e-14 &&
                        len( to[i].vector - from[i].vector ) == 0 &&
                        len( to[i].before - from[i].before ) == 0;
        wrong += ok ? 0 : 1;
      }
      return wrong;
    }

    TEST_CASE( "physics: lanes take and give a field of a struct each" ) {
      CHECK( wrong_lane_fields<wide::f64x4>() == 0 );
#if defined( VECMATH_HAS_AVX512 )
      CHECK( wrong_lane_fields<wide::f64x8>() == 0 );
#endif
    }
  } // namespace physics_lanes_test
} // namespace styx
