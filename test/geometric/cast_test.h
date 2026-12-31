#pragma once

namespace styx {
  namespace cast_test {
    using namespace geometric;
    using gjk_test::pair_seed;
    using gjk_test::random_point;
    using gjk_test::random_shape;

    // Every pair of kinds, both moving and most of them turning, against the distances at many
    // times: no overlap before the touch, the distance at it as promised, none at all in a miss.
    TEST_CASE( "cast: every pair of kinds against small steps" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 91 );
      uint32             touched = 0, missed = 0, overlapped = 0, undecided = 0, wrong = 0;
      uint32             rounds = 0, casts = 0;
      fp64               worst = 0;
      for( uint32 ka = 0; ka <= shape_polygon_hull; ++ka ) {
        for( uint32 kb = 0; kb <= shape_polygon_hull; ++kb ) {
          rng.reseed( pair_seed( 91, ka, kb ) );
          for( uint32 i = 0; i < 8; ++i ) {
            const usize mark = arena.pos();
            const shape x    = random_shape( rng, ka, i % 4 == 1, 3, arena );
            const shape y    = random_shape( rng, kb, i % 4 == 3, 3, arena );
            const fp64  spin = i % 3 == 0 ? 0 : 1.0;
            // they swap places, more or less
            const vec3         way = ( y.position - x.position ) * 0.6;
            const shape_motion mx =
              make_motion( x, way + random_point( rng, 1 ), random_point( rng, spin ) );
            const shape_motion my =
              make_motion( y, random_point( rng, 1 ) - way, random_point( rng, spin ) );
            const cast_options o;
            const cast_res     c = cast( x, mx, y, my, o );
            CAPTURE( ka, kb, i );
            ++casts;
            rounds += c.rounds;
            switch( c.status ) {
              case cast_overlaps: {
                ++overlapped;
                wrong += c.time != 0 || !gjk_intersect( x, y );
              } break;
              case cast_touches: {
                ++touched;
                const shape        xt = shape_at( x, mx, c.time ), yt = shape_at( y, my, c.time );
                const distance_res d = distance( xt, yt );
                wrong += d.status != gjk_separated || d.distance > o.touch + 1e-9;
                worst = std::fmax( worst, std::fabs( d.distance - c.distance ) );
                worst = std::fmax( worst, len( c.point_a - c.point_b - c.normal * c.distance ) );
              } break;
              case cast_undecided: {
                ++undecided;
              } break;
              case cast_missed: {
                ++missed;
              } break;
            }
            for( uint32 k = 0; k < 60 && c.status != cast_overlaps; ++k ) {
              const fp64 t = c.time * k / 60;
              wrong += gjk_intersect( shape_at( x, mx, t ), shape_at( y, my, t ) );
            }
            arena.pop( arena.pos() - mark );
          }
        }
      }
      INFO( "rounds per cast " << fp64( rounds ) / casts );
      CHECK( wrong == 0 );
      CHECK( worst < 1e-8 );
      CHECK( undecided * 100 <= casts );
      CHECK( touched > 100 );
      CHECK( missed > 20 );
      CHECK( overlapped > 20 );
    }

    TEST_CASE( "cast: a bullet, a plank that swings, and what passes" ) {
      const quat         id = quat::identity();
      const vec3         none( 0, 0, 0 );
      const shape        wall  = make_box( none, id, vec3( 0.001, 2, 2 ) );
      const shape_motion still = make_motion( wall, none );
      // 1 km/s for a 60th of a second, at a wall 2 mm thick
      const shape    bullet = make_sphere( vec3( -5, 0, 0 ), 0.01 );
      const vec3     fast( 1000.0 / 60, 0, 0 );
      const cast_res hit = cast( bullet, make_motion( bullet, fast ), wall, still );
      CHECK( hit.status == cast_touches );
      CHECK( std::fabs( hit.time * fast.x - ( 5 - 0.011 ) ) <= 1e-4 );
      CHECK( len( hit.normal - vec3( -1, 0, 0 ) ) < 1e-12 );
      // both ways round
      const cast_res back = cast( wall, still, bullet, make_motion( bullet, fast ) );
      CHECK( back.time == Approx( hit.time ) );
      CHECK( len( back.normal - vec3( 1, 0, 0 ) ) < 1e-12 );
      // a plank turns a quarter about its middle, and its end meets a ball there
      const shape        plank = make_box( none, id, vec3( 2, 0.1, 0.1 ) );
      const shape        ball  = make_sphere( vec3( 0, 1.5, 0 ), 0.2 );
      const shape_motion swing = make_motion( plank, none, vec3( 0, 0, 1.5707963267948966 ) );
      const cast_res     met   = cast( plank, swing, ball, make_motion( ball, none ) );
      CHECK( met.status == cast_touches );
      // the plank's side is 0.3 from the ball's middle when sin( angle left ) is 0.3 / 1.5
      CHECK( met.time == Approx( 1 - std::asin( 0.2 ) / 1.5707963267948966 ).margin( 1e-3 ) );
      // sliding along a wall, away from it, and stopping before it
      const shape beside = make_box( vec3( -0.50105, 0, 0 ), id, vec3( 0.5 ) );
      CHECK(
        cast( beside, make_motion( beside, vec3( 0, 1, 0 ) ), wall, still ).status == cast_missed
      );
      CHECK(
        cast( beside, make_motion( beside, vec3( -1, 0, 0 ) ), wall, still ).status == cast_missed
      );
      const cast_res into = cast( beside, make_motion( beside, vec3( 1, 0, 0 ) ), wall, still );
      CHECK( into.status == cast_touches );
      CHECK( into.time == 0 );
      const vec3 almost( 4.98, 0, 0 );
      CHECK( cast( bullet, make_motion( bullet, almost ), wall, still ).status == cast_missed );
      // those that barely meet are left out when asked
      const vec3   barely( 4.995, 0, 0 );
      cast_options o;
      CHECK( cast( bullet, make_motion( bullet, barely ), wall, still, o ).status == cast_touches );
      o.overlap = 0.01;
      CHECK( cast( bullet, make_motion( bullet, barely ), wall, still, o ).status == cast_missed );
    }

    // Rays at every kind of shape. Where they enter has to be on the surface, with nothing of the
    // shape before it and the normal's plane holding the shape; a miss has nothing on it at all.
    TEST_CASE( "cast_ray: every kind of shape" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 92 );
      uint32             hits = 0, missed = 0, inside = 0, wrong = 0;
      fp64               off_flat = 0, off_curved = 0, plane = 0;
      for( uint32 kind = 0; kind <= shape_polygon_hull; ++kind ) {
        for( uint32 i = 0; i < 200; ++i ) {
          rng.reseed( pair_seed( 92, kind, i ) );
          const usize   mark = arena.pos();
          const shape   s    = random_shape( rng, kind, i % 2 == 1, 1, arena );
          const vec3    from = random_point( rng, 4 );
          const vec3    move = ( s.position + random_point( rng, 0.8 ) - from ) * 1.5;
          const ray_res r    = cast_ray( from, move, s );
          CAPTURE( kind, i );
          if( r.status == cast_touches ) {
            ++hits;
            const bool curved = kind == shape_ellipsoid || kind == shape_cylinder ||
                                kind == shape_frustum || kind == shape_disc ||
                                kind == shape_ellipse;
            fp64      &off    = curved ? off_curved : off_flat;
            off               = std::fmax( off, nearest_surface( r.at, s ).distance );
            wrong += gjk_intersect( make_point( from + move * ( r.time - 1e-6 ) ), s );
            wrong += dot( r.normal, move ) > 0 || std::fabs( len( r.normal ) - 1 ) > 1e-12;
            plane = std::fmax( plane, dot( support( s, r.normal ) - r.at, r.normal ) );
          } else {
            missed += r.status == cast_missed;
            inside += r.status == cast_overlaps;
            wrong += r.status == cast_overlaps && !gjk_intersect( make_point( from ), s );
            for( uint32 k = 0; k <= 100 && r.status == cast_missed; ++k ) {
              wrong += gjk_intersect( make_point( from + move * ( k / 100.0 ) ), s );
            }
          }
          arena.pop( arena.pos() - mark );
        }
      }
      CHECK( wrong == 0 );
      CHECK( off_flat < 1e-9 );
      CHECK( off_curved < 1e-8 );
      CHECK( plane < 1e-8 );
      CHECK( hits > 500 );
      CHECK( missed > 100 );
      CHECK( inside > 5 );
    }

    // Rays that pass a rounded side within a hair of its tangent. A hit is on the surface, however
    // long the ray and slight the angle.
    TEST_CASE( "cast_ray: a ray that grazes a rounded side" ) {
      xor_shift::Rng32 rng( 5 );
      const fp64       round = 0.5;
      const quat       lying = quat::rotation_z( 1.5707963267948966 );
      const vec3       none( 0, 0, 0 );
      const shape      shapes[] =
        { make_segment( none, lying, 1.0, round ), make_cylinder( none, lying, 1.0, round ),
          make_box( none, quat::identity(), vec3( 1, 0.3, 0.3 ), round ) };
      uint32 hits  = 0;
      fp64   worst = 0;
      for( uint32 i = 0; i < 3000; ++i ) {
        const uint32 kind   = i % 3;
        const fp64   length = i % 2 == 0 ? 4 : 100;
        const fp64   turn   = rng.drand( 0, 6.28 );
        const fp64   off    = std::pow( 10.0, rng.drand( -12, -7 ) ) * ( i % 4 < 2 ? -1 : 1 );
        const vec3   out( 0, std::cos( turn ), std::sin( turn ) );
        const vec3   middle =
          kind < 2 ? none : vec3( 0, std::copysign( 0.3, out.y ), std::copysign( 0.3, out.z ) );
        const vec3 way  = norm( vec3( rng.drand( -0.2, 0.2 ), -out.z, out.y ) );
        const vec3 from = middle + out * ( round + off ) - way * ( rng.drand( 0.2, 0.8 ) * length );
        const ray_res r = cast_ray( from, way * length, shapes[kind] );
        if( r.status == cast_touches ) {
          ++hits;
          worst = std::fmax( worst, nearest_surface( r.at, shapes[kind] ).distance );
        }
      }
      CHECK( hits > 1500 );
      CHECK( worst < 1e-7 );
    }

    // The closed forms of spheres and boxes against the search that all other shapes take.
    TEST_CASE( "cast_ray: spheres and boxes against the general search" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 93 );
      uint32             hits = 0, differ = 0;
      fp64               worst = 0;
      for( uint32 i = 0; i < 2000; ++i ) {
        const bool   round = i % 2 == 0;
        const shape  s     = random_shape( rng, round ? shape_point : shape_box, round, 1, arena );
        const vec3   from  = random_point( rng, 4 );
        const vec3   move  = ( s.position + random_point( rng, 1 ) - from ) * 1.5;
        const vec3   none( 0, 0, 0 );
        cast_options o;
        o.touch          = 1e-9;
        const ray_res  r = cast_ray( from, move, s );
        const cast_res c = geometric::helpers::advance(
          make_point( from ), shape_motion{ move, none, 0 }, s, shape_motion{ none, none, 0 }, o, 0,
          none
        );
        if( r.status != c.status ) {
          ++differ; // grazes it
          continue;
        }
        if( r.status == cast_touches ) {
          ++hits;
          worst = std::fmax( worst, std::fabs( r.time - c.time ) * len( move ) );
          worst = std::fmax( worst, round ? 0 : len( r.normal - c.normal ) );
        }
      }
      CHECK( differ <= 2 );
      CHECK( worst < 1e-8 );
      CHECK( hits > 500 );
      // straight along a side, from a corner's height, and with nowhere to go
      const shape box = make_box( vec3( 0, 0, 0 ), quat::identity(), vec3( 1 ) );
      CHECK( cast_ray( vec3( -3, 1.5, 0 ), vec3( 6, 0, 0 ), box ).status == cast_missed );
      CHECK( cast_ray( vec3( -3, 0, 0 ), vec3( 0, 0, 0 ), box ).status == cast_missed );
      CHECK( cast_ray( vec3( 0, 0.5, 0 ), vec3( 6, 0, 0 ), box ).status == cast_overlaps );
      const ray_res r = cast_ray( vec3( -3, 0.5, 0 ), vec3( 6, 0, 0 ), box );
      CHECK( r.status == cast_touches );
      CHECK( r.time == Approx( 1.0 / 3 ) );
      CHECK( r.normal == vec3( -1, 0, 0 ) );
    }
  } // namespace cast_test
} // namespace styx
