#pragma once

namespace styx {
  namespace combined_test {
    using namespace geometric;
    using gjk_test::random_point;
    using gjk_test::random_rotation;
    using gjk_test::random_shape;

    // Parts of every kind, thrown together in a ball.
    inline combined_placed random_combined(
      xor_shift::Rng32 &rng, uint32 count, fp64 spread, mem::arena_ref out, mem::arena_ref scratch
    ) {
      shape *parts = out.push_array<shape>( count );
      for( uint32 i = 0; i < count; ++i ) {
        parts[i] =
          random_shape( rng, rng.next() % ( shape_polygon_hull + 1 ), i % 3 == 0, spread, out );
      }
      combined_placed c = make_combined( parts, count, out, scratch );
      c.position        = random_point( rng, spread );
      c.rotation        = random_rotation( rng );
      return c;
    }

    constexpr uint32 counts[7] = { 1, 2, 8, 9, 20, 70, 300 };

    TEST_CASE( "combined: the mass of a cube in blocks is the cube's" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
      const vec3         middle( 3, -2, 1 );
      const quat         turn = norm( quat( 0.3, -0.2, 0.5, 0.8 ) );
      shape              parts[64];
      fp64               dense[64];
      for( uint32 i = 0; i < 64; ++i ) {
        const vec3 at( fp64( i % 4 ) - 1.5, fp64( i / 4 % 4 ) - 1.5, fp64( i / 16 ) - 1.5 );
        parts[i] = make_box( middle + rotate( at, turn ), turn, vec3( 0.5 ) );
        dense[i] = 3;
      }
      const combined_placed one = make_combined( parts, 64, arena, scratch );
      const combined_placed c   = make_combined( parts, 64, arena, scratch, dense );
      CHECK( scratch.pos() == 0 );
      CHECK( len( one.position - middle ) < 1e-13 );
      CHECK( one.combined->mass.volume == Approx( 64 ).epsilon( 1e-13 ) );
      CHECK( c.combined->mass.volume == Approx( 192 ).epsilon( 1e-13 ) );
      const mass_properties whole =
        shape_mass_properties( make_box( middle, turn, vec3( 2 ) ).core, scratch );
      for( uint32 r = 0; r < 3; ++r ) {
        for( uint32 k = 0; k < 3; ++k ) {
          // a cube's is the same however it is turned
          CHECK( std::fabs( one.combined->mass.inertia( r, k ) - whole.inertia( r, k ) ) < 1e-10 );
          CHECK(
            std::fabs( c.combined->mass.inertia( r, k ) - 3 * whole.inertia( r, k ) ) < 1e-10
          );
        }
      }
      for( uint32 i = 0; i < 64; ++i ) { // it lies where the parts did
        CHECK( len( part_of( c, i ).position - parts[i].position ) < 1e-13 );
      }
      // one side twice as heavy as the other
      shape two[2] =
        { make_box( vec3( -1, 0, 0 ), quat::identity(), vec3( 0.5 ) ),
          make_box( vec3( 2, 0, 0 ), quat::identity(), vec3( 0.5 ) ) };
      const fp64 heavy[2] = { 2, 1 };
      CHECK( len( make_combined( two, 2, arena, scratch, heavy ).position ) < 1e-15 );
      // nothing to weigh: the middle of the boxes
      const shape dots[2] = { make_point( vec3( 1, 0, 0 ) ), make_point( vec3( 5, 0, 0 ) ) };
      const combined_placed light = make_combined( dots, 2, arena, scratch );
      CHECK( light.combined->mass.volume == 0 );
      CHECK( len( light.position - vec3( 3, 0, 0 ) ) < 1e-15 );
    }

    TEST_CASE( "combined: the tree has each part once, and the boxes hold them" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 141 );
      uint32             wrong = 0;
      for( const uint32 count : counts ) {
        for( uint32 pass = 0; pass < 5; ++pass ) {
          const combined_placed c    = random_combined( rng, count, 4, arena, scratch );
          const combined_shape &s    = *c.combined;
          uint32               *seen = scratch.push_array<uint32>( count );
          std::memset( seen, 0, count * sizeof( uint32 ) );
          for( uint32 n = 0; n < s.node_count; ++n ) {
            for( const uint32 child : s.nodes[n].child ) {
              if( child != no_box && ( child & box_leaf ) != 0 ) {
                ++seen[child & ~box_leaf];
              } else if( child != no_box ) {
                wrong += child <= n || child >= s.node_count;
              }
            }
          }
          const axis_box box = box_of( c );
          for( uint32 i = 0; i < count; ++i ) {
            wrong += seen[i] != 1;
            const shape    p   = part_of( c, i );
            const axis_box own = box_of( p );
            wrong += !holds( rounded_out( grown( box, 1e-9 ) ), own );
            for( uint32 k = 0; k < 10; ++k ) {
              const fp64 away = len( support( p, random_point( rng, 1 ) ) - c.position );
              wrong += away > s.bounds[i] + 1e-12 || s.bounds[i] > s.bound;
            }
          }
          CHECK( s.node_count <= count / 4 + 1 );
          scratch.pop( scratch.pos() );
          arena.reset();
        }
      }
      CHECK( wrong == 0 );
    }

    // No part within the reach is left out, wherever the two are and however they move.
    TEST_CASE( "combined: finding parts against looking at each" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 142 );
      uint32             missed = 0, close = 0, disorder = 0, found = 0;
      for( const uint32 count : counts ) {
        if( count > 70 ) {
          continue; // every pair of them takes too long
        }
        for( uint32 pass = 0; pass < 40; ++pass ) {
          const fp64            spread = std::cbrt( fp64( count ) ) * 1.5;
          const combined_placed a      = random_combined( rng, count, spread, arena, scratch );
          const combined_placed b      = random_combined( rng, 12, 3, arena, scratch );
          const shape           s =
            random_shape( rng, pass % ( shape_polygon_hull + 1 ), pass % 2 == 0, spread, arena );
          parts_reach r;
          r.reach = pass % 3 == 0 ? 0 : rng.drand( 0, 0.5 );
          if( pass % 4 >= 2 ) {
            r.move_a = random_point( rng, 2 );
            r.move_b = random_point( rng, 2 );
          }
          const col::slice<uint32>    of_one = find_parts( a, s, r, scratch );
          const col::slice<part_pair> of_two = find_part_pairs( a, b, r, scratch );
          found += uint32( of_one.count + of_two.count );
          for( usize i = 1; i < of_one.count; ++i ) {
            disorder += of_one.data[i - 1] >= of_one.data[i];
          }
          for( usize i = 1; i < of_two.count; ++i ) {
            const part_pair p = of_two.data[i - 1], q = of_two.data[i];
            disorder += !( p.a < q.a || ( p.a == q.a && p.b < q.b ) );
          }
          // both move, only A, only B, and neither
          for( uint32 way = 0; way < 4; ++way ) {
            const vec3         none( 0, 0, 0 );
            const shape_motion ma = { way % 2 == 0 ? r.move_a : none, none, 0 };
            const shape_motion mb = { way / 2 == 0 ? r.move_b : none, none, 0 };
            usize              at = 0, on = 0;
            for( uint32 i = 0; i < count; ++i ) {
              const shape p    = part_of( a, i );
              const bool  here = at < of_one.count && of_one.data[at] == i;
              at += here;
              const bool near_s =
                gjk_within( p, s, r.reach * 0.999 ) || cast( p, ma, s, mb ).status != cast_missed;
              close += near_s;
              missed += near_s && !here;
              for( uint32 j = 0; j < b.combined->count; ++j ) {
                const bool there =
                  on < of_two.count && of_two.data[on].a == i && of_two.data[on].b == j;
                on += there;
                if( !there ) {
                  const shape q = part_of( b, j );
                  missed += gjk_within( p, q, r.reach * 0.999 );
                  missed += way < 3 && cast( p, ma, q, mb ).status == cast_overlaps;
                  if( way < 3 ) {
                    cast_options o;
                    o.overlap = 1e-3;
                    missed += cast( p, ma, q, mb, o ).status != cast_missed;
                  }
                }
              }
            }
            disorder += at != of_one.count || on != of_two.count;
          }
          scratch.pop( scratch.pos() );
          arena.reset();
        }
      }
      CHECK( missed == 0 );
      CHECK( disorder == 0 );
      CHECK( close > 400 );
      CHECK( found > 1000 );
    }

    TEST_CASE( "combined: a large floor askew is near to few parts" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
      shape             *parts = arena.push_array<shape>( 512 );
      for( uint32 i = 0; i < 512; ++i ) {
        const vec3 at( fp64( i % 8 ), fp64( i / 8 % 8 ), fp64( i / 64 ) );
        parts[i] = make_box( at, quat::identity(), vec3( 0.5 ) );
      }
      combined_placed c = make_combined( parts, 512, arena, scratch );
      c.rotation        = norm( quat( 0.35, 0.1, 0.25, 1 ) );
      const fp64 low    = [&] {
        fp64 y = 0;
        for( uint32 i = 0; i < 512; ++i ) {
          y = std::fmin( y, support( part_of( c, i ), vec3( 0, -1, 0 ) ).y - c.position.y );
        }
        return y;
      }();
      c.position        = vec3( 0, -low, 0 ); // on one corner
      const shape floor = make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 50, 1, 50 ) );
      parts_reach r;
      r.reach = 0.01;
      CHECK( find_parts( c, floor, r, scratch ).count == 1 );
    }

    TEST_CASE( "combined: rays, casts and distances against each part by itself" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 143 );
      uint32             wrong = 0, rays = 0, casts = 0, distances = 0;
      for( const uint32 count : counts ) {
        for( uint32 pass = 0; pass < 60; ++pass ) {
          const fp64            spread = std::cbrt( fp64( count ) ) * 1.5;
          const combined_placed c      = random_combined( rng, count, spread, arena, scratch );
          const vec3            from   = random_point( rng, 3 * spread );
          const vec3            move   = ( c.position + random_point( rng, spread ) - from ) * 1.5;
          const shape           given =
            random_shape( rng, pass % ( shape_polygon_hull + 1 ), true, 1, arena );
          const shape         s     = { from, given.rotation, given.core };
          const vec3          spin  = pass % 2 == 0 ? vec3( 0, 0, 0 ) : random_point( rng, 1 );
          const fp64          reach = rng.drand( 0, 4 );
          const vec3          none( 0, 0, 0 );
          const shape_motion  goes = make_motion( s, move, spin ), still = { none, none, 0 };
          const part_ray      r        = cast_ray( from, move, c );
          const part_cast     k        = cast( s, goes, c );
          const part_distance d        = distance_within( s, c, reach );
          uint32              ray_part = no_part, cast_part = no_part;
          fp64                ray_time = 1, cast_time = 1, nearest = reach;
          bool                deep = false;
          for( uint32 i = 0; i < count; ++i ) {
            const shape    p = part_of( c, i );
            const ray_res  a = cast_ray( from, move, p );
            const cast_res b = cast( s, goes, p, still );
            if( a.status != cast_missed && ( ray_part == no_part || a.time < ray_time ) ) {
              ray_part = i;
              ray_time = a.time;
            }
            if( b.status != cast_missed && ( cast_part == no_part || b.time < cast_time ) ) {
              cast_part = i;
              cast_time = b.time;
            }
            const distance_res e = distance( s, p );
            deep                 = deep || e.status == gjk_deep;
            nearest              = std::fmin( nearest, e.distance );
          }
          rays += ray_part != no_part;
          casts += cast_part != no_part;
          distances += d.part != no_part;
          wrong += r.part != ray_part || r.hit.time != ray_time;
          wrong += k.part != cast_part || k.hit.time != cast_time;
          wrong += ( d.d.status == gjk_deep ) != deep;
          wrong += !deep && ( d.part != no_part ) != ( nearest < reach );
          wrong += !deep && d.part != no_part && std::fabs( d.d.distance - nearest ) > 1e-9;
          CHECK( scratch.pos() == 0 );
          arena.reset();
        }
      }
      CHECK( wrong == 0 );
      CHECK( rays > 100 );
      CHECK( casts > 100 );
      CHECK( distances > 50 );
    }

    // A part goes the way that it goes with the whole one.
    TEST_CASE( "combined: a part that turns about the whole one's middle" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 144 );
      uint32             wrong = 0, touched = 0;
      fp64               off = 0;
      for( uint32 i = 0; i < 2000; ++i ) {
        const shape part =
          random_shape( rng, i % ( shape_polygon_hull + 1 ), i % 2 == 0, 3, arena );
        const vec3         middle = random_point( rng, 3 ), move = random_point( rng, 6 );
        const vec3         turn = random_point( rng, 1.5 );
        const vec3         arm  = middle - part.position;
        const shape_motion m    = { move, turn, len( arm ) + bound_of( part.core ), arm };
        const fp64         t    = rng.drand( 0, 1 );
        const quat         q    = rotation_step( quat::identity(), turn, t );
        const shape        at   = shape_at( part, m, t );
        off = std::fmax( off, len( at.position - ( middle + move * t + rotate( -arm, q ) ) ) );
        const shape        wall = make_box( vec3( 4, 0, 0 ), quat::identity(), vec3( 0.1, 9, 9 ) );
        const vec3         none( 0, 0, 0 );
        const shape_motion still = { none, none, 0 };
        const cast_res     c     = cast( part, m, wall, still );
        touched += c.status == cast_touches;
        for( uint32 k = 0; k <= 40 && c.status != cast_overlaps; ++k ) {
          const fp64 time = c.time * k / 40;
          // the last is the touch
          wrong += ( k < 40 || c.status == cast_missed ) &&
                   gjk_intersect( shape_at( part, m, time ), wall );
        }
        if( c.status == cast_touches ) {
          wrong += distance( shape_at( part, m, c.time ), wall ).distance > 1.1e-4;
        }
        arena.reset();
      }
      CHECK( off < 1e-13 );
      CHECK( wrong == 0 );
      CHECK( touched > 300 );
    }
  } // namespace combined_test
} // namespace styx
