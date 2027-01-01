#pragma once

namespace styx {
  namespace combined_test {
    using namespace geometric;
    using gjk_test::random_point;
    using gjk_test::random_rotation;
    using gjk_test::random_shape;

    // Parts of every kind, thrown together in a ball.
    inline shape random_combined(
      xor_shift::Rng32 &rng, uint32 count, fp64 spread, mem::arena_ref out, mem::arena_ref scratch
    ) {
      shape *parts = out.push_array<shape>( count );
      for( uint32 i = 0; i < count; ++i ) {
        parts[i] =
          random_shape( rng, rng.next() % ( shape_polygon_hull + 1 ), i % 3 == 0, spread, out );
      }
      shape c    = make_combined( parts, count, out, scratch );
      c.position = random_point( rng, spread );
      c.rotation = random_rotation( rng );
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
      const shape one = make_combined( parts, 64, arena, scratch );
      const shape c   = make_combined( parts, 64, arena, scratch, dense );
      CHECK( scratch.pos() == 0 );
      CHECK( len( one.position - middle ) < 1e-13 );
      CHECK( combined_of( one.core ).mass.volume == Approx( 64 ).epsilon( 1e-13 ) );
      CHECK( combined_of( c.core ).mass.volume == Approx( 192 ).epsilon( 1e-13 ) );
      const mass_properties whole =
        shape_mass_properties( make_box( middle, turn, vec3( 2 ) ).core, scratch );
      for( uint32 r = 0; r < 3; ++r ) {
        for( uint32 k = 0; k < 3; ++k ) {
          // a cube's is the same however it is turned
          CHECK(
            std::fabs( combined_of( one.core ).mass.inertia( r, k ) - whole.inertia( r, k ) ) <
            1e-10
          );
          CHECK(
            std::fabs( combined_of( c.core ).mass.inertia( r, k ) - 3 * whole.inertia( r, k ) ) <
            1e-10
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
      const shape light   = make_combined( dots, 2, arena, scratch );
      CHECK( combined_of( light.core ).mass.volume == 0 );
      CHECK( len( light.position - vec3( 3, 0, 0 ) ) < 1e-15 );
    }

    TEST_CASE( "combined: the tree has each part once, and the boxes hold them" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 141 );
      uint32             wrong = 0;
      for( const uint32 count : counts ) {
        for( uint32 pass = 0; pass < 5; ++pass ) {
          const shape           c    = random_combined( rng, count, 4, arena, scratch );
          const combined_shape &s    = combined_of( c.core );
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
            const axis_box at_rest = box_of( vec3( 0, 0, 0 ), quat::identity(), s.parts[i].core );
            wrong += s.boxes[i].lower != at_rest.lower || s.boxes[i].upper != at_rest.upper;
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
          const fp64  spread = std::cbrt( fp64( count ) ) * 1.5;
          const shape a      = random_combined( rng, count, spread, arena, scratch );
          const shape b      = random_combined( rng, 12, 3, arena, scratch );
          const shape s =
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
              for( uint32 j = 0; j < part_count( b.core ); ++j ) {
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
      shape c        = make_combined( parts, 512, arena, scratch );
      c.rotation     = norm( quat( 0.35, 0.1, 0.25, 1 ) );
      const fp64 low = [&] {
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
          const fp64  spread = std::cbrt( fp64( count ) ) * 1.5;
          const shape c      = random_combined( rng, count, spread, arena, scratch );
          const vec3  from   = random_point( rng, 3 * spread );
          const vec3  move   = ( c.position + random_point( rng, spread ) - from ) * 1.5;
          const shape given =
            random_shape( rng, pass % ( shape_polygon_hull + 1 ), true, 1, arena );
          const shape        s     = { from, given.rotation, given.core };
          const vec3         spin  = pass % 2 == 0 ? vec3( 0, 0, 0 ) : random_point( rng, 1 );
          const fp64         reach = rng.drand( 0, 4 );
          const vec3         none( 0, 0, 0 );
          const shape_motion goes = make_motion( s, move, spin ), still = { none, none, 0 };
          const ray_res      r        = cast_ray( from, move, c );
          const cast_res     k        = cast( s, goes, c, still );
          const distance_res d        = distance_within( s, c, reach );
          const bool         found    = d.status != gjk_beyond;
          uint32             ray_part = no_part, cast_part = no_part;
          fp64               ray_time = 1, cast_time = 1, nearest = reach;
          bool               deep = false;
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
          distances += found;
          wrong += ( r.status == cast_missed ) != ( ray_part == no_part ) || r.time != ray_time;
          wrong += r.status != cast_missed && r.part != ray_part;
          wrong += ( k.status == cast_missed ) != ( cast_part == no_part ) || k.time != cast_time;
          wrong += k.status != cast_missed && ( k.part_a != 0 || k.part_b != cast_part );
          wrong += ( d.status == gjk_deep ) != deep;
          wrong += !deep && found != ( nearest < reach );
          wrong += !deep && found && std::fabs( d.distance - nearest ) > 1e-9;
          wrong += gjk_within( s, c, reach ) != ( deep || nearest < reach );
          CHECK( scratch.pos() == 0 );
          arena.reset();
        }
      }
      CHECK( wrong == 0 );
      CHECK( rays > 100 );
      CHECK( casts > 100 );
      CHECK( distances > 50 );
    }

    // What a query gives for whole shapes against the same query for every two of their parts.
    inline bool same_contact( const contact_res &c, const contact_res &d, uint32 a, uint32 b ) {
      return c.part_a == a && c.part_b == b && c.status == d.status && c.distance == d.distance &&
             len( c.normal - d.normal ) == 0 && len( c.point_a - d.point_a ) == 0 &&
             len( c.point_b - d.point_b ) == 0;
    }

    inline bool same_manifold( const manifold_res &m, const manifold_res &n, uint32 a, uint32 b ) {
      bool same = m.count == n.count && m.still_frames == n.still_frames &&
                  same_contact( m.contact, n.contact, a, b );
      for( uint32 k = 0; same && k < n.count; ++k ) {
        same = len( m.points[k].point_a - n.points[k].point_a ) == 0 &&
               len( m.points[k].point_b - n.points[k].point_b ) == 0;
      }
      return same;
    }

    inline manifold_options each_by_itself() {
      manifold_options o;
      o.merged.enabled = false;
      return o;
    }
    inline cap_manifold_options each_cap_by_itself() {
      cap_manifold_options o;
      o.merged.enabled = false;
      return o;
    }

    // A table on a floor stands on four legs. Asked for each by itself, each goes on from its own
    // points.
    TEST_CASE( "combined: a table has a contact at each leg" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
      const quat         none = quat::identity();
      const vec3         leg( 0.05, 0.4, 0.05 );
      const shape        parts[5] = {
        make_box( vec3( 0, 0.85, 0 ), none, vec3( 1, 0.05, 0.6 ) ),
        make_box( vec3( -0.9, 0.4, -0.5 ), none, leg ),
        make_box( vec3( 0.9, 0.4, -0.5 ), none, leg ),
        make_box( vec3( -0.9, 0.4, 0.5 ), none, leg ),
        make_box( vec3( 0.9, 0.4, 0.5 ), none, leg ),
      };
      shape       table               = make_combined( parts, 5, arena, scratch );
      const shape floor               = make_box( vec3( 0, -0.499, 0 ), none, vec3( 5, 0.5, 5 ) );
      const col::slice<contact_res> c = contact( table, floor, arena );
      REQUIRE( c.count == 4 );
      const vec3                     guess( 0, 0, 0 );
      const manifold_options         each = each_by_itself();
      const col::slice<manifold_res> m    = manifold( table, floor, arena, 0.01, guess, {}, each );
      const col::slice<manifold_res> o =
        cap_manifold( floor, table, arena, 0.01, guess, {}, each_cap_by_itself() );
      REQUIRE( m.count == 4 );
      REQUIRE( o.count == 4 );
      for( uint32 i = 0; i < 4; ++i ) {
        CHECK( c.data[i].part_a == i + 1 );
        CHECK( c.data[i].part_b == 0 );
        CHECK( c.data[i].distance == Approx( -0.001 ) );
        CHECK( m.data[i].contact.part_a == i + 1 );
        CHECK( m.data[i].count == 4 );
        CHECK( o.data[i].contact.part_a == 0 );
        CHECK( o.data[i].contact.part_b == i + 1 );
      }
      const col::slice<manifold_history> last =
        manifold_histories_of( { m.data, m.count }, table, floor, arena );
      // hardly moved: each leg goes on with its own points, where there are any
      table.rotation = norm( quat( 0, 0, 1e-6, 1 ) );
      const col::slice<manifold_res> n =
        manifold( table, floor, arena, 0.01, guess, { last.data, last.count }, each );
      REQUIRE( n.count == 4 );
      for( uint32 i = 0; i < 4; ++i ) {
        CHECK( n.data[i].still_frames == 1 );
      }
      const col::slice<manifold_res> some =
        manifold( table, floor, arena, 0.01, guess, { last.data + 2, 2 }, each );
      REQUIRE( some.count == 4 );
      for( uint32 i = 0; i < 4; ++i ) {
        CHECK( some.data[i].still_frames == ( i < 2 ? 0u : 1u ) );
      }
      // two convex shapes have one
      CHECK( contact( parts[1], floor, arena ).count == 1 );
      CHECK( manifold( parts[1], floor, arena ).count == 1 );
      CHECK( contact( parts[0], floor, arena ).count == 0 );
      CHECK( manifold( parts[0], floor, arena ).count == 0 );
    }

    // Together the legs have one manifold, with a point under the outer corner of each.
    TEST_CASE( "combined: a table stands on a point under each leg" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
      const quat         none = quat::identity();
      const vec3         leg( 0.05, 0.4, 0.05 );
      const shape        parts[5] = {
        make_box( vec3( 0, 0.85, 0 ), none, vec3( 1, 0.05, 0.6 ) ),
        make_box( vec3( -0.9, 0.4, -0.5 ), none, leg ),
        make_box( vec3( 0.9, 0.4, -0.5 ), none, leg ),
        make_box( vec3( -0.9, 0.4, 0.5 ), none, leg ),
        make_box( vec3( 0.9, 0.4, 0.5 ), none, leg ),
      };
      shape       table = make_combined( parts, 5, arena, scratch );
      const shape floor = make_box( vec3( 0, -0.499, 0 ), none, vec3( 5, 0.5, 5 ) );
      for( uint32 cap = 0; cap < 2; ++cap ) {
        for( uint32 swapped = 0; swapped < 2; ++swapped ) {
          CAPTURE( cap, swapped );
          const shape                   &a = swapped ? floor : table, &b = swapped ? table : floor;
          const col::slice<manifold_res> m =
            cap ? cap_manifold( a, b, arena ) : manifold( a, b, arena );
          REQUIRE( m.count == 1 );
          const manifold_res &r = m.data[0];
          CHECK( r.normal.y == Approx( swapped ? -1 : 1 ) );
          CHECK( r.contact.distance == Approx( -0.001 ) );
          CHECK( r.contact.part_a + r.contact.part_b == 1 ); // the first leg
          REQUIRE( r.count == 4 );
          uint32 under = 0; // which corners
          for( uint32 k = 0; k < 4; ++k ) {
            const vec3 p = r.points[k].point_a;
            CHECK( std::fabs( p.x ) == Approx( 0.94 ) ); // the margin in from the edge
            CHECK( std::fabs( p.z ) == Approx( 0.54 ) );
            under |= 1u << ( ( p.x > 0 ? 1 : 0 ) + ( p.z > 0 ? 2 : 0 ) );
          }
          CHECK( under == 15 );
          // hardly moved: the same points once more. Moved further: found again
          const col::slice<manifold_history> last =
            manifold_histories_of( { m.data, m.count }, a, b, arena );
          for( uint32 moved = 0; moved < 2; ++moved ) {
            shape c = a;
            c.position.x += moved ? 0.01 : 1e-5;
            const vec3                     no( 0, 0, 0 );
            const col::slice<manifold_res> n =
              cap ? cap_manifold( c, b, arena, 0.01, no, { last.data, last.count } ) :
                    manifold( c, b, arena, 0.01, no, { last.data, last.count } );
            REQUIRE( n.count == 1 );
            CHECK( n.data[0].count == 4 );
            CHECK( n.data[0].still_frames == ( moved ? 0u : 1u ) );
          }
        }
      }
    }

    // A cube of many blocks in the corner of a floor and two walls that are one shape: three
    // manifolds, and none from where the blocks or the walls meet.
    TEST_CASE( "combined: a normal for each side that is touched" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
      const quat         none     = quat::identity();
      const shape        sides[3] = {
        make_box( vec3( 4, -1, 4 ), none, vec3( 5, 1, 5 ) ),
        make_box( vec3( -1, 4, 4 ), none, vec3( 1, 4, 5 ) ),
        make_box( vec3( 5, 4, -1 ), none, vec3( 5, 4, 1 ) ),
      };
      const shape corner = make_combined( sides, 3, arena, scratch );
      shape       cells[64];
      for( uint32 i = 0; i < 64; ++i ) {
        const vec3 at( i % 4 + 0.5, i / 4 % 4 + 0.5, i / 16 + 0.5 );
        cells[i] = make_box( at * 0.25 - vec3( 0.001 ), none, vec3( 0.125 ) );
      }
      const shape                    cube = make_combined( cells, 64, arena, scratch );
      const col::slice<manifold_res> m    = manifold( cube, corner, arena );
      REQUIRE( m.count == 3 );
      vec3 sum( 0, 0, 0 );
      for( uint32 i = 0; i < 3; ++i ) {
        sum = sum + m.data[i].normal;
        CHECK( m.data[i].count == 4 );
        CHECK( m.data[i].contact.distance == Approx( -0.001 ) );
        for( uint32 k = 0; k < i; ++k ) {
          CHECK( std::fabs( dot( m.data[i].normal, m.data[k].normal ) ) < 1e-9 );
        }
      }
      CHECK( len( sum - vec3( 1, 1, 1 ) ) < 1e-9 );
    }

    // Told what it found the frame before, it asks only the outer parts, and finds what it does
    // when it asks them all: how deep the shapes are, and how wide they stand.
    TEST_CASE( "combined: the outer parts are enough" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 23 );
      const quat         none = quat::identity();
      const vec3         no( 0, 0, 0 );
      shape              cells[125];
      for( uint32 i = 0; i < 125; ++i ) {
        const vec3 at( i % 5 - 2.0, i / 5 % 5 - 2.0, i / 25 - 2.0 );
        cells[i] = make_box( at * 0.2, none, vec3( 0.1 ) );
      }
      shape       block = make_combined( cells, 125, arena, scratch );
      const shape slab  = make_box( vec3( 0, -1, 0 ), none, vec3( 5, 1, 5 ) );
      const usize mark  = arena.pos();
      uint32      wrong = 0;
      for( uint32 pass = 0; pass < 60; ++pass ) {
        shape under                              = pass % 2 == 0 ? slab : block;
        under.position.y                         = pass % 2 == 0 ? -1 : -0.5;
        const vec3 tilt                          = random_point( rng, 0.002 );
        block.position                           = vec3( 0.3 * tilt.x / 0.002, 0.499, 0.1 );
        block.rotation                           = norm( quat( tilt.x, tilt.y * 100, tilt.z, 1 ) );
        const col::slice<manifold_res>     first = manifold( block, under, arena );
        const col::slice<manifold_history> last =
          manifold_histories_of( { first.data, first.count }, block, under, arena );
        block.position                     = block.position + random_point( rng, 0.002 );
        const col::slice<manifold_res> all = manifold( block, under, arena );
        const col::slice<manifold_res> outer =
          manifold( block, under, arena, 0.01, no, { last.data, last.count } );
        wrong += first.count != 1 || all.count != 1 || outer.count != 1;
        if( all.count == 1 && outer.count == 1 ) {
          const manifold_res &m = all.data[0], &n = outer.data[0];
          fp64                wide[2] = { 0, 0 };
          for( uint32 k = 0; k < m.count; ++k ) {
            wide[0] = std::fmax( wide[0], len( m.points[k].point_b - m.points[0].point_b ) );
          }
          for( uint32 k = 0; k < n.count; ++k ) {
            wide[1] = std::fmax( wide[1], len( n.points[k].point_b - n.points[0].point_b ) );
          }
          wrong += n.still_frames != 0 || dot( m.normal, n.normal ) < 0.9999;
          wrong += std::fabs( m.contact.distance - n.contact.distance ) > 0.0003;
          wrong += wide[1] < 0.85 * wide[0]; // the points it had are favoured
        }
        arena.pop( arena.pos() - mark );
      }
      CHECK( wrong == 0 );
    }

    // What is added to a combined core's radius grows each part by it.
    TEST_CASE( "combined: a radius around all the parts" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 147 );
      uint32             wrong = 0, met = 0, touched = 0;
      for( uint32 pass = 0; pass < 200; ++pass ) {
        shape a    = random_combined( rng, 20, 3, arena, scratch );
        shape b    = pass % 2 == 0 ? random_combined( rng, 9, 2, arena, scratch ) :
                                     random_shape( rng, pass % shape_combined, true, 1, arena );
        b.position = a.position + random_point( rng, 7 );
        a.core.radius += 0.3;
        b.core.radius += 0.2;
        const vec3                    from = a.position + random_point( rng, 9 );
        const vec3                    move = ( a.position - from ) * 2;
        const ray_res                 r    = cast_ray( from, move, a );
        const col::slice<contact_res> t    = contact( a, b, scratch );
        const axis_box                box  = grown( box_of( a ), 1e-9 );
        fp64                          time = 2, closest = 1e30;
        bool                          deep = false;
        usize                         n    = 0;
        for( uint32 i = 0; i < 20; ++i ) {
          const shape   p    = part_of( a, i );
          const ray_res h    = cast_ray( from, move, p );
          time               = h.status != cast_missed ? std::fmin( time, h.time ) : time;
          const axis_box own = box_of( p );
          wrong += !all_at_most( box.lower, own.lower ) || !all_at_most( own.upper, box.upper );
          for( uint32 j = 0; j < part_count( b.core ); ++j ) {
            const shape        q = part_of( b, j );
            const distance_res d = distance( p, q );
            deep                 = deep || d.status == gjk_deep;
            closest              = std::fmin( closest, d.distance );
            n += convex_contact( p, q, scratch ).status != contact_separated;
          }
        }
        const distance_res d = distance( a, b );
        wrong += ( d.status == gjk_deep ) != deep;
        wrong += !deep && std::fabs( d.distance - closest ) > 1e-9;
        wrong += n != t.count;
        wrong += ( r.status != cast_missed ) != ( time < 2 );
        wrong += r.status != cast_missed && r.time != time;
        met += time < 2;
        touched += n > 0;
        scratch.pop( scratch.pos() );
        arena.reset();
      }
      CHECK( wrong == 0 );
      CHECK( met > 50 );
      CHECK( touched > 50 );
    }

    TEST_CASE( "combined: two shapes against each pair of their parts" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 145 );
      uint32 wrong = 0, touched = 0, apart = 0, met = 0, near_by = 0, ahead = 0, several = 0;
      uint32 merged = 0, shallower = 0;
      for( uint32 pass = 0; pass < 1200; ++pass ) {
        const uint32 count[2] = { counts[pass % 5], counts[pass / 5 % 5] };
        shape        s[2];
        fp64         size[2];
        for( uint32 k = 0; k < 2; ++k ) {
          size[k] = std::cbrt( fp64( count[k] ) ) * 1.2;
          s[k] = pass % 3 == k ?
                   random_shape( rng, pass % ( shape_polygon_hull + 1 ), pass % 2 == 0, 1, arena ) :
                   random_combined( rng, count[k], size[k], arena, scratch );
        }
        const shape &a = s[0], &b = s[1];
        s[1].position = s[0].position + random_point( rng, 1 ) * ( size[0] + size[1] + 1 );
        const vec3 none( 0, 0, 0 );
        const vec3 move = ( a.position - b.position ) * 0.7, spin = random_point( rng, 0.5 );
        const shape_motion   goes = make_motion( b, move, spin );
        const shape_motion   back = make_motion( a, random_point( rng, 1 ), -spin );
        const contact_motion m    = { back.move, move, 0.1, 0.05, 0.3 };

        const distance_res             d = distance( a, b );
        const cast_res                 c = cast( a, back, b, goes );
        const col::slice<contact_res>  t = contact( a, b, scratch );
        const col::slice<contact_res>  l = contact( a, b, scratch, 0.01, none, &m );
        const col::slice<manifold_res> f =
          manifold( a, b, scratch, 0.01, none, {}, each_by_itself() );
        const col::slice<manifold_res> h =
          cap_manifold( a, b, scratch, 0.01, none, {}, each_cap_by_itself() );
        const col::slice<manifold_res> u         = manifold( a, b, scratch );
        fp64                           deep_each = 1, deep_all = 1; // the deepest point of either
        usize                          nt = 0, nl = 0, nf = 0, nh = 0; // the next of each
        fp64                           closest = 1e30, time = 2;
        bool                           deep = false, within = false, meets = false;
        uint32                         first[2] = { 0, 0 }; // the lowest pair that meets then
        const uint32                   na = part_count( a.core ), nb = part_count( b.core );
        for( uint32 i = 0; i < na; ++i ) {
          const shape  p  = part_of( a, i );
          shape_motion mp = back;
          mp.about        = a.position - p.position;
          for( uint32 j = 0; j < nb; ++j ) {
            const shape  q        = part_of( b, j );
            shape_motion mq       = goes;
            mq.about              = b.position - q.position;
            const distance_res dp = distance( p, q );
            deep                  = deep || dp.status == gjk_deep;
            closest               = std::fmin( closest, dp.distance );
            within                = within || gjk_within( p, q, 0.5 );
            meets                 = meets || gjk_intersect( p, q );
            const cast_res cp     = cast( p, mp, q, mq );
            if( cp.status != cast_missed && cp.time < time ) {
              time     = cp.time;
              first[0] = i;
              first[1] = j;
            }
            // the lists have the same, in this order
            const contact_res tp = convex_contact( p, q, scratch );
            if( tp.status != contact_separated ) {
              wrong += nt >= t.count || !same_contact( t.data[nt], tp, i, j );
              ++nt;
            }
            const contact_res lp   = convex_contact( p, q, scratch, 0.01, none, &m );
            const bool        told = nl < l.count && same_contact( l.data[nl], lp, i, j );
            nl += told;
            if( lp.status != contact_separated ) {
              wrong += !told;
            } else if( len( lp.normal ) > 0 ) {
              // by its normal alone; those that pass beside each other needn't be found
              const shape_motion ga = { back.move, none, 0 }, gb = { move, none, 0 };
              const bool         sure = cast( p, ga, q, gb ).status != cast_missed;
              wrong += sure && !told;
              ahead += sure;
            }
            const manifold_res fp = convex_manifold( p, q, scratch );
            if( fp.count > 0 ) {
              wrong += nf >= f.count || !same_manifold( f.data[nf], fp, i, j );
              ++nf;
            }
            const manifold_res hp = convex_cap_manifold( p, q, scratch );
            if( hp.count > 0 ) {
              wrong += nh >= h.count || !same_manifold( h.data[nh], hp, i, j );
              ++nh;
            }
          }
        }
        // put together: fewer, no two along one normal, and each point one of theirs
        wrong += ( u.count > 0 ) != ( f.count > 0 ) || u.count > f.count;
        for( usize i = 0; i < f.count; ++i ) {
          for( uint32 k = 0; k < f.data[i].count; ++k ) {
            deep_each = std::fmin( deep_each, f.data[i].points[k].distance );
          }
        }
        for( usize i = 0; i < u.count; ++i ) {
          const manifold_res &r = u.data[i];
          wrong += r.count == 0 || std::fabs( len( r.normal ) - 1 ) > 1e-9;
          for( uint32 k = 0; k < r.count; ++k ) {
            deep_all = std::fmin( deep_all, r.points[k].distance );
          }
        }
        shallower += deep_all > deep_each + 1e-9; // it was held by one along another normal
        merged += u.count < f.count;
        wrong += c.status != cast_missed && ( c.part_a != first[0] || c.part_b != first[1] );
        wrong += ( d.status == gjk_deep ) != deep;
        wrong += !deep && std::fabs( d.distance - closest ) > 1e-9;
        if( !deep ) { // the parts that it names are that far apart
          wrong += std::fabs(
                     distance( part_of( a, d.part_a ), part_of( b, d.part_b ) ).distance - closest
                   ) > 1e-9;
          wrong += len( d.point_a - d.point_b - d.normal * d.distance ) > 1e-9;
          near_by += closest < 0.5;
        }
        wrong += gjk_within( a, b, 0.5 ) != within;
        wrong += gjk_intersect( a, b ) != meets || intersect( a, b ) != meets;
        wrong += ( c.status != cast_missed ) != ( time < 2 );
        if( c.status == cast_touches ) {
          const shape at = shape_at( a, back, c.time ), to = shape_at( b, goes, c.time );
          wrong += distance( at, to ).distance > 1.1e-4;
        }
        if( c.status != cast_missed ) {
          // the parts it names are the first; where in the touch it stops depends on the last
          // digits
          const shape  p = part_of( a, c.part_a ), q = part_of( b, c.part_b );
          shape_motion mp = back, mq = goes;
          mp.about = a.position - p.position;
          mq.about = b.position - q.position;
          wrong += cast( p, mp, q, mq ).time > time + 1e-9;
        }
        met += c.status == cast_touches;
        wrong += nt != t.count || nl != l.count || nf != f.count || nh != h.count;
        touched += t.count > 0;
        several += t.count > 1;
        apart += t.count == 0;
        // the other way round
        const distance_res o = distance( b, a );
        wrong += !deep && std::fabs( o.distance - d.distance ) > 1e-9;
        scratch.pop( scratch.pos() );
        arena.reset();
      }
      CHECK( wrong == 0 );
      CHECK( merged > 10 );
      CHECK( shallower < 5 );
      CHECK( several > 50 );
      CHECK( touched > 100 );
      CHECK( apart > 100 );
      CHECK( met > 50 );
      CHECK( near_by > 20 );
      CHECK( ahead > 50 );
    }

    TEST_CASE( "combined: a shape like any other" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 146 );
      const shape        c = random_combined( rng, 40, 3, arena, scratch );
      const shape        b = make_box( vec3( 1, 2, 3 ), quat::identity(), vec3( 1 ) );
      CHECK( is_combined( c.core ) );
      CHECK( !is_combined( b.core ) );
      CHECK( part_count( c.core ) == 40 );
      CHECK( part_count( b.core ) == 1 );
      CHECK( part_of( b, 0 ).position == b.position );
      const combined_shape &of = combined_of( c.core );
      CHECK( bound_of( c.core ) == of.bound );
      CHECK( shape_volume( c ) == of.mass.volume );
      CHECK( shape_mass_properties( c, scratch ).volume == of.mass.volume );
      CHECK( shape_mass_estimate( c, scratch ).inertia( 1, 1 ) == of.mass.inertia( 1, 1 ) );
      uint32 wrong = 0;
      for( uint32 k = 0; k < 200; ++k ) {
        const vec3 d    = random_point( rng, 1 );
        fp64       most = -1e30;
        for( uint32 i = 0; i < 40; ++i ) {
          most = std::fmax( most, dot( support( part_of( c, i ), d ), d ) );
        }
        wrong += std::fabs( dot( support( c, d ), d ) - most ) > 1e-12;
        wrong += len( support( c, d ) - c.position ) > of.bound;
        const vec3          at      = c.position + random_point( rng, 6 );
        const surface_point p       = nearest_surface( at, c );
        fp64                closest = 1e30;
        for( uint32 i = 0; i < 40; ++i ) {
          closest = std::fmin( closest, nearest_surface( at, part_of( c, i ) ).distance );
        }
        wrong += std::fabs( p.distance - closest ) > 1e-9;
      }
      CHECK( wrong == 0 );
      // what takes convex shapes stops
      CHECK_THROWS_AS( convex_contact( b, c, scratch ), styx_test_mem_fail );
      CHECK_THROWS_AS( gjk_epa_contact( c, b, scratch ), styx_test_mem_fail );
      CHECK_THROWS_AS( convex_manifold( b, c, scratch ), styx_test_mem_fail );
      CHECK_THROWS_AS( convex_cap_manifold( c, b, scratch ), styx_test_mem_fail );
      CHECK_THROWS_AS( mpr_intersect( c, b ), styx_test_mem_fail );
      CHECK_THROWS_AS( mpr_penetration( b, c ), styx_test_mem_fail );
      CHECK_THROWS_AS( make_debug_mesh( c.core, 0.1, arena, scratch ), styx_test_mem_fail );
      CHECK_THROWS_AS( make_combined( &c, 1, arena, scratch ), styx_test_mem_fail );
      const shape_halves h =
        split_shape( c, hull_plane{ vec3( 0, 1, 0 ), c.position.y }, arena, scratch );
      CHECK( !h.cut );
      // as bytes: a number for what it is of
      const named_hull    known{ 9, c.core };
      const hulls_by_data by_data = sort_by_data( { &known, 1 }, arena );
      const hulls_by_name by_name = sort_by_name( { &known, 1 }, arena );
      uint8               bytes[52];
      mem::byte_stream    s = mem::write_stream( bytes, sizeof bytes );
      CHECK( write_core( s, c.core, by_data ) );
      s                     = mem::read_stream( bytes, s.at );
      const read_core_res r = read_core( s, by_name );
      CHECK( r.status == read_core_ok );
      CHECK( &combined_of( r.core ) == &of );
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
