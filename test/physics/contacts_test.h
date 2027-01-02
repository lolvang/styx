#pragma once
#include <cmath>
#include <cstring>

#include "../memory/region_helpers.h" // free_address, k_region, memory_dump

namespace styx {
  namespace physics_test {
    // How far apart two bodies' boxes along the axes are along the axis where they are furthest.
    inline fp64 box_gap( const body &a, const body &b ) {
      const vec3  axis[3] = { vec3( 1, 0, 0 ), vec3( 0, 1, 0 ), vec3( 0, 0, 1 ) };
      const shape sa = shape_of( a ), sb = shape_of( b );
      fp64        most = -1e300;
      for( uint32 k = 0; k < 3; ++k ) {
        const vec3 u = axis[k];
        most         = std::fmax( most, dot( support( sb, -u ), u ) - dot( support( sa, u ), u ) );
        most         = std::fmax( most, dot( support( sa, -u ), u ) - dot( support( sb, u ), u ) );
      }
      return most;
    }

    // The search as it is documented, one pair at a time.
    inline uint32 pairs_one_by_one( const world &w, fp64 reach, body_pair *out ) {
      uint32 count = 0;
      for( uint32 a = 0; a < w.body_count; ++a ) {
        for( uint32 b = a + 1; b < w.body_count; ++b ) {
          const body &ba = w.bodies[a], &bb = w.bodies[b];
          const vec3  d    = ba.position - bb.position;
          const fp64  most = ba.bound + bb.bound + reach;
          if(
            ba.used && bb.used && ( ba.inverse_mass != 0 || bb.inverse_mass != 0 ) &&
            ( ba.group == 0 || ba.group != bb.group ) &&
            !w.joined.contains( styx::helpers::pair_key( a, b ) ) && dot( d, d ) <= most * most &&
            box_gap( ba, bb ) <= reach
          ) {
            out[count++] = body_pair{ a, b };
          }
        }
      }
      return count;
    }

    // Bodies of every sort, on a grid with whole bounds so that many pairs are exactly as far
    // apart as they reach, against the search one by one, for every number of lanes left over.
    TEST_CASE( "physics_pairs_match_one_by_one" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 28 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      contact_arenas     contacts;
      split_mix::Rng64   rng( 5 );
      body_pair         *expected = memory.push_array<body_pair>( 70 * 70 );
      uint32             wrong = 0, found = 0, touching = 0;
      for( uint32 bodies = 0; bodies < 70; ++bodies ) {
        world w = make_world( bodies, 20, memory, contacts.a, contacts.b, contacts.resting );
        for( uint32 i = 0; i < bodies; ++i ) {
          const fp64 x = fp64( rng.next() % 9 ), y = fp64( rng.next() % 9 );
          const vec3 at( x, y, fp64( rng.next() % 9 ) );
          const fp64 density = rng.next() % 3 == 0 ? 0 : 1;
          body &b  = *find_body( w, add_body( w, geo::make_sphere( at, 1 ), density, scratch ) );
          b.bound  = fp64( rng.next() % 3 );
          b.group  = uint32( rng.next() % 4 );
          b.asleep = density > 0 && rng.next() % 4 == 0;
          if( b.asleep ) {
            b.inverse_mass = 0;
          }
        }
        for( uint32 i = 0; i < bodies / 4; ++i ) {
          const uint32 a = uint32( rng.next() % bodies ), b = uint32( rng.next() % bodies );
          add_ball( w, id_of_body( w, a ), id_of_body( w, b ), vec3( 0, 0, 0 ) );
        }
        for( uint32 i = 0; i < bodies / 8; ++i ) {
          remove_body( w, id_of_body( w, uint32( rng.next() % bodies ) ) );
        }
        for( uint32 reach = 0; reach < 2; ++reach ) {
          const usize                 mark  = scratch.pos();
          const col::slice<body_pair> pairs = find_pairs( w, reach, 0, scratch );
          const uint32                count = pairs_one_by_one( w, reach, expected );
          wrong += pairs.count != count ? 1 : 0;
          for( uint32 i = 0; i < count && i < pairs.count; ++i ) {
            const body_pair p = pairs[i], e = expected[i];
            wrong += p.a != e.a || p.b != e.b ? 1 : 0;
            const vec3 d    = w.bodies[e.a].position - w.bodies[e.b].position;
            const fp64 most = w.bodies[e.a].bound + w.bodies[e.b].bound + reach;
            touching += dot( d, d ) == most * most ? 1 : 0;
          }
          found += count;
          // the bodies' arrays, padded, and the list
          wrong += scratch.pos() - mark > 85 * usize( bodies ) + 8 * usize( count ) + 300 ? 1 : 0;
          scratch.pop( scratch.pos() - mark );
        }
      }
      CHECK( wrong == 0 );
      CHECK( found > 1000 );
      CHECK( touching > 100 );
    }

    inline void search( world &w, const contact_options &o, mem::arena_ref scratch ) {
      const usize mark = scratch.pos();
      find_contacts( w, find_pairs( w, o.reach, 0, scratch ), o, 0, scratch );
      scratch.pop( scratch.pos() - mark );
    }

    // A box over the ground: four points, a little in from the corners by the margin, from the
    // reach less the margin down.
    TEST_CASE( "physics_contact_points" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      contact_arenas     contacts;
      for( uint32 kind = 0; kind < 2; ++kind ) {
        contact_options o;
        o.kind       = kind == 0 ? manifold_kind_face : manifold_kind_cap;
        world      w = make_world( 2, 0, memory, contacts.a, contacts.b, contacts.resting );
        const vec3 half( 0.5, 0.25, 0.75 );
        add_body(
          w, geo::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 5, 1, 5 ) ), 0, scratch
        );
        body &b = *find_body(
          w, add_body( w, geo::make_box( vec3( 0, 0.25, 0 ), quat::identity(), half ), 1, scratch )
        );
        const fp64 gaps[5] = { -0.01, 0.001, 0.0099, 0.0101, 0.021 };
        for( uint32 g = 0; g < 5; ++g ) {
          CAPTURE( kind, gaps[g] );
          b.position = vec3( 0.3, 0.25 + gaps[g], 0.1 );
          search( w, o, scratch );
          CHECK( w.contacts.reach == o.reach );
          if( gaps[g] > o.reach - contact_margin ) {
            CHECK( w.contacts.count == 0 );
            continue;
          }
          REQUIRE( w.contacts.count == 1 );
          const contact_pair c = contact_at( w.contacts, 0 );
          CHECK( c.key.a == 0 );
          CHECK( c.key.b == 1 );
          CHECK( len( c.m.normal - vec3( 0, -1, 0 ) ) < 1e-9 );
          CHECK( len( c.anchors.normal_b - vec3( 0, -1, 0 ) ) < 1e-9 );
          REQUIRE( c.key.count == 4 );
          for( uint32 k = 0; k < 4; ++k ) {
            const geo::manifold_point &p = c.m.points[k];
            CHECK( std::fabs( p.distance - gaps[g] ) < 1e-9 );
            CHECK( std::fabs( p.point_a.y ) < 1e-9 );
            CHECK( std::fabs( p.point_b.y - gaps[g] ) < 1e-9 );
            CHECK( len( c.anchors.local_a[k] - ( p.point_a - vec3( 0, -1, 0 ) ) ) < 1e-12 );
            CHECK( len( c.anchors.local_b[k] - ( p.point_b - b.position ) ) < 1e-12 );
            CHECK( std::fabs( c.anchors.local_b[k].x ) <= half.x );
            CHECK( std::fabs( c.anchors.local_b[k].x ) > half.x - 0.0051 );
            CHECK( std::fabs( c.anchors.local_b[k].z ) <= half.z );
            CHECK( std::fabs( c.anchors.local_b[k].z ) > half.z - 0.0051 );
          }
        }

        // leaning on an edge: the other one's points are there until they pass the reach
        const fp64 leans[2] = { 0.017, 0.023 };
        for( uint32 l = 0; l < 2; ++l ) {
          CAPTURE( kind, leans[l] );
          const fp64 angle = leans[l] / ( 2 * half.x );
          b.position       = vec3( 0, half.y * std::cos( angle ) + half.x * std::sin( angle ), 0 );
          b.rotation       = quat::rotation_z( angle );
          search( w, o, scratch );
          REQUIRE( w.contacts.count == 1 );
          fp64 most = 0;
          for( uint32 n = 0; n < w.contacts.keys[0].count; ++n ) {
            most = std::fmax( most, w.contacts.manifolds[0].points[n].distance );
          }
          CHECK( most <= o.reach );
          CHECK( ( leans[l] > o.reach || most > 0.015 ) );
        }
      }
    }

    // The cast that looks for a coming contact: pairs that it rules out never overlap by more than
    // the margin on their way, however round shapes spin.
    TEST_CASE( "physics_contacts_cast" ) {
      mem::growing_arena    scratch( 1 << 16, 1 << 16, 1 << 26 );
      split_mix::Rng64      rng( 17 );
      const contact_options o;
      const fp64            ahead   = 1.0 / 60;
      fp64                  deepest = 0;
      uint32                out = 0, in = 0;
      for( uint32 i = 0; i < 4000; ++i ) {
        body b[2];
        for( uint32 k = 0; k < 2; ++k ) {
          const vec3   at       = k == 0 ? vec3( 0, 0, 0 ) : 1.6 * random_vec3( rng );
          const quat   q        = random_turn( rng );
          const uint32 kind     = uint32( rng.next() % 5 );
          const shape  s        = kind == 0 ? geo::make_sphere( at, 0.4 ) :
                                  kind == 1 ? geo::make_segment( at, q, 0.4, 0.15 ) :
                                  kind == 2 ? geo::make_cylinder( at, q, 0.1, 0.5 ) :
                                  kind == 3 ? geo::make_box( at, q, vec3( 0.5, 0.2, 0.3 ), 0.05 ) :
                                              geo::make_frustum( at, q, 0.6, 0.4, 0.1 );
          b[k]                  = body();
          b[k].inverse_mass     = 1;
          b[k].position         = s.position;
          b[k].rotation         = s.rotation;
          b[k].core             = s.core;
          b[k].bound            = geometric::bound_of( s.core );
          b[k].velocity         = 20 * random_vec3( rng );
          b[k].angular_velocity = 25 * random_vec3( rng );
        }
        const geo::distance_res d = geo::distance( shape_of( b[0] ), shape_of( b[1] ) );
        if( d.distance <= o.reach - contact_margin ) {
          continue;
        }
        geo::cast_options how;
        how.touch             = 0.1 * ( o.reach - contact_margin );
        how.overlap           = contact_margin;
        const geo::cast_res c = geo::cast(
          shape_of( b[0] ), ph::path_of( b[0], 0, ahead ), shape_of( b[1] ),
          ph::path_of( b[1], 0, ahead ), how
        );
        if( c.status != geo::cast_missed ) {
          ++in;
          continue;
        }
        ++out;
        for( uint32 k = 1; k <= 8; ++k ) {
          const shape            sa = shape_of( ph::body_after( b[0], ahead * k / 8 ) );
          const shape            sb = shape_of( ph::body_after( b[1], ahead * k / 8 ) );
          const geo::contact_res at = geo::convex_contact( sa, sb, scratch, 0 );
          deepest                   = std::fmax( deepest, -at.distance );
        }
      }
      CHECK( deepest <= contact_margin + 1e-6 );
      CHECK( out > 300 );
      CHECK( in > 100 );
    }

    // A fast ball meets a wall wherever its steps end: also where one ends with the ball hardly in
    // the wall any more, about to leave it at the back.
    TEST_CASE( "physics_contacts_look_ahead_out_the_back" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      contact_arenas     contacts;
      const fp64         ahead = 1.0 / 60;
      const contact_options o;
      world w = make_world( 2, 0, memory, contacts.a, contacts.b, contacts.resting );
      add_body( w, geo::make_box( vec3( 0 ), quat::identity(), vec3( 0.2, 1, 1 ) ), 0, scratch );
      body &b    = *find_body( w, add_body( w, geo::make_sphere( vec3( 0 ), 0.12 ), 1, scratch ) );
      b.position = vec3( -0.5, 0.1, 0.2 );
      usize missed = 0;
      for( uint32 i = 0; i <= 200; ++i ) { // it ends from 60 mm in at the back to 40 mm out
        const fp64 end   = 0.26 + 0.0005 * i;
        b.velocity       = vec3( ( end - b.position.x ) / ahead, 0, 0 );
        const usize mark = scratch.pos();
        find_contacts( w, find_pairs( w, o.reach, ahead, scratch ), o, ahead, scratch );
        missed += w.contacts.count == 1 ? 0 : 1;
        scratch.pop( scratch.pos() - mark );
      }
      CHECK( missed == 0 );
    }

    // A contact that is to come: the points are those that will touch, on both bodies where they
    // are now. A body that passes by gets none, nor one that hardly gets into the other.
    TEST_CASE( "physics_contacts_look_ahead" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      contact_arenas     contacts;
      const fp64         ahead = 1.0 / 60;
      const contact_options o;
      world w = make_world( 2, 0, memory, contacts.a, contacts.b, contacts.resting );
      add_body( w, geo::make_box( vec3( 0 ), quat::identity(), vec3( 0.02, 1, 1 ) ), 0, scratch );
      body &b = *find_body( w, add_body( w, geo::make_sphere( vec3( 0 ), 0.2 ), 1, scratch ) );
      struct flight {
        vec3 from, by; // where from and how far in the time looked ahead
        bool meets;
      };
      const flight flights[7] = {
        { vec3( -0.72, 0, 0 ), vec3( 1.5, 0.5, 0 ), true },   // right through
        { vec3( -0.72, 0, 0 ), vec3( 0.49, 0, 0 ), false },   // stops short
        { vec3( -0.72, 0, 0 ), vec3( 0.505, 0, 0 ), false },  // 5 mm in
        { vec3( -0.72, 0, 0 ), vec3( 0.53, 0, 0 ), true },    // 30 mm in
        { vec3( -0.72, 1.25, 0 ), vec3( 1.5, 0, 0 ), false }, // over the top
        { vec3( -0.72, 1.1, 0 ), vec3( 1.5, 0, 0 ), true },   // against the edge
        { vec3( -0.72, 0, 0 ), vec3( -1.5, 0, 0 ), false },   // away
      };
      for( uint32 i = 0; i < 7; ++i ) {
        CAPTURE( i );
        b.position       = flights[i].from;
        b.velocity       = flights[i].by / ahead;
        const usize mark = scratch.pos();
        find_contacts( w, find_pairs( w, o.reach, ahead, scratch ), o, ahead, scratch );
        CHECK( ( w.contacts.count == 1 ) == flights[i].meets );
        find_contacts( w, find_pairs( w, o.reach, 0, scratch ), o, 0, scratch );
        CHECK( w.contacts.count == 0 );
        scratch.pop( scratch.pos() - mark );
      }
      b.position = flights[0].from;
      b.velocity = flights[0].by / ahead;
      find_contacts( w, find_pairs( w, o.reach, ahead, scratch ), o, ahead, scratch );
      REQUIRE( w.contacts.count == 1 );
      REQUIRE( w.contacts.keys[0].count == 1 );
      const contact_manifold    &m = w.contacts.manifolds[0];
      const geo::manifold_point &p = m.points[0];
      CHECK( len( m.normal - vec3( 1, 0, 0 ) ) < 1e-6 );
      CHECK( std::fabs( p.distance - 0.5 ) < 1e-6 );
      CHECK( len( p.point_b - vec3( -0.52, 0, 0 ) ) < 1e-6 );
      // where it is when it comes within the reach
      CHECK( std::fabs( p.point_a.x + 0.02 ) < 1e-6 );
      CHECK( std::fabs( p.point_a.y - 0.5 / 3 ) < 0.004 );
    }

    // Two bodies that move together get a contact when one would run into the other if that was
    // stopped, with the distance they have and nothing left for the next search to reuse.
    TEST_CASE( "physics_contacts_of_what_may_stop" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      contact_arenas     contacts;
      const fp64         ahead = 1.0 / 60;
      const contact_options o;
      world       w   = make_world( 2, 0, memory, contacts.a, contacts.b, contacts.resting );
      const shape box = geo::make_box( vec3( 0 ), quat::identity(), vec3( 0.5 ) );
      body       &a   = *find_body( w, add_body( w, box, 1, scratch ) );
      body       &b   = *find_body( w, add_body( w, box, 1, scratch ) );
      struct flight {
        vec3 from, a, b; // where b is from a, and how far each goes in the time looked ahead
        bool meets;
      };
      const vec3   down( 0, -0.04, 0 ), none( 0, 0, 0 );
      const flight flights[7] = {
        { vec3( 0, 1.03, 0 ), down, down, true },               // b lands on a
        { vec3( 0, -1.03, 0 ), down, down, true },              // and the other way round
        { vec3( 0, 1.06, 0 ), down, down, false },              // too far above
        { vec3( 1.03, 0, 0 ), down, down, false },              // side by side
        { vec3( 0, 1.03, 0 ), down, none, false },              // a falls away
        { vec3( 0, 1.03, 0 ), none, none, false },              // both still
        { vec3( 0, 1.03, 0 ), vec3( 0.04, 0, 0 ), down, true }, // meets as it moves
      };
      for( uint32 i = 0; i < 7; ++i ) {
        CAPTURE( i );
        b.position       = a.position + flights[i].from;
        a.velocity       = flights[i].a / ahead;
        b.velocity       = flights[i].b / ahead;
        const usize mark = scratch.pos();
        find_contacts( w, find_pairs( w, o.reach, ahead, scratch ), o, ahead, scratch );
        CHECK( ( w.contacts.count == 1 ) == flights[i].meets );
        for( uint32 k = 0; i < 2 && w.contacts.count == 1 && k < 4; ++k ) {
          REQUIRE( w.contacts.keys[0].count == 4 );
          CHECK( std::fabs( w.contacts.manifolds[0].points[k].distance - 0.03 ) < 1e-9 );
          CHECK( w.contacts.histories[0].count == 0 );
        }
        scratch.pop( scratch.pos() - mark );
      }
    }

    // A contact takes over the impulses of the one before it, point by point, while its points
    // stay, slide or roll; not from a body that is gone, whose slot another one took.
    TEST_CASE( "physics_contacts_continue" ) {
      mem::growing_arena    memory( 1 << 16, 1 << 16, 1 << 26 );
      mem::growing_arena    scratch( 1 << 16, 1 << 16, 1 << 26 );
      contact_arenas        contacts;
      const contact_options o;
      world            w = make_world( 3, 0, memory, contacts.a, contacts.b, contacts.resting );
      const geo::shape box =
        geo::make_box( vec3( 0, 0.5, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) );
      add_body(
        w, geo::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 50, 1, 50 ) ), 0, scratch
      );
      const body_id first = add_body( w, box, 1, scratch );
      const body_id ball  = add_body( w, geo::make_sphere( vec3( 9, 1, 0 ), 1 ), 1, scratch );
      search( w, o, scratch );
      REQUIRE( w.contacts.count == 2 );
      CHECK( w.last_contacts.count == 0 );
      CHECK( w.contacts.keys[0].from == no_contact );
      CHECK( w.contacts.keys[0].from_point[0] == no_point );
      CHECK( w.contacts.impulses[0].normal[0] == 0 );

      // the box slides and the ball rolls, further than a slop each step
      for( uint32 step = 0; step < 5; ++step ) {
        for( uint32 i = 0; i < 2; ++i ) {
          contact_impulse &m = w.contacts.impulses[i];
          for( uint32 k = 0; k < w.contacts.keys[i].count; ++k ) {
            m.normal[k]                  = step * 100 + i * 10 + k + 1;
            w.contacts.blows[i].given[k] = 5;
          }
          m.friction = vec3( 1, 2, 3 + step );
          m.twist    = 4 + step;
          m.rolling  = vec3( 5, 6, 7 + step );
        }
        find_body( w, first )->position.x += 0.02;
        body &b = *find_body( w, ball );
        b.position.x += 0.1;
        b.rotation = quat::rotation_z( -0.1 ) * b.rotation;
        search( w, o, scratch );
        REQUIRE( w.contacts.count == 2 );
        for( uint32 i = 0; i < 2; ++i ) {
          const contact_key     &c    = w.contacts.keys[i];
          const contact_impulse &gave = w.contacts.impulses[i], &old = w.last_contacts.impulses[i];
          CHECK( c.from == i );
          CHECK( c.count == ( i == 0 ? 4u : 1u ) );
          uint32 taken = 0;
          for( uint32 k = 0; k < c.count; ++k ) {
            REQUIRE( c.from_point[k] < w.last_contacts.keys[i].count );
            CHECK( gave.normal[k] == old.normal[c.from_point[k]] );
            CHECK( gave.normal[k] > 0 );
            CHECK( w.contacts.blows[i].given[k] == 0 );
            taken |= 1u << c.from_point[k];
          }
          CHECK( taken == ( 1u << c.count ) - 1 ); // each old point once
          CHECK( gave.friction.z == 3 + step );
          CHECK( gave.twist == 4 + step );
          CHECK( gave.rolling.z == 7 + step );
        }
      }

      // another body in the slot, at the same place
      const geo::shape there = shape_of( *find_body( w, first ) );
      remove_body( w, first );
      const body_id second = add_body( w, there, 1, scratch );
      REQUIRE( second.slot == first.slot );
      search( w, o, scratch );
      REQUIRE( w.contacts.count == 2 );
      CHECK( w.contacts.keys[0].from == no_contact );
      CHECK( w.contacts.impulses[0].normal[0] == 0 );
      CHECK( w.contacts.impulses[0].twist == 0 );
      CHECK( w.contacts.keys[1].from == 1 );
      CHECK( w.contacts.impulses[1].normal[0] > 0 );

      // nothing left of a contact that ended a search ago
      find_body( w, second )->position.y += 1;
      search( w, o, scratch );
      CHECK( w.contacts.count == 1 );
      find_body( w, second )->position.y -= 1;
      search( w, o, scratch );
      REQUIRE( w.contacts.count == 2 );
      CHECK( w.contacts.keys[0].from == no_contact );
      CHECK( w.contacts.keys[1].from == 0 );
    }

    // Shapes of every kind in a heap, shaken: the contacts are those of the pairs alone, in order,
    // each finds the one before it, and the arenas hold them and nothing more.
    inline void fill_heap( world &w, const shape_kinds &k, uint32 n, mem::arena_ref scratch ) {
      split_mix::Rng64 rng( 21 );
      for( uint32 i = 0; i < n; ++i ) {
        shape s    = k.s[i % kind_count];
        s.position = random_vec3( rng ) * 1.5;
        s.rotation = random_turn( rng );
        add_body( w, s, i % 5 == 0 ? 0 : 1, scratch );
      }
    }
    inline void shake( world &w, split_mix::Rng64 &rng ) {
      for( uint32 i = 0; i < w.body_count; ++i ) {
        body &b    = w.bodies[i];
        b.position = b.position + random_vec3( rng ) * 0.05;
        b.rotation = norm( quat( random_vec3( rng ) * 0.02, 1 ) * b.rotation );
      }
    }
    // Whether the contacts are the same, to the bit.
    inline bool alike( const contact_pair &p, const contact_pair &q ) {
      bool same = p.key.a == q.key.a && p.key.b == q.key.b && p.key.from == q.key.from &&
                  p.key.count == q.key.count && len( p.m.normal - q.m.normal ) == 0;
      for( uint32 k = 0; same && k < p.key.count; ++k ) {
        same = p.key.from_point[k] == q.key.from_point[k] &&
               p.m.points[k].distance == q.m.points[k].distance &&
               p.impulse.normal[k] == q.impulse.normal[k] &&
               len( p.anchors.local_a[k] - q.anchors.local_a[k] ) == 0 &&
               len( p.anchors.local_b[k] - q.anchors.local_b[k] ) == 0;
      }
      return same;
    }
    inline bool same_contacts( const contact_set &a, const contact_set &b ) {
      bool same = a.count == b.count;
      for( uint32 i = 0; same && i < a.count; ++i ) {
        same = alike( contact_at( a, i ), contact_at( b, i ) );
      }
      return same;
    }

    TEST_CASE( "physics_contacts_of_a_heap" ) {
      mem::growing_arena    memory( 1 << 16, 1 << 16, 1 << 26 );
      mem::growing_arena    scratch( 1 << 16, 1 << 16, 1 << 26 );
      contact_arenas        contacts;
      const contact_options o;
      split_mix::Rng64      rng( 4 );
      const shape_kinds     k = every_kind( 0.05, memory, scratch );
      world w = make_world( 40, 0, memory, contacts.a, contacts.b, contacts.resting );
      fill_heap( w, k, 40, scratch );
      uint32 wrong = 0, continued = 0;
      for( uint32 step = 0; step < 3; ++step ) {
        const usize mark = scratch.pos();
        search( w, o, scratch );
        wrong += scratch.pos() != mark ? 1 : 0;
        const contact_set &cs = w.contacts, &old = w.last_contacts;
        CHECK( cs.count > 40 );
        CHECK( cs.arena.pos() == cs.bytes );
        CHECK( old.arena.pos() == old.bytes );
        CHECK( cs.room >= cs.count );
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_key &c = cs.keys[i];
          wrong +=
            i > 0 && !ph::comes_before( cs.keys[i - 1], ph::body_parts{ c.a, c.b, 0, 0 } ) ? 1 : 0;
          uint32 before = no_contact;
          for( uint32 j = 0; j < old.count; ++j ) {
            if( old.keys[j].a == c.a && old.keys[j].b == c.b ) {
              before = j;
            }
          }
          wrong += c.from != before ? 1 : 0;
          continued += before != no_contact ? 1 : 0;
        }
        // every pair near enough, tried without the bounds' help
        uint32 next = 0;
        for( uint32 a = 0; a < w.body_count; ++a ) {
          for( uint32 b = a + 1; b < w.body_count; ++b ) {
            if( is_static( w.bodies[a] ) && is_static( w.bodies[b] ) ) {
              continue;
            }
            const ph::pair_search s      = { &w, nullptr, &o, 0 };
            const uint32          from   = ph::first_not_before( old, 0, { a, b, 0, 0 } );
            const usize           before = scratch.pos();
            const usize           have   = ph::search_pair( s, { a, b }, from, scratch ).count;
            scratch.pop( scratch.pos() - before );
            if( have > 0 ) {
              wrong += next >= cs.count || cs.keys[next].a != a || cs.keys[next].b != b ? 1 : 0;
              ++next;
            }
          }
        }
        wrong += next != cs.count ? 1 : 0;
        shake( w, rng );
      }
      CHECK( wrong == 0 );
      CHECK( continued > 50 );
    }

    // A contact is copied without the places that hold no point: all else is there, and the
    // history's points also where it has more than the contact.
    TEST_CASE( "physics_contacts_copy" ) {
      contact_pair from, to;
      std::memset( static_cast<void *>( &from ), 0, sizeof( from ) );
      std::memset( static_cast<void *>( &to ), 0, sizeof( to ) );
      fp64       n    = 0;
      const auto next = [&n]() {
        n += 1;
        return vec3( n, n + 0.25, n + 0.5 );
      };
      from.key.a      = 3;
      from.key.b      = 5;
      from.key.from   = 7;
      from.key.count  = 2;
      from.m.normal   = next();
      from.h.count    = 4;
      from.h.normal_b = next();
      for( uint32 k = 0; k < geo::manifold_point_room; ++k ) {
        from.m.points[k]        = { next(), next(), n };
        from.h.point_a[k]       = next();
        from.h.point_b[k]       = next();
        from.anchors.local_a[k] = next();
        from.anchors.local_b[k] = next();
      }
      from.h.found_offset    = next();
      from.h.found_turn      = quat( 0.5, -0.5, 0.5, 0.5 );
      from.h.still_frames    = 9;
      from.h.refine_depth[0] = 1;
      from.h.refine_depth[1] = 2;
      from.h.refine_rising   = true;
      from.anchors.normal_b  = next();
      from.impulse.twist     = 11;
      from.blow.given[1]     = 12;
      from.sleep.force       = 13;
      ph::copy_contact( ph::parts_of( to ), ph::parts_of( from ) );
      for( uint32 k = 0; k < geo::manifold_point_room; ++k ) { // what isn't there is not copied
        if( k >= from.key.count ) {
          CHECK( to.m.points[k].distance == 0 );
          from.m.points[k]        = { vec3( 0, 0, 0 ), vec3( 0, 0, 0 ), 0 };
          from.anchors.local_a[k] = from.anchors.local_b[k] = vec3( 0, 0, 0 );
        }
        if( k >= from.h.count ) {
          from.h.point_a[k] = from.h.point_b[k] = vec3( 0, 0, 0 );
        }
        CHECK( len( to.m.points[k].point_a - from.m.points[k].point_a ) == 0 );
        CHECK( len( to.m.points[k].point_b - from.m.points[k].point_b ) == 0 );
        CHECK( to.m.points[k].distance == from.m.points[k].distance );
        CHECK( len( to.h.point_a[k] - from.h.point_a[k] ) == 0 );
        CHECK( len( to.h.point_b[k] - from.h.point_b[k] ) == 0 );
        CHECK( len( to.anchors.local_a[k] - from.anchors.local_a[k] ) == 0 );
        CHECK( len( to.anchors.local_b[k] - from.anchors.local_b[k] ) == 0 );
      }
      CHECK( std::memcmp( &to.key, &from.key, sizeof( to.key ) ) == 0 );
      CHECK( len( to.m.normal - from.m.normal ) == 0 );
      CHECK( len( to.anchors.normal_b - from.anchors.normal_b ) == 0 );
      CHECK( to.h.count == 4 );
      CHECK( len( to.h.normal_b - from.h.normal_b ) == 0 );
      CHECK( len( to.h.found_offset - from.h.found_offset ) == 0 );
      CHECK( dot( to.h.found_turn, from.h.found_turn ) == 1 );
      CHECK( to.h.still_frames == 9 );
      CHECK( to.h.refine_depth[0] == 1 );
      CHECK( to.h.refine_depth[1] == 2 );
      CHECK( to.h.refine_rising );
      CHECK( to.impulse.twist == 11 );
      CHECK( to.blow.given[1] == 12 );
      CHECK( to.sleep.force == 13 );
    }

    // A world dumped between two searches goes on as if nothing had happened.
    TEST_CASE( "physics_contacts_dump_and_restore" ) {
      using namespace region_test;
      typed_growing_arena<char> buffer( 1 << 20, 1 << 20, usize( 1 ) << 30 );
      mem::growing_arena        scratch( 1 << 16, 1 << 16, 1 << 26 );
      mem::growing_arena        memory( 1 << 16, 1 << 16, 1 << 26 );
      contact_arenas            contacts;
      const region_layout       layout  = { physics::layout_fingerprint(), 1 };
      char *const               address = free_address( k_region );
      memory_dump               d       = { nullptr, 0, usize( 64 ) << 20, 0, SIZE_MAX };
      const contact_options     o;
      d.bytes                 = buffer.push_array( d.cap );
      const shape_kinds outer = every_kind( 0.05, memory, scratch );
      world kept = make_world( 26, 0, memory, contacts.a, contacts.b, contacts.resting );
      fill_heap( kept, outer, 26, scratch );
      split_mix::Rng64 rng( 8 );
      {
        region            r( place_at{ address }, k_region, 4 );
        arena_ref         inside = r.add_arena( 1 << 16, 1 << 16, 8 << 20 );
        arena_ref         at_a   = r.add_arena( 1 << 16, 1 << 16, 4 << 20 );
        arena_ref         at_b   = r.add_arena( 1 << 16, 1 << 16, 4 << 20 );
        arena_ref         at_c   = r.add_arena( 1 << 16, 1 << 16, 4 << 20 );
        const shape_kinds k      = every_kind( 0.05, inside, scratch );
        void             *place  = inside.push_bytes( sizeof( world ), alignof( world ) );
        world            *w = new( place ) world( make_world( 26, 0, inside, at_a, at_b, at_c ) );
        r.set_root( 0, w );
        fill_heap( *w, k, 26, scratch );
        for( uint32 step = 0; step < 3; ++step ) {
          split_mix::Rng64 same = rng;
          shake( kept, rng );
          shake( *w, same );
          search( kept, o, scratch );
          search( *w, o, scratch );
          for( uint32 i = 0; i < kept.contacts.count; ++i ) {
            kept.contacts.impulses[i].normal[0] = i + 1;
            w->contacts.impulses[i].normal[0]   = i + 1;
          }
        }
        REQUIRE( same_contacts( kept.contacts, w->contacts ) );
        REQUIRE( r.dump( write_memory, &d, layout ) );
      }
      restored_region back = region::restore( read_memory, &d, layout );
      REQUIRE( back.status == region_restored );
      world &w = *static_cast<world *>( back.r.root( 0 ) );
      CHECK( same_contacts( kept.contacts, w.contacts ) );
      for( uint32 step = 0; step < 3; ++step ) {
        split_mix::Rng64 same = rng;
        shake( kept, rng );
        shake( w, same );
        search( kept, o, scratch );
        search( w, o, scratch );
        CHECK( kept.contacts.count > 20 );
        CHECK( same_contacts( kept.contacts, w.contacts ) );
      }
    }
  } // namespace physics_test
} // namespace styx
