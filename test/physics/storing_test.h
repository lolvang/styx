#pragma once
#include <cmath>
#include <cstring>

namespace styx {
  namespace physics_test {
    // A world that parts are taken out of and put into, with both solvers' memory and a hull.
    struct storing_scene : avbd_scene {
      mem::growing_arena    bytes;
      const geo::hull_data *rock;
      geo::named_hull       names[1];

      explicit storing_scene( uint32 bodies, uint32 solver )
      : avbd_scene( bodies ), bytes( 1 << 16, 1 << 16, 1 << 28 ) {
        o.solver        = solver_kind( solver );
        o.sleep.enabled = true;
        w.gravity       = vec3( 0, -10, 0 );
        vec3             points[12];
        split_mix::Rng64 rng( 3 );
        for( vec3 &p : points ) {
          p = vec3( rng.drand( -0.5, 0.5 ), rng.drand( -0.4, 0.4 ), rng.drand( -0.5, 0.5 ) );
        }
        rock     = geo::make_hull_data( points, 12, memory, scratch ).hull;
        names[0] = geo::named_hull{ 77, stone( vec3( 0, 0, 0 ) ).core };
      }
      shape stone( const vec3 &at ) const { return geo::make_hull( at, quat::identity(), rock ); }
      col::slice<const geo::named_hull> hulls() const {
        return col::slice<const geo::named_hull>{ names, 1 };
      }
      // Four tiles of ground, a heap of boxes, cylinders and rocks, 16 in a layer, and hanging
      // chains.
      void build( uint32 seed, uint32 heap = 48 ) {
        split_mix::Rng64 rng( seed );
        for( uint32 i = 0; i < 4; ++i ) {
          const vec3 at( i % 2 * 20.0 - 10, -0.5, i / 2 * 20.0 - 10 );
          add( geo::make_box( at, quat::identity(), vec3( 10, 0.5, 10 ) ), 0 ).friction = 0.7;
        }
        for( uint32 i = 0; i < heap; ++i ) {
          const vec3 at(
            i % 4 * 1.1 - 1.6 + rng.drand( -0.1, 0.1 ), 0.6 + i / 16 * 1.1,
            i / 4 % 4 * 1.1 - 1.6 + rng.drand( -0.1, 0.1 )
          );
          body &b = i % 3 == 2 ? add( stone( at ), 800 ) :
                    i % 7 == 3 ? add( geo::make_cylinder( at, quat::identity(), 0.4, 0.4 ), 500 ) :
                                 add( geo::make_box( at, quat::identity(), vec3( 0.5 ) ), 1000 );
          b.rolling = 0.1;
          b.group   = i % 12 == 0 ? i + 1 : 0;
        }
        add_chain( vec3( -2, 6, 0 ), 3, true );
        add_chain( vec3( 2, 6, 0 ), 3 );
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          w.joints[i].friction = 400;
        }
        for( uint32 i = 0; i < w.body_count; ++i ) {
          w.bodies[i].lasting_id = 1000 + i;
        }
      }
      col::slice<const body_id> all() {
        body_id *ids   = bytes.push_array<body_id>( w.body_count );
        uint32   count = 0;
        for( uint32 i = 0; i < w.body_count; ++i ) {
          if( w.bodies[i].used ) {
            ids[count++] = id_of_body( w, i );
          }
        }
        return col::slice<const body_id>{ ids, count };
      }
      saved_bodies save( col::slice<const body_id> ids ) {
        return save_bodies( w, ids.data, uint32( ids.count ), hulls(), bytes, scratch );
      }
      body_load load( col::slice<const uint8> b ) {
        return load_bodies( w, b, hulls(), o.contacts, bytes, scratch );
      }
      const body *lasting( uint64 id ) const {
        for( uint32 i = 0; i < w.body_count; ++i ) {
          if( w.bodies[i].used && w.bodies[i].lasting_id == id ) {
            return &w.bodies[i];
          }
        }
        return nullptr;
      }
    };

    // Whether two bodies are the same in all that is stored; one that moved is now frozen.
    inline bool same_stored( const body &a, const body &b ) {
      const bool moved = a.frozen || a.inverse_mass != 0;
      const vec3 v     = a.frozen ? a.frozen_velocity : a.velocity;
      const vec3 turn  = a.frozen ? a.frozen_angular : a.angular_velocity;
      const bool still = a.inverse_mass == 0 && !a.asleep;
      return a.position == b.position && a.rotation == b.rotation &&
             ( still || a.asleep ? a.awake_inverse_mass : a.inverse_mass ) ==
               b.awake_inverse_mass &&
             a.inertia_local == b.inertia_local && a.friction == b.friction &&
             a.restitution == b.restitution && a.rolling == b.rolling && a.bound == b.bound &&
             a.group == b.group && a.gyroscopic == b.gyroscopic && b.frozen == moved &&
             b.asleep == !still && ( !moved || ( v == b.frozen_velocity ) ) &&
             ( !moved || turn == b.frozen_angular ) &&
             ( moved || a.sleep_time == b.sleep_time || still ) && a.core.type == b.core.type &&
             a.core.radius == b.core.radius &&
             std::memcmp( &a.core.params, &b.core.params, sizeof a.core.params ) == 0;
    }

    inline uint32 joints_in( const world &w ) {
      uint32 n = 0;
      for( uint32 i = 0; i < w.joint_count; ++i ) {
        n += w.joints[i].used ? 1 : 0;
      }
      return n;
    }

    // Worlds saved while they fall, while some of it sleeps and once all does, and loaded into the
    // same world at once, where slots are still warm, or into an empty one.
    struct round_trip_seen {
      uint32 asleep, moving;
    };
    inline round_trip_seen round_trip( uint32 k, uint32 heap, uint32 steps_after ) {
      uint32 asleep = 0, moving = 0;
      {
        CAPTURE( k );
        storing_scene s( 80, k % 2 ), empty( 80, k % 2 );
        s.build( k, heap );
        const uint32 steps[3] = { 20, 90, 300 };
        s.run( steps[k / 2] );
        const uint32 bodies = s.w.body_count;
        body         before[80];
        joint        joints[80];
        for( uint32 i = 0; i < bodies; ++i ) {
          before[i] = s.w.bodies[i];
          asleep += before[i].asleep ? 1 : 0;
          moving += before[i].inverse_mass != 0 ? 1 : 0;
        }
        for( uint32 i = 0; i < s.w.joint_count; ++i ) {
          joints[i] = s.w.joints[i];
        }
        const uint32       links = s.w.joint_count;
        const saved_bodies saved = s.save( s.all() );
        REQUIRE( saved.status == storing_ok );
        const bool     back = ( k + k / 2 ) % 2 == 0; // into the world it came from
        storing_scene &to   = back ? s : empty;
        if( back ) {
          const col::slice<const body_id> gone = s.all();
          CHECK( remove_bodies( s.w, gone.data, uint32( gone.count ), s.scratch ) == bodies );
        } else {
          to.names[0].core = s.names[0].core;
        }
        const body_load l = to.load( saved.bytes );
        REQUIRE( l.status == storing_ok );
        CHECK( l.loaded == bodies );
        CHECK( joints_in( to.w ) == links );
        CHECK( miscounted( to.w ) == 0 );
        CHECK( faults_of_resting( to.w ) == 0 );
        uint32 apart = 0;
        for( uint32 i = 0; i < bodies; ++i ) {
          const body *b = to.lasting( before[i].lasting_id );
          REQUIRE( b != nullptr );
          apart += same_stored( before[i], *b ) ? 0 : 1;
        }
        CHECK( apart == 0 );
        for( uint32 i = 0; i < to.w.joint_count; ++i ) {
          const joint &q = to.w.joints[i];
          if( !q.used ) {
            continue;
          }
          uint32 same = 0;
          for( uint32 n = 0; n < links; ++n ) {
            const joint &p = joints[n];
            same += before[p.a].lasting_id == to.w.bodies[q.a].lasting_id &&
                        before[p.b].lasting_id == to.w.bodies[q.b].lasting_id &&
                        p.local_a == q.local_a && p.local_b == q.local_b && p.hinge == q.hinge &&
                        p.friction == q.friction && p.impulse.force == q.impulse.force &&
                        p.ref_b == q.ref_b ?
                      1 :
                      0;
          }
          CHECK( same == 1 );
        }
        // saved again it is as large, and it goes on without a jolt
        const saved_bodies again = to.save( col::slice<const body_id>{ l.ids, l.loaded } );
        REQUIRE( again.status == storing_ok );
        fp64 fastest[2] = { 0, 0 }; // and in the world that nothing left
        for( uint32 i = 0; i < steps_after; ++i ) {
          for( uint32 n = 0; n < ( back ? 1u : 2u ); ++n ) {
            storing_scene &one = n == 0 ? to : s;
            one.run( 1 );
            for( uint32 j = 0; j < one.w.body_count; ++j ) {
              fastest[n] = std::fmax( fastest[n], len( one.w.bodies[j].velocity ) );
            }
          }
        }
        CHECK( fastest[0] < ( back ? 9 : fastest[1] + 0.5 ) );
        CHECK( to.w.frozen.count == 0 );
        CHECK( to.worst_joint() < 0.02 );
      }
      return round_trip_seen{ asleep, moving };
    }
    TEST_CASE( "physics_storing_round_trip" ) {
      CHECK( round_trip( 1, 16, 20 ).moving > 15 );
      CHECK( round_trip( 4, 16, 20 ).asleep > 15 );
    }

    // What a sleeping body got from its contacts, by its lasting id, and how many it slept with.
    struct rest_seen {
      fp64   force, push;
      uint32 ring;
    };
    inline rest_seen rest_of( const world &w, uint32 slot ) {
      rest_seen r{ 0, 0, ring_of( w, slot ) };
      for( uint32 at = w.resting.first[slot]; at != no_contact;
           at        = ph::next_resting( w, at, slot ) ) {
        const contact_pair &c = w.resting.items[at].contact;
        r.force += c.sleep.force;
        for( uint32 k = 0; k < c.key.count; ++k ) {
          r.push += c.impulse.normal[k];
        }
      }
      return r;
    }

    // Two stacks that sleep come back with the forces they had, each asleep with its own.
    TEST_CASE( "physics_storing_rest" ) {
      storing_scene s( 8, 0 );
      s.add( geo::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 9, 1, 9 ) ), 0 );
      for( uint32 i = 0; i < 5; ++i ) {
        const vec3 at( i < 3 ? 0 : 4, 0.5 + ( i < 3 ? i : i - 3 ), 0 );
        s.add( geo::make_box( at, quat::identity(), vec3( 0.5 ) ), 1000 );
      }
      for( uint32 i = 0; i < 6; ++i ) {
        s.w.bodies[i].lasting_id = 1 + i;
      }
      for( uint32 i = 0; i < 400 && s.w.active.count > 0; ++i ) {
        s.run( 1 );
      }
      REQUIRE( s.w.active.count == 0 );
      s.run( 1 ); // sets their contacts aside
      rest_seen before[6];
      for( uint32 i = 1; i < 6; ++i ) {
        before[i] = rest_of( s.w, i );
        CHECK( before[i].ring == ( i < 4 ? 3u : 2u ) );
        CHECK( before[i].force > 5000 ); // N, a box weighs 10,000
        CHECK( before[i].push > 0 );
      }
      const col::slice<const body_id> all   = s.all();
      const saved_bodies              saved = s.save( all );
      REQUIRE( saved.status == storing_ok );
      remove_bodies( s.w, all.data, uint32( all.count ), s.scratch );
      const body_load l = s.load( saved.bytes );
      REQUIRE( l.loaded == 6 );
      for( uint32 i = 1; i < 6; ++i ) {
        CAPTURE( i );
        const body *b = s.lasting( 1 + i );
        REQUIRE( b != nullptr );
        // stored as floats
        const rest_seen now = rest_of( s.w, uint32( b - s.w.bodies ) );
        CHECK( now.ring == before[i].ring );
        CHECK( std::fabs( now.force - before[i].force ) < 1e-6 * before[i].force );
        CHECK( std::fabs( now.push - before[i].push ) < 1e-6 * before[i].push );
      }
    }

    // A body leaves right after it fell asleep, and another is loaded into its slot before the
    // next step: it gets none of the contacts of the one that was there.
    TEST_CASE( "physics_storing_slot_again" ) {
      for( uint32 k = 0; k < 2; ++k ) { // the ground comes first or last
        CAPTURE( k );
        storing_scene s( 8, 0 );
        const shape   ground = geo::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 9, 1, 9 ) );
        if( k == 0 ) {
          s.add( ground, 0 );
        }
        for( uint32 i = 0; i < 2; ++i ) {
          const vec3 at( 4.0 * i, 0.5, 0 );
          s.add( geo::make_box( at, quat::identity(), vec3( 0.5 ) ), 1000 );
        }
        if( k == 1 ) {
          s.add( ground, 0 );
        }
        const uint32  first  = k == 0 ? 1 : 0;
        const body_id ids[2] = { id_of_body( s.w, first ), id_of_body( s.w, first + 1 ) };
        for( uint32 i = 0; i < 300 && !s.w.bodies[first].asleep; ++i ) {
          s.run( 1 );
        }
        REQUIRE( s.w.bodies[first + 1].asleep );
        const saved_bodies saved = s.save( col::slice<const body_id>{ ids + 1, 1 } );
        REQUIRE( saved.status == storing_ok );
        remove_body( s.w, ids[1] );
        remove_body( s.w, ids[0] );
        const body_load l = s.load( saved.bytes );
        REQUIRE( l.loaded == 1 );
        CHECK( l.ids[0].slot == first );
        CHECK( s.w.resting.held == 1 );
        s.run( 1 );
        CHECK( s.w.resting.held == 1 );
        CHECK( faults_of_resting( s.w ) == 0 );
        CHECK( s.w.bodies[first].asleep );
      }
    }

    // A pile that sleeps leaves in parts and comes back in parts, while the ground stays and the
    // world steps on. It stays where it is, wakes when it is hit, and falls when what holds it
    // goes.
    inline void pile_in_parts( uint32 heap, uint32 steps ) {
      const uint32 end   = 4 + heap; // the slot after the pile
      uint32       piles = 0;
      for( uint32 k = 0; k < 8 && piles < 2; ++k ) {
        CAPTURE( k );
        storing_scene s( 80, k % 2 );
        s.build( k, heap );
        s.run( steps );
        vec3   at[80];
        uint32 awake = 0;
        for( uint32 i = 0; i < s.w.body_count; ++i ) {
          at[i] = s.w.bodies[i].position;
          awake += s.w.bodies[i].inverse_mass != 0 ? 1 : 0;
        }
        if( awake > 0 ) {
          continue; // some take long to settle
        }
        ++piles;
        const uint32 held = s.w.resting.held;
        // all but the ground and the chains
        body_id ids[48];
        for( uint32 i = 0; i < heap; ++i ) {
          ids[i] = id_of_body( s.w, 4 + i );
        }
        const saved_bodies saved = s.save( col::slice<const body_id>{ ids, heap } );
        REQUIRE( saved.status == storing_ok );
        const geometric::axis_box all  = s.w.loaded;
        const geometric::axis_box high = { { -9, 4, -9 }, { 9, 90, 9 } };
        s.w.loaded                     = high;
        for( uint32 i = 0; i < heap; i += 10 ) {
          remove_bodies( s.w, ids + i, i + 10 < heap ? 10 : heap - i, s.scratch );
          s.run( 1 );
        }
        body_load l = start_load( saved.bytes, s.hulls(), s.bytes );
        CHECK( l.bodies == heap );
        while( load_some( s.w, l, 7, s.o.contacts, s.scratch ) ) {
          s.run( 1 );
        }
        s.w.loaded = all;
        CHECK( s.w.resting.held >= held * 9 / 10 );
        s.run( 30 );
        fp64 furthest = 0;
        for( uint32 i = 4; i < end; ++i ) {
          furthest = std::fmax( furthest, len( s.lasting( 1000 + i )->position - at[i] ) );
        }
        CHECK( furthest == 0 );
        // hit, or the lowest layer taken away
        if( piles == 1 ) {
          s.add( geo::make_sphere( vec3( 0, 5, 0 ), 0.4 ), 3000 ).velocity = vec3( 0, -12, 0 );
        } else {
          remove_bodies( s.w, l.ids, 16, s.scratch );
        }
        s.run( 40 );
        uint32 moved = 0;
        fp64   speed = 0;
        for( uint32 i = 20; i < end; ++i ) {
          moved += len( s.lasting( 1000 + i )->position - at[i] ) > 1e-3 ? 1 : 0;
          speed = std::fmax( speed, len( s.lasting( 1000 + i )->velocity ) );
        }
        CHECK( moved > ( piles == 1 ? 2u : ( heap - 16 ) * 3 / 8 ) );
        CHECK( speed < 12 );
      }
      CHECK( piles == 2 );
    }
    TEST_CASE( "physics_storing_pile" ) { pile_in_parts( 32, 300 ); }

    TEST_CASE( "physics_storing_refused" ) {
      storing_scene s( 80, 0 ), to( 80, 0 );
      s.build( 1, 16 );
      s.run( 60 );
      const col::slice<const body_id> ids   = s.all();
      const saved_bodies              saved = s.save( ids );
      REQUIRE( saved.status == storing_ok );
      const col::slice<const uint8> bytes = saved.bytes;
      uint8                        *copy  = s.bytes.push_array<uint8>( bytes.count );
      // any byte changed, and any end missing
      uint32 taken = 0;
      for( usize i = 0; i < bytes.count; i += 1 + bytes.count / 199 ) {
        std::memcpy( copy, bytes.data, bytes.count );
        copy[i] ^= uint8( 1 + i % 255 );
        taken += start_load( { copy, bytes.count }, s.hulls(), to.bytes ).status == storing_ok;
        taken += start_load( { bytes.data, i }, s.hulls(), to.bytes ).status == storing_ok;
      }
      CHECK( taken == 0 );
      // made up with a right sum: refused, or loaded without harm
      split_mix::Rng64 rng( 9 );
      uint32           refused = 0, loaded = 0;
      for( uint32 k = 0; k < 60; ++k ) {
        std::memcpy( copy, bytes.data, bytes.count );
        for( uint32 n = 0; n < 1 + k % 3; ++n ) {
          copy[ph::header_size + rng.next() % ( bytes.count - ph::header_size )] =
            uint8( rng.next() );
        }
        const uint64 sum = ph::sum_of_stored( copy, bytes.count );
        std::memcpy( copy + ph::header_size - 8, &sum, 8 );
        const body_load l = to.load( { copy, bytes.count } );
        if( l.status == storing_ok ) {
          ++loaded;
          CHECK( faults_of_resting( to.w ) == 0 );
          CHECK( remove_bodies( to.w, l.ids, l.loaded, to.scratch ) == l.loaded );
        } else {
          ++refused;
        }
        CHECK( joints_in( to.w ) == 0 );
      }
      CHECK( refused > 5 );
      CHECK( loaded > 10 );

      const col::slice<const geo::named_hull> none{ nullptr, 0 };
      CHECK( start_load( bytes, none, s.bytes ).status == storing_unnamed_hull );
      const saved_bodies unnamed =
        save_bodies( s.w, ids.data, uint32( ids.count ), none, s.bytes, s.scratch );
      CHECK( unnamed.status == storing_unnamed_hull );
      CHECK( unnamed.bytes.count == 0 );
      CHECK( find_body( s.w, unnamed.at )->core.type == geo::shape_hull );
      const body_id      chain[2] = { id_of_body( s.w, 20 ), id_of_body( s.w, 21 ) };
      const saved_bodies split    = s.save( { chain, 2 } );
      CHECK( split.status == storing_joint_split );
      CHECK( split.at.slot == 21 );
      const saved_bodies nothing = s.save( { chain, 0 } );
      CHECK( to.load( nothing.bytes ).status == storing_ok );
    }

    // What lies outside a box, with a chain across its border and one that hangs from outside.
    TEST_CASE( "physics_storing_outside" ) {
      storing_scene s( 80, 0 );
      s.build( 2 );
      s.add( geo::make_sphere( vec3( 20, 1, 0 ), 1 ), 1000 );
      s.add( geo::make_sphere( vec3( 10.5, 1, 0 ), 1 ), 1000 );
      const geometric::axis_box box =
        { { 3, -unbounded, -unbounded }, { 10, unbounded, unbounded } };
      const col::slice<body_id> out        = find_outside( s.w, box, s.bytes, s.scratch );
      bool                      is_out[80] = {};
      for( usize i = 0; i < out.count; ++i ) {
        is_out[out.data[i].slot] = true;
      }
      CHECK( is_out[0] );  // a tile from -20 to 0
      CHECK( !is_out[1] ); // and from 0 to 20
      CHECK( is_out[4] );  // in the heap
      CHECK( is_out[52] ); // the chain from -2 to 1
      CHECK( is_out[55] );
      CHECK( !is_out[56] ); // and from 2 to 5
      CHECK( !is_out[59] );
      CHECK( is_out[60] );
      CHECK( !is_out[61] );
    }
  } // namespace physics_test
} // namespace styx
