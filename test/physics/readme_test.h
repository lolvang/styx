#pragma once

// The code of src/physics/README.md, block by block as it stands there: change both.
// Between the blocks are checks that it does what the text says.
namespace styx {
  namespace physics_test {
    TEST_CASE( "physics_readme" ) {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 28 );
      contact_arenas     contacts, kept;
      mem::arena_ref     contacts_a = contacts.a, contacts_b = contacts.b;
      mem::arena_ref     resting = contacts.resting;
      mem::arena_ref     avbd_a = kept.a, avbd_b = kept.b, avbd_resting = kept.resting;

      // room for bodies and joints, and three arenas of their own for the contacts
      physics::world   w = physics::make_world( 1000, 100, arena, contacts_a, contacts_b, resting );
      geometric::shape ground =
        geometric::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 50, 1, 50 ) );
      geometric::shape ball = geometric::make_sphere( vec3( 0, 3, 0 ), 0.5 );

      physics::body_id  a = physics::add_body( w, ground, 0, scratch );    // no density: static
      physics::body_id  b = physics::add_body( w, ball, 700, scratch );    // kg/m^3
      physics::joint_id j = physics::add_ball( w, a, b, vec3( 0, 5, 0 ) ); // held at a world point

      physics::find_body( w, b )->velocity = vec3( 1, 0, 0 );
      physics::remove_body( w, b ); // and its joints
      bool gone =
        physics::find_body( w, b ) == nullptr; // true, also when a new body takes its place

      CHECK( find_joint( w, j ) == nullptr );
      CHECK( gone );
      CHECK( physics::find_body( w, a ) != nullptr );

      const physics::body_id ids[2] =
        { physics::add_body( w, ball, 700, scratch ), physics::add_body( w, ball, 700, scratch ) };
      const uint32 count = 2;

      physics::remove_bodies( w, ids, count, scratch );

      CHECK( physics::find_body( w, ids[0] ) == nullptr );
      CHECK( physics::find_body( w, ids[1] ) == nullptr );

      const geometric::shape piece[2] = { ball, ball };
      const vec3             fling    = vec3( 1, 0, 0 );
      physics::new_body      pieces[2];
      physics::body_id       made[2];
      for( uint32 i = 0; i < count; ++i ) {
        pieces[i] = physics::new_body{ piece[i], 700 }; // kg/m^3; the rest has values of its own
        pieces[i].velocity = fling;
      }
      physics::add_bodies( w, pieces, count, made, scratch );

      CHECK( physics::find_body( w, made[1] )->velocity == fling );
      physics::remove_bodies( w, made, count, scratch );

      b = physics::add_body( w, ball, 700, scratch );

      physics::step_options o; // 22 substeps, resting bodies fall asleep
      physics::hit_options  which;
      which.speed = 3; // m/s

      physics::body_poses before = physics::make_poses( w.body_capacity, arena );
      physics::body_poses latest = physics::make_poses( w.body_capacity, arena );

      for( uint32 frame = 0; frame < 60; ++frame ) {
        util::swap( before, latest );
        physics::step( w, nullptr, 1.0 / 60, o, scratch ); // nullptr: see the solvers
        physics::copy_poses( w, latest );
        for( uint32 i = 0; i < latest.count; ++i ) {
          const physics::body_pose &place = latest.bodies[i];
          if( place.generation != 0 ) { // not a free slot
            const physics::pose at = physics::pose_between( before, latest, i, 0.5 );
            CHECK( len( at.position - place.at.position ) < 1 );
          }
        }

        const usize                    mark = scratch.pos();
        const col::slice<physics::hit> hits = physics::find_hits( w, which, scratch );
        for( usize i = 0; i < hits.count; ++i ) {
          const physics::hit &h = hits.data[i];
          // a sound at h.point, or damage to h.a and h.b by h.impulse, N s
          CHECK( h.impulse > 0 );
        }
        scratch.pop( scratch.pos() - mark );
      }

      fp64 pushed = 0; // what holds b up, N s
      for( uint32 i = 0; i < w.contacts.count; ++i ) {
        const physics::contact_key &c = w.contacts.keys[i]; // which bodies, and how many points
        for( uint32 k = 0; k < c.count; ++k ) {
          pushed += c.a == b.slot || c.b == b.slot ? w.contacts.blows[i].given[k] : 0;
        }
      }
      const fp64 weight = 10 / physics::find_body( w, b )->inverse_mass;
      CHECK( pushed == Approx( weight / 60 ).epsilon( 0.05 ) );

      CHECK( physics::find_body( w, b )->position.y == Approx( 0.5 ).margin( 0.01 ) );

      const fp64 endless = physics::unbounded;
      w.loaded           = geometric::axis_box{ { -500, -endless, -500 }, { 500, endless, 500 } };

      const geometric::shape rock =
        geometric::make_box( vec3( 900, 0, 0 ), quat::identity(), vec3( 1, 1, 1 ) );
      const geometric::named_hull table[] = { { 1, rock.core } }; // a shape with it
      const col::slice<const geometric::named_hull> hulls{ table, 1 };
      physics::add_body( w, rock, 1000, scratch );
      const col::slice<physics::body_id> out = physics::find_outside( w, w.loaded, arena, scratch );
      CHECK( out.count == 1 );
      const physics::saved_bodies cell =
        physics::save_bodies( w, out.data, uint32( out.count ), hulls, arena, scratch );
      if( cell.status == physics::storing_ok ) {
        physics::remove_bodies( w, out.data, uint32( out.count ), scratch );
      }
      physics::body_load load = physics::start_load( cell.bytes, hulls, arena );
      while( physics::load_some( w, load, 500, o.contacts, scratch ) ) {
        physics::step( w, nullptr, 1.0 / 60, o, scratch );
      }
      CHECK( load.loaded == 1 );

      mem::growing_arena            grid_memory( 1 << 16, 1 << 16, 1 << 26 );
      mem::growing_arena            swapped( 1 << 16, 1 << 16, 1 << 26 );
      vec3                          focus( 0, 1, 0 );
      const col::slice<const uint8> bytes{ nullptr, 0 };
      {
        physics::grid_options go;
        go.side              = 50; // of a cell, m
        go.around            = 2;  // cells on each side of the middle one: 5 x 5
        physics::cell_grid g = physics::make_grid( go, grid_memory );

        // before each step
        const physics::grid_work now =
          physics::move_grid( w, g, focus, hulls, o.contacts, swapped, scratch );
        focus += now.shift; // and the camera, and other positions that you keep
        for( const physics::stored_place &s : now.stored ) {
          // add s.bytes at the end of what the store has for s.place
        }
        for( const physics::place_id &p : now.wanted ) {
          // read what the store has for p, now or over the next steps, and then
          physics::give_place( g, p, bytes ); // no bytes when it has nothing
        }
        for( const physics::done_place &d : now.done ) {
          // the bytes given for d.place can go, and if d.result is place_came, so can what is
          // stored
        }
        swapped.reset(); // an arena of its own for what is returned
        CHECK( now.wanted.count == 11 * 11 + 1 );
      }
      w.loaded = geometric::axis_box{ { -500, -endless, -500 }, { 500, endless, 500 } };

      physics::avbd_state state =
        physics::make_avbd_state( w, arena, avbd_a, avbd_b, avbd_resting );
      o.solver = physics::solver_avbd;
      physics::step( w, &state, 1.0 / 60, o, scratch );

      CHECK( physics::find_body( w, b )->position.y == Approx( 0.5 ).margin( 0.01 ) );

      physics::freeze_outside( w, scratch ); // only for a world with borders
      const col::slice<physics::body_pair> pairs =
        physics::find_pairs( w, o.contacts.reach, 1.0 / 60, scratch );
      physics::find_contacts( w, pairs, o.contacts, 1.0 / 60, scratch );
      const uint32 *island = physics::wake_islands( w, scratch );
      physics::drop_covered_contacts( w, o.seams, scratch );
      physics::soft_step( w, 1.0 / 60, o.soft, scratch ); // or avbd_step
      physics::sleep_islands( w, island, 1.0 / 60, o.sleep, scratch );
      physics::update_boxes( w, scratch ); // for the searches further down

      mem::growing_arena           all_a( 1 << 16, 1 << 16, 1 << 26 );
      mem::growing_arena           all_c( 1 << 16, 1 << 16, 1 << 26 );
      mem::growing_arena           all_b( 1 << 16, 1 << 16, 1 << 26 );
      physics::broad_phase_options all;
      all.enabled      = false;
      physics::world s = physics::make_world( 100, 0, arena, all_a, all_b, all_c, all );
      CHECK( s.broad.trees.nodes == nullptr );

      CHECK( w.contacts.count == 1 );
      CHECK( pairs.count == 1 );

      physics::body_filter solid;
      solid.kinds = physics::body_kinds_static;

      // is there room for another ball here?
      geometric::shape place = geometric::make_sphere( vec3( 3, 0.6, 0 ), 0.5 );
      bool room = physics::find_within( w, place, 0, physics::body_filter(), scratch ).count == 0;

      // the ground under a point, at most 10 m away
      geometric::shape      point  = geometric::make_point( vec3( 3, 4, 0 ) );
      physics::closest_body under  = physics::find_closest( w, point, 10, solid );
      fp64                  height = under.slot == physics::no_body ? 10 : under.d.distance;

      // everything one body touches where it is now, found again
      const col::slice<physics::contact_pair> touched =
        physics::find_contacts_of( w, b, o.contacts, arena, scratch );

      physics::still_world still = physics::make_still_world( 100, arena );
      physics::copy_world( w, still );
      const physics::ray_body below =
        physics::cast_ray( still, vec3( 3, 4, 0 ), vec3( 0, -10, 0 ), physics::body_filter() );
      CHECK( below.slot != physics::no_body );
      CHECK( below.hit.time == Approx( 0.4 ) );

      CHECK( room );
      CHECK( height == Approx( 4 ) );
      CHECK( touched.count == 1 );
    }

    TEST_CASE( "physics_readme_parts" ) {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 28 );
      contact_arenas     contacts;
      physics::world     w =
        physics::make_world( 10, 0, arena, contacts.a, contacts.b, contacts.resting );

      geometric::shape parts[5];
      parts[0] =
        geometric::make_box( vec3( 0, 0.95, 0 ), quat::identity(), vec3( 0.8, 0.05, 0.5 ) );
      for( uint32 i = 0; i < 4; ++i ) {
        const vec3 leg( i & 1 ? 0.7 : -0.7, 0.45, i & 2 ? 0.4 : -0.4 );
        parts[1 + i] = geometric::make_box( leg, quat::identity(), vec3( 0.05, 0.45, 0.05 ) );
      }
      geometric::shape table = geometric::make_combined( parts, 5, arena, scratch );
      physics::body_id d     = physics::add_body( w, table, 600, scratch );

      table.position = table.position + vec3( 3, 0, 0 );
      physics::add_body( w, table, 600, scratch ); // another one, of the same parts

      const physics::body &b = *physics::find_body( w, d );
      CHECK( physics::part_count( b ) == 5 );
      CHECK( len( physics::shape_of( b, 1 ).position - parts[1].position ) < 1e-12 );
      CHECK( w.body_count == 2 );
    }
  } // namespace physics_test
} // namespace styx
