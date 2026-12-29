#pragma once

namespace styx {
  namespace physics_test {
    inline bool same( const vec3 &a, const vec3 &b ) {
      return a.x == b.x && a.y == b.y && a.z == b.z;
    }

    // To the bit, but for zeros of either sign, what a search and a solver leave in a contact.
    inline bool same_contact( const contact_pair &a, const contact_pair &b ) {
      bool r = a.key.a == b.key.a && a.key.b == b.key.b &&
               a.key.generation_a == b.key.generation_a &&
               a.key.generation_b == b.key.generation_b && a.key.count == b.key.count &&
               a.key.from == b.key.from && a.key.from_resting == b.key.from_resting &&
               same( a.m.normal, b.m.normal ) && same( a.anchors.normal_b, b.anchors.normal_b ) &&
               same( a.impulse.friction, b.impulse.friction ) && a.sleep.force == b.sleep.force &&
               a.sleep.slot == b.sleep.slot;
      for( uint32 k = 0; r && k < a.key.count; ++k ) {
        r = same( a.m.points[k].point_a, b.m.points[k].point_a ) &&
            same( a.m.points[k].point_b, b.m.points[k].point_b ) &&
            a.m.points[k].distance == b.m.points[k].distance &&
            a.key.from_point[k] == b.key.from_point[k] &&
            same( a.anchors.local_a[k], b.anchors.local_a[k] ) &&
            same( a.anchors.local_b[k], b.anchors.local_b[k] ) &&
            a.impulse.normal[k] == b.impulse.normal[k] && a.blow.closing[k] == b.blow.closing[k];
      }
      return r;
    }

    // How many bodies and contacts of the two worlds aren't the same.
    inline uint32 differences( const world &a, const world &b ) {
      uint32 wrong = a.body_count != b.body_count || a.contacts.count != b.contacts.count ? 1 : 0;
      for( uint32 i = 0; i < a.body_count && wrong == 0; ++i ) {
        const body &p = a.bodies[i], &q = b.bodies[i];
        wrong += !same( p.position, q.position ) || !same( p.velocity, q.velocity ) ||
                 !same( p.angular_velocity, q.angular_velocity ) || p.asleep != q.asleep;
      }
      for( uint32 i = 0; i < a.contacts.count && wrong == 0; ++i ) {
        wrong += !same_contact( contact_at( a.contacts, i ), contact_at( b.contacts, i ) );
      }
      return wrong;
    }

    // 60 crates and balls that fall on slabs, some asleep before fast ones wake them.
    inline void add_threads_scene( avbd_scene &s ) {
      split_mix::Rng64 rng( 11 );
      s.add( geo::make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 20, 0.5, 20 ) ), 0 );
      for( uint32 i = 0; i < 60; ++i ) {
        const vec3 at( i % 5 * 1.02, 0.5 + 1.01 * ( i / 25 ), i / 5 % 5 * 1.02 );
        const quat q = quat::rotation_y( rng.drand( -0.02, 0.02 ) );
        s.add(
          i % 4 == 3 ? geo::make_sphere( at, 0.5 ) : geo::make_box( at, q, vec3( 0.5 ) ), 1000
        );
      }
    }

    struct threaded_seen {
      uint32 different; // steps after which the worlds weren't the same
      uint32 asleep;    // bodies, when something fast came in
      uint32 awake;     // and at the end
    };
    inline uint32 count_asleep( const world &w ) {
      uint32 n = 0;
      for( uint32 i = 0; i < w.body_count; ++i ) {
        n += w.bodies[i].asleep ? 1 : 0;
      }
      return n;
    }

    // The same world with a pool and without: the same bits after every step, while bodies fall,
    // sleep and are woken by something fast.
    inline threaded_seen threaded_steps( uint32 threads, uint32 steps, solver_kind solver ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 );
      thr::pool_options  how;
      how.threads = threads;
      thr::pool     pool( memory, how );
      avbd_scene    alone( 64 ), shared( 64 );
      avbd_scene   *both[2] = { &alone, &shared };
      threaded_seen r       = { 0, 0, 0 };
      for( avbd_scene *s : both ) {
        add_threads_scene( *s );
        s->o.solver        = solver;
        s->o.sleep.enabled = true;
        s->o.sleep.time = s->o.sleep.gentle_wait = 0.1;
      }
      for( uint32 i = 0; i < steps; ++i ) {
        if( i == steps * 3 / 4 ) {
          r.asleep = count_asleep( alone.w );
          for( avbd_scene *s : both ) {
            s->add( geo::make_sphere( vec3( -3, 0.6, 2 ), 0.4 ), 4000 ).velocity = vec3( 25, 0, 0 );
          }
        }
        step( alone.w, &alone.state, alone.dt, alone.o, alone.scratch );
        step( shared.w, &shared.state, shared.dt, shared.o, shared.scratch, &pool.outside );
        r.different += differences( alone.w, shared.w ) != 0 ? 1 : 0;
      }
      r.awake = alone.w.body_count - count_asleep( alone.w );
      return r;
    }

    TEST_CASE( "physics_threads_same_steps" ) {
      for( solver_kind solver : { solver_soft, solver_avbd } ) {
        const threaded_seen r = threaded_steps( solver == solver_soft ? 3 : 4, 160, solver );
        CAPTURE( solver );
        CHECK( r.different == 0 );
        CHECK( r.asleep > 30 );
        CHECK( r.awake > 5 );
      }
    }

    // Enough in either solver's every pass for more than one thread: two layers of crates that
    // touch, some hard to roll, under chains that fall on them, two and two that touch, and doors
    // on one frame.
    inline void add_shared_scene( avbd_scene &s ) {
      const uint32 frame = s.w.body_count;
      s.add( geo::make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 20, 0.5, 20 ) ), 0 );
      for( uint32 i = 0; i < 200; ++i ) {
        const vec3 at( i % 10, 0.5 + 0.995 * ( i / 100 ), i / 10 % 10 );
        body      &b = s.add( geo::make_box( at, quat::identity(), vec3( 0.5 ) ), 1000 );
        b.rolling    = i % 7 == 0 ? 0.5 : 0;
      }
      for( uint32 i = 0; i < 12; ++i ) {
        const vec3 from( -0.5, 2.3 + 0.1 * ( i / 2 % 3 ), 1.5 * ( i / 2 ) + 0.19 * ( i % 2 ) );
        s.add_chain( from, 5, i % 2 == 0 );
        const vec3 post( i - 6.0, 1, -4 );
        s.add( geo::make_box( post, quat::identity(), vec3( 0.4, 0.8, 0.05 ) ), 500 )
          .angular_velocity = vec3( 0, i * 0.3, 0 );
        add_hinge(
          s.w, id_of_body( s.w, frame ), id_of_body( s.w, s.w.body_count - 1 ), post,
          vec3( 0, 1, 0 )
        );
      }
    }

    // Steps after which that scene isn't the same with 4 threads as with none, and one more if it
    // has too few contacts for every pass to be shared.
    inline uint32 differs_when_shared( solver_kind solver, uint32 lanes, uint32 steps ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 );
      thr::pool_options  how;
      how.threads = 4;
      thr::pool  pool( memory, how );
      avbd_scene alone( 320 ), shared( 320 );
      for( avbd_scene *s : { &alone, &shared } ) {
        add_shared_scene( *s );
        s->o.solver     = solver;
        s->o.soft.lanes = s->o.avbd.lanes = lanes;
      }
      uint32 different = 0;
      for( uint32 i = 0; i < steps; ++i ) {
        step( alone.w, &alone.state, alone.dt, alone.o, alone.scratch );
        step( shared.w, &shared.state, shared.dt, shared.o, shared.scratch, &pool.outside );
        bool same_step = differences( alone.w, shared.w ) == 0;
        for( uint32 k = 0; k < alone.w.joint_count; ++k ) {
          const joint_impulse &a = alone.w.joints[k].impulse, &b = shared.w.joints[k].impulse;
          same_step = same_step && same( a.force, b.force ) && a.align[0] == b.align[0];
        }
        different += same_step ? 0 : 1;
      }
      return different + ( alone.w.contacts.count > 400 ? 0 : 1 );
    }

    // The chains land on the crates in steps 12 to 16; validations/ goes on until they lie still.
    TEST_CASE( "physics_threads_solvers" ) {
      for( solver_kind solver : { solver_soft, solver_avbd } ) {
        CAPTURE( solver );
        CHECK( differs_when_shared( solver, 4, 18 ) == 0 );
        CHECK( differs_when_shared( solver, 8, 3 ) == 0 );
      }
    }

    // add_bodies against add_body for each, alone and on threads: a few into a heap that moves and
    // has lost some bodies, then many, of every kind of shape, some static, some with a given mass.
    // The ids are the same, and so are the worlds, then and in the steps that follow.
    TEST_CASE( "physics_add_bodies" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 );
      thr::pool_options  how;
      how.threads = 4;
      thr::pool         pool( memory, how );
      const shape_kinds kinds[2] =
        { every_kind( 0, memory, memory ), every_kind( 0.1, memory, memory ) };
      const geo::mass_properties given = { 0.4, vec3( 0, 0, 0 ), mat3::identity() * 0.05 };
      step_scene                 s[3] = { step_scene( 500 ), step_scene( 500 ), step_scene( 500 ) };
      for( step_scene &one : s ) {
        one.add( geo::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 30, 1, 30 ) ), 0 );
        for( uint32 i = 0; i < 40; ++i ) {
          one.add_cube( vec3( i % 5 * 1.1, 0.6 + i / 25 * 1.1, i / 5 % 5 * 1.1 ) );
        }
        one.run( 10 );
        for( uint32 i = 3; i < 40; i += 4 ) {
          remove_body( one.w, id_of_body( one.w, i ) );
        }
      }
      split_mix::Rng64 rng( 5 );
      uint32           wrong = 0;
      for( uint32 count : { 5u, 0u, 60u, 300u } ) {
        new_body *more = memory.push_array<new_body>( count );
        for( uint32 i = 0; i < count; ++i ) {
          new_body b{ kinds[i / 13 % 2].s[i % 13], i % 9 == 4 ? 0.0 : 700.0 };
          b.shape.position   = random_vec3( rng ) * 8 + vec3( 0, 11, 0 );
          b.shape.rotation   = random_turn( rng );
          b.mass             = i % 7 == 2 ? &given : nullptr;
          b.velocity         = i % 9 == 4 ? vec3( 0, 0, 0 ) : random_vec3( rng ) * 3;
          b.angular_velocity = i % 9 == 4 ? vec3( 0, 0, 0 ) : random_vec3( rng );
          b.friction         = 0.4;
          b.restitution      = i % 3 * 0.1;
          b.rolling          = i % 2 * 0.05;
          more[i]            = b;
        }
        body_id *ids[3];
        for( uint32 k = 0; k < 3; ++k ) {
          ids[k]           = memory.push_array<body_id>( count + 1 );
          const usize mark = s[k].scratch.pos();
          if( k == 0 ) {
            for( uint32 i = 0; i < count; ++i ) {
              ids[k][i] = add_body( s[k].w, more[i], s[k].scratch );
            }
          } else {
            thr::worker *threads = k == 2 ? &pool.outside : nullptr;
            add_bodies( s[k].w, more, count, ids[k], s[k].scratch, threads );
          }
          wrong += s[k].scratch.pos() != mark ? 1 : 0;
        }
        for( uint32 k = 1; k < 3; ++k ) {
          for( uint32 i = 0; i < count; ++i ) {
            wrong += ids[k][i].slot != ids[0][i].slot ? 1 : 0;
            wrong += ids[k][i].generation != ids[0][i].generation ? 1 : 0;
          }
          wrong += differences( s[0].w, s[k].w );
        }
        for( uint32 i = 0; i < count; ++i ) {
          const body &b = s[1].at( ids[1][i] );
          wrong += b.velocity == more[i].velocity && b.friction == 0.4 ? 0 : 1;
          wrong += b.restitution == more[i].restitution && b.rolling == more[i].rolling ? 0 : 1;
          if( more[i].mass != nullptr && more[i].density > 0 ) {
            wrong += b.inverse_mass == 1 / ( 700 * given.volume ) ? 0 : 1;
          }
        }
        for( uint32 i = 0; i < 12; ++i ) {
          for( step_scene &one : s ) {
            one.run( 1 );
          }
          wrong += differences( s[0].w, s[1].w ) + differences( s[0].w, s[2].w );
        }
      }
      CHECK( wrong == 0 );
      CHECK( s[0].w.contacts.count > 50 );
      // without a place for the ids, and without a broad phase
      broad_phase_options none;
      none.enabled = false;
      contact_arenas contacts;
      world          w = make_world( 9, 0, memory, contacts.a, contacts.b, contacts.resting, none );
      const new_body two[2] = { { kinds[0].s[5], 700 }, { kinds[0].s[6], 0 } };
      add_bodies( w, two, 2, nullptr, s[0].scratch );
      CHECK( w.body_count == 2 );
      CHECK( !is_static( w.bodies[0] ) );
      CHECK( is_static( w.bodies[1] ) );
    }

    // A search in more than one round, with and without contacts to continue: a carpet of balls.
    TEST_CASE( "physics_threads_many_pairs" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 );
      thr::pool_options  how;
      how.threads = 4;
      thr::pool  pool( memory, how );
      step_scene alone( 1600 ), shared( 1600 );
      for( step_scene *s : { &alone, &shared } ) {
        for( uint32 i = 0; i < 1600; ++i ) {
          // some rows are too far apart to touch, so that pieces find different numbers
          const fp64 apart = i / 40 % 3 == 0 ? 0.512 : 0.495;
          s->add_ball_at( vec3( apart * ( i % 40 ), 0, 0.5 * ( i / 40 ) ), 1000 );
        }
      }
      uint32 pairs = 0;
      for( uint32 i = 0; i < 3; ++i ) {
        for( step_scene *s : { &alone, &shared } ) {
          thr::worker                *me    = s == &shared ? &pool.outside : nullptr;
          const usize                 mark  = s->scratch.pos();
          const col::slice<body_pair> found = find_pairs( s->w, 0.03, 0, s->scratch, me );
          pairs                             = uint32( found.count );
          find_contacts( s->w, found, s->o.contacts, 0, s->scratch, me );
          s->scratch.pop( s->scratch.pos() - mark );
        }
        CHECK( differences( alone.w, shared.w ) == 0 );
      }
      CHECK( pairs > physics::helpers::pairs_a_round );
      CHECK( alone.w.contacts.count > 1000 );
      CHECK( alone.w.contacts.count < pairs );
    }

    inline bool same_pairs( col::slice<body_pair> a, col::slice<body_pair> b ) {
      return a.count == b.count &&
             ( a.count == 0 || std::memcmp( a.data, b.data, a.count * sizeof( body_pair ) ) == 0 );
    }

    // Bodies whose larger box, or place in a tree, isn't the same in the two worlds.
    inline uint32 boxes_that_differ( const world &a, const world &b ) {
      uint32 wrong = a.active.count == b.active.count ? 0 : 1;
      for( uint32 i = 0; i < a.body_count; ++i ) {
        const geometric::tree_item &p = a.broad.trees.items[i], &q = b.broad.trees.items[i];
        const bool                  same_place = p.tree == geometric::no_tree || p.place == q.place;
        wrong += p.tree != q.tree || !same_place ||
                 ( p.tree != geometric::no_tree && std::memcmp( &p.box, &q.box, 24 ) != 0 );
      }
      return wrong;
    }

    // The search for pairs in a crowd of fast balls that starts so dense that a piece finds more
    // than it has room for, while balls come, go and fall asleep and the reach grows; with room for
    // the pairs that are kept, and without.
    TEST_CASE( "physics_threads_pairs" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 );
      thr::pool_options  how;
      how.threads = 4;
      thr::pool pool( memory, how );
      for( uint32 per_body : { 64u, 1u } ) {
        mem::growing_arena  room( 1 << 16, 1 << 16, 1 << 28 ), scratch( 1 << 16, 1 << 16, 1 << 28 );
        contact_arenas      of[2];
        broad_phase_options o;
        o.pairs_per_body = per_body;
        world w[2] =
          { make_world( 700, 0, room, of[0].a, of[0].b, of[0].resting, o ),
            make_world( 700, 0, room, of[1].a, of[1].b, of[1].resting, o ) };
        uint32 wrong = 0;
        usize  most = 0, fewest = ~usize( 0 );
        for( uint32 step = 0; step < 12; ++step ) {
          col::slice<body_pair> found[2];
          const usize           mark = scratch.pos();
          for( uint32 k = 0; k < 2; ++k ) {
            split_mix::Rng64 rng( 100 + step );
            for( uint32 i = 0; i < ( step == 0 ? 600u : 5u ); ++i ) {
              const vec3    at   = 1.5 * random_vec3( rng );
              const fp64    mass = i % 8 == 0 ? 0 : 1000;
              const body_id id   = add_body( w[k], geo::make_sphere( at, 0.3 ), mass, scratch );
              if( mass > 0 ) {
                find_body( w[k], id )->velocity = 40.0 * random_vec3( rng );
              }
            }
            for( uint32 i = 0; i < 5 && step > 0; ++i ) {
              const uint32 slot = uint32( rng.next() % 600 );
              if( w[k].bodies[slot].used ) {
                remove_body( w[k], id_of_body( w[k], slot ) );
              }
              body &b = w[k].bodies[rng.next() % 600];
              if( b.used && b.inverse_mass > 0 ) {
                physics::helpers::sleep_body( b );
              }
            }
            thr::worker *me    = k == 1 ? &pool.outside : nullptr;
            const fp64   reach = step < 8 ? 0.02 : 0.1;
            found[k]           = find_pairs( w[k], reach, 1.0 / 60, scratch, me );
            for( uint32 i = 0; i < w[k].body_count; ++i ) {
              w[k].bodies[i].position += w[k].bodies[i].velocity * ( 1.0 / 60 );
            }
          }
          wrong += same_pairs( found[0], found[1] ) ? 0 : 1;
          most   = found[0].count > most ? found[0].count : most;
          fewest = found[0].count < fewest ? found[0].count : fewest;
          scratch.pop( scratch.pos() - mark );
          update_boxes( w[0], scratch );
          update_boxes( w[1], scratch, &pool.outside );
          wrong += boxes_that_differ( w[0], w[1] );
        }
        CHECK( wrong == 0 );
        // so some piece had to be searched again
        CHECK( most > 600 * physics::helpers::pairs_a_piece / physics::helpers::changed_at_once );
        CHECK( fewest > 0 );
      }
    }
  } // namespace physics_test
} // namespace styx
