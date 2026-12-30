#pragma once

namespace styx {
  namespace physics_test {
    // What the searches found, in the one world or the other.
    struct still_answers {
      uint32       near_bodies[64], within[64];
      usize        near_count, within_count;
      closest_body closest;
      ray_body     ray;
      cast_body    cast;
    };

    template <typename WORLD>
    still_answers ask(
      const WORLD &w, const shape &s, fp64 reach, const vec3 &go, const geo::shape_motion &m,
      const body_filter &f, mem::arena_ref scratch
    ) {
      still_answers a;
      std::memset( static_cast<void *>( &a ), 0, sizeof( a ) );
      const usize              mark = scratch.pos();
      const col::slice<uint32> n    = find_near( w, s, reach, f, scratch );
      const col::slice<uint32> i    = find_within( w, s, reach, f, scratch );
      a.near_count                  = n.count;
      a.within_count                = i.count;
      for( usize k = 0; k < n.count && k < 64; ++k ) {
        a.near_bodies[k] = n[k];
      }
      for( usize k = 0; k < i.count && k < 64; ++k ) {
        a.within[k] = i[k];
      }
      a.closest = find_closest( w, s, reach, f );
      a.ray     = cast_ray( w, s.position, go, f );
      a.cast    = cast_shape( w, s, m, f );
      scratch.pop( scratch.pos() - mark );
      return a;
    }

    inline bool same_answers( const still_answers &a, const still_answers &b ) {
      bool same = a.near_count == b.near_count && a.within_count == b.within_count;
      same      = same && std::memcmp( a.near_bodies, b.near_bodies, sizeof( a.near_bodies ) ) == 0;
      same      = same && std::memcmp( a.within, b.within, sizeof( a.within ) ) == 0;
      same      = same && a.closest.slot == b.closest.slot && a.closest.part == b.closest.part &&
                  a.closest.d.distance == b.closest.d.distance;
      same      = same && a.ray.slot == b.ray.slot && a.ray.hit.time == b.ray.hit.time;
      return same && a.cast.slot == b.cast.slot && a.cast.hit.time == b.cast.hit.time;
    }

    // A still world answers as the world did when it was copied, after that has gone on, with
    // bodies of every kind of shape, asleep, in groups and removed, with a broad phase and without.
    TEST_CASE( "physics_still_world" ) {
      for( uint32 pass = 0; pass < 2; ++pass ) {
        mem::growing_arena  memory( 1 << 16, 1 << 16, 1 << 26 );
        mem::growing_arena  scratch( 1 << 16, 1 << 16, 1 << 26 );
        contact_arenas      contacts;
        split_mix::Rng64    rng( 12 );
        const shape_kinds   k      = every_kind( 0.05, memory, scratch );
        const uint32        bodies = 120;
        broad_phase_options broad;
        broad.enabled = pass == 0;
        world w = make_world( bodies, 0, memory, contacts.a, contacts.b, contacts.resting, broad );
        for( uint32 i = 0; i < bodies; ++i ) {
          shape s      = k.s[i % kind_count];
          s.position   = random_vec3( rng ) * 6;
          s.rotation   = random_turn( rng );
          body &b      = *find_body( w, add_body( w, s, i % 4 == 0 ? 0 : 1, scratch ) );
          b.group      = i % 3;
          b.lasting_id = 1000 + i;
          b.velocity   = random_vec3( rng ) * ( b.inverse_mass == 0 ? 0 : 9 );
          if( i % 5 == 1 ) {
            ph::sleep_body( b );
          }
        }
        for( uint32 i = 0; i < 5; ++i ) {
          remove_body( w, id_of_body( w, 11 * i + 3 ) );
        }
        update_boxes( w, scratch );

        const usize before = memory.pos();
        still_world still  = make_still_world( bodies, memory );
        CHECK( memory.pos() - before <= bodies * 392 + 64 );
        CHECK( find_closest( still, k.s[0], 1e300, body_filter() ).slot == no_body );
        copy_world( w, still );
        CHECK( still.has_trees == ( pass == 0 ) );
        CHECK( still.poses.count == w.body_count );

        const uint32       count   = 200;
        const uint32       kinds[] = { body_kinds_static, body_kinds_moving, body_kinds_all };
        still_answers     *then    = memory.push_array<still_answers>( count );
        uint32             wrong = 0, found = 0, changed = 0;
        const step_options o;
        // first what the world says, then both of them after some steps and removals
        for( uint32 round = 0; round < 2; ++round ) {
          split_mix::Rng64 ask_rng( 13 );
          for( uint32 i = 0; i < count; ++i ) {
            shape s    = k.s[i % kind_count];
            s.position = random_vec3( ask_rng ) * 7;
            s.rotation = random_turn( ask_rng );
            body_filter f;
            f.kinds       = body_kinds( kinds[i % 3] );
            f.except      = i % 2 == 0 ? no_body : i % bodies;
            f.group       = i / 3 % 3;
            const vec3 go = random_vec3( ask_rng ) * 12;

            const geo::shape_motion m     = geo::make_motion( s, go, random_vec3( ask_rng ) );
            const fp64              reach = i % 4 * 0.5;
            const still_answers     now   = ask( w, s, reach, go, m, f, scratch );
            if( round == 0 ) {
              then[i] = now;
              found += now.within_count > 0 && now.ray.slot != no_body ? 1 : 0;
            }
            changed += !same_answers( now, then[i] ) ? 1 : 0;
            wrong += !same_answers( ask( still, s, reach, go, m, f, scratch ), then[i] ) ? 1 : 0;
          }
          if( round == 0 ) {
            CHECK( changed == 0 );
            const shape was = shape_of( w.bodies[6] );
            for( uint32 i = 0; i < 10; ++i ) {
              step( w, nullptr, 1.0 / 60, o, scratch );
            }
            // an id goes both ways, and the caller's number with it
            const body_id seventh = id_of_body( still, 7 );
            CHECK( find_body( w, seventh ) == &w.bodies[7] );
            CHECK( find_body( still, seventh ) == &still.poses.bodies[7] );
            CHECK( find_body( still, seventh )->lasting_id == 1007 );
            remove_body( w, seventh );
            CHECK( find_body( w, seventh ) == nullptr );
            CHECK( find_body( still, seventh ) != nullptr ); // it was there then
            const body_id later = add_body( w, k.s[0], 1, scratch );
            CHECK( later.slot == 7 );
            CHECK( find_body( still, later ) == nullptr );
            CHECK( find_body( still, body_id{ 3, 0 } ) == nullptr ); // a free slot, a zeroed id
            CHECK( find_body( still, body_id{ 9999, 1 } ) == nullptr );
            remove_body( w, later );
            const shape is = shape_of( still, 6 );
            CHECK( is.position == was.position );
            CHECK( is.rotation == was.rotation );
            CHECK( is.core.type == was.core.type );
            CHECK( still.poses.bodies[3].generation == 0 );
          }
        }
        CHECK( wrong == 0 );
        CHECK( found > 20 );
        CHECK( changed > 50 );

        // its poses are those that are drawn between
        still_world after = make_still_world( bodies, memory );
        copy_world( w, after );
        const pose half = pose_between( still.poses, after.poses, 6, 0.5 );
        const vec3 mid  = ( still.poses.bodies[6].at.position + w.bodies[6].position ) * 0.5;
        CHECK( len( half.position - mid ) < 1e-12 );
      }
    }
  } // namespace physics_test
} // namespace styx
