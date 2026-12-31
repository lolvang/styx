#pragma once
#include <cmath>
#include <cstring>

namespace styx {
  namespace physics_test {
    // A world with all it needs to be stepped.
    struct soft_scene {
      mem::growing_arena memory, scratch;
      contact_arenas     contacts;
      world              w;
      contact_options    found;
      soft_options       soft;
      fp64               dt = 1.0 / 60;

      explicit soft_scene( uint32 bodies )
      : memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 28 ),
        w( make_world( bodies, 0, memory, contacts.a, contacts.b, contacts.resting ) ) {}

      body &add( const shape &s, fp64 density ) {
        return *find_body( w, add_body( w, s, density, scratch ) );
      }
      void add_ground() {
        add( geo::make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 50, 0.5, 50 ) ), 0 );
      }
      void step( uint32 steps ) {
        for( uint32 i = 0; i < steps; ++i ) {
          const usize mark = scratch.pos();
          find_contacts( w, find_pairs( w, found.reach, 0, scratch ), found, 0, scratch );
          soft_step( w, dt, soft, scratch );
          scratch.pop( scratch.pos() - mark );
        }
      }
    };

    // The momentum, and the spin about the origin.
    struct momentum {
      vec3 along, about;
    };
    inline momentum momentum_of( const world &w ) {
      momentum m{ vec3( 0, 0, 0 ), vec3( 0, 0, 0 ) };
      for( uint32 i = 0; i < w.body_count; ++i ) {
        const body &b = w.bodies[i];
        if( b.inverse_mass > 0 ) {
          const vec3 p    = b.velocity / b.inverse_mass;
          const vec3 turn = b.inertia_local * rotate( b.angular_velocity, conj( b.rotation ) );
          m.along         = m.along + p;
          m.about         = m.about + cross( b.position, p ) + rotate( turn, b.rotation );
        }
      }
      return m;
    }

    TEST_CASE( "physics_soft_step_falls" ) {
      soft_scene s( 4 );
      s.soft.substeps = 5;
      body &ball      = s.add( geo::make_sphere( vec3( 0, 100, 0 ), 0.5 ), 1000 );
      body &still     = s.add( geo::make_sphere( vec3( 9, 100, 0 ), 0.5 ), 0 );
      ball.velocity   = vec3( 2, 0, 0 );
      s.step( 60 );
      // implicit Euler's fall over 300 substeps
      CHECK( std::fabs( ball.position.x - 2 ) < 1e-12 );
      CHECK( std::fabs( ball.position.y - ( 100 - 5 * ( 1 + 1.0 / 300 ) ) ) < 1e-10 );
      CHECK( std::fabs( ball.velocity.y + 10 ) < 1e-12 );
      CHECK( len( still.position - vec3( 9, 100, 0 ) ) == 0 );
    }

    TEST_CASE( "physics_soft_step_stack_stands" ) {
      for( uint32 lanes = 4; lanes <= 8; lanes += 4 ) {
        soft_scene s( 8 );
        s.soft.lanes = lanes;
        s.add_ground();
        for( uint32 i = 0; i < 5; ++i ) {
          s.add( geo::make_box( vec3( 0, i + 0.5, 0 ), quat::identity(), vec3( 0.5 ) ), 1000 );
        }
        s.step( 90 );
        fp64 moved = 0, speed = 0;
        for( uint32 i = 1; i < 6; ++i ) {
          const body &b = s.w.bodies[i];
          moved         = std::fmax( moved, len( b.position - vec3( 0, i - 0.5, 0 ) ) );
          speed         = std::fmax( speed, len( b.velocity ) + len( b.angular_velocity ) );
        }
        CHECK( moved < 0.005 );
        CHECK( speed < 1e-3 );
        // each contact carries the boxes above it: 10,000 N each, for a sixtieth of a second
        REQUIRE( s.w.contacts.count == 5 );
        for( uint32 i = 0; i < 5; ++i ) {
          fp64 total = 0, given = 0;
          for( uint32 k = 0; k < s.w.contacts.keys[i].count; ++k ) {
            total += s.w.contacts.impulses[i].normal[k];
            given += s.w.contacts.blows[i].given[k];
          }
          const fp64 weight = ( 5 - i ) * 10000.0 / 60;
          CHECK( std::fabs( total - weight ) < 0.01 * weight );
          CHECK( std::fabs( given - weight ) < 0.01 * weight );
        }
      }
    }

    // A box slides v^2 / ( 2 mu g ), and stays on a slope below the friction's angle.
    TEST_CASE( "physics_soft_step_friction" ) {
      soft_scene s( 3 );
      s.add_ground();
      body &box = s.add(
        geo::make_box( vec3( 0, 0.25, 0 ), quat::identity(), vec3( 0.5, 0.25, 0.5 ) ), 1000
      );
      box.velocity = vec3( 3, 0, 0 );
      s.step( 60 );
      const fp64 expected = 9 / ( 2 * 0.6 * 10 );
      CHECK( std::fabs( box.position.x - expected ) < 0.02 * expected );
      CHECK( std::fabs( box.position.z ) < 1e-3 );
      const fp64 at = box.position.x;
      s.w.gravity   = vec3( 5, -10, 0 );
      s.step( 30 );
      CHECK( std::fabs( box.position.x - at ) < 2e-3 );
      s.w.gravity = vec3( 8, -10, 0 );
      s.step( 30 );
      CHECK( box.position.x - at > 0.1 );
    }

    TEST_CASE( "physics_soft_step_keeps_momentum" ) {
      soft_scene       s( 8 );
      split_mix::Rng64 rng( 8 );
      s.w.gravity = vec3( 0, 0, 0 );
      for( uint32 i = 0; i < 8; ++i ) {
        const vec3 corner( i & 1 ? 1 : -1, i & 2 ? 1 : -1, i & 4 ? 1 : -1 );
        body &b = s.add( geo::make_box( corner, random_turn( rng ), vec3( 0.6, 0.4, 0.5 ) ), 100 );
        b.velocity         = corner * -2.0 + random_vec3( rng );
        b.angular_velocity = random_vec3( rng );
        b.restitution      = 0.3;
      }
      const momentum before = momentum_of( s.w );
      uint32         met    = 0;
      for( uint32 i = 0; i < 40; ++i ) {
        s.step( 1 );
        met += s.w.contacts.count;
      }
      const momentum after = momentum_of( s.w );
      CHECK( met > 50 );
      CHECK( len( after.along - before.along ) < 1e-9 );
      // each contact pushes both bodies at one point; what is left is the rotations' own step
      CHECK( len( after.about - before.about ) < 5 );
    }

    TEST_CASE( "physics_soft_step_bounces" ) {
      soft_scene s( 3 );
      s.add_ground();
      body &ball       = s.add( geo::make_sphere( vec3( 0, 0.52, 0 ), 0.5 ), 1000 );
      ball.restitution = 0.5;
      ball.velocity    = vec3( 0, -4, 0 );
      s.step( 3 );
      CHECK( ball.velocity.y > 1.5 );
      CHECK( ball.velocity.y < 2.1 );
      // slower than the threshold it stays
      ball.position = vec3( 0, 0.5, 0 );
      ball.velocity = vec3( 0, -0.5, 0 );
      s.step( 3 );
      CHECK( std::fabs( ball.velocity.y ) < 0.05 );
    }

    // A cylinder on its side rolls on, and with rolling resistance stops.
    // Round bodies that roll fast stay on the ground: a contact point doesn't turn up their sides.
    TEST_CASE( "physics_soft_step_fast_wheels" ) {
      const quat       across = quat::rotation_x( 1.5707963267948966 );
      const geo::shape round[3] =
        { geo::make_sphere( vec3( 0, 0.5, 0 ), 0.5 ),
          geo::make_segment( vec3( 0, 0.5, 0 ), across, 0.4, 0.5 ),
          geo::make_cylinder( vec3( 0, 0.5, 0 ), across, 0.2, 0.5 ) };
      for( const geo::shape &s_round : round ) {
        soft_scene s( 2 );
        s.add_ground();
        body &wheel            = s.add( s_round, 1000 );
        wheel.velocity         = vec3( 20, 0, 0 );
        wheel.angular_velocity = vec3( 0, 0, -40 );
        fp64 off               = 0;
        for( uint32 i = 0; i < 20; ++i ) {
          s.step( 1 );
          off = std::fmax( off, std::fabs( wheel.position.y - 0.5 ) );
        }
        CHECK( off < 1e-3 );
        CHECK( std::fabs( wheel.velocity.x - 20 ) < 0.05 );
      }
    }

    TEST_CASE( "physics_soft_step_rolling" ) {
      fp64 speed[2] = {};
      for( uint32 i = 0; i < 2; ++i ) {
        soft_scene s( 3 );
        s.add_ground();
        const quat side    = quat::rotation_x( 1.5707963267948966 );
        body      &c       = s.add( geo::make_cylinder( vec3( 0, 0.5, 0 ), side, 0.5, 0.5 ), 1000 );
        c.velocity         = vec3( 1, 0, 0 );
        c.angular_velocity = vec3( 0, 0, -2 );
        c.rolling          = i * 0.5;
        s.step( 60 );
        speed[i] = c.velocity.x;
        CHECK( std::fabs( c.velocity.x + 0.5 * c.angular_velocity.z ) < 0.02 );
        bool turned = false;
        for( uint32 k = 0; k < s.w.contacts.count; ++k ) {
          turned = turned || len( s.w.contacts.impulses[k].rolling ) > 0;
        }
        CHECK( turned == ( i == 1 ) );
      }
      CHECK( speed[0] > 0.95 );
      // the torque share x mu x N x 0.05, the lever's bound, slows it by torque / ( 1.5 m r )
      CHECK( std::fabs( speed[1] - ( 1 - 0.5 * 0.6 * 10 * 0.05 / ( 1.5 * 0.5 ) ) ) < 0.02 );
    }

    // No group holds a moving body twice, and no colour but the last, whose groups are solved one
    // by one: threads solve a colour's at the same time. Each contact is in one group, and a body
    // with more contacts than there are colours is still solved right.
    template <class F> inline void check_groups( soft_scene &s ) {
      const usize                mark  = s.scratch.pos();
      const ph::wide_contacts<F> c     = ph::group_contacts<F>( s.w, s.scratch );
      uint32                    *seen  = s.scratch.push_array_zeroed<uint32>( s.w.contacts.count );
      uint32                     twice = 0, wrong = 0;
      for( uint32 g = 0; g < c.count; ++g ) {
        const ph::wide_contact<F> &r = c.items[g];
        for( uint32 i = 0; i < F::width; ++i ) {
          if( r.source[i] == no_contact ) {
            continue;
          }
          ++seen[r.source[i]];
          for( uint32 j = 0; j < i; ++j ) {
            const bool a = r.a[i]->inverse_mass > 0 && ( r.a[i] == r.a[j] || r.a[i] == r.b[j] );
            const bool b = r.b[i]->inverse_mass > 0 && ( r.b[i] == r.a[j] || r.b[i] == r.b[j] );
            twice += r.source[j] != no_contact && ( a || b ) ? 1 : 0;
          }
        }
      }
      for( uint32 i = 0; i < s.w.contacts.count; ++i ) {
        wrong += seen[i] == 1 ? 0 : 1;
      }
      uint32 *had = s.scratch.push_array_zeroed<uint32>( s.w.body_count ); // the last colour + 1
      for( uint32 colour = 0; colour < ph::colour_count; ++colour ) {
        for( uint32 g = c.from[colour]; g < c.from[colour + 1]; ++g ) {
          for( uint32 i = 0; i < 2 * F::width; ++i ) {
            const ph::wide_contact<F> &r    = c.items[g];
            const uint32               lane = i % F::width;
            const uint32               slot = i < F::width ? r.at_a[lane] : r.at_b[lane];
            if( r.source[lane] != no_contact && s.w.bodies[slot].inverse_mass > 0 ) {
              twice += had[slot] == colour + 1 ? 1 : 0;
              had[slot] = colour + 1;
            }
          }
        }
      }
      CHECK( c.from[ph::colour_count + 1] == c.count );
      CHECK( twice == 0 );
      CHECK( wrong == 0 );
      s.scratch.pop( s.scratch.pos() - mark );
    }

    TEST_CASE( "physics_soft_step_more_contacts_than_colours" ) {
      soft_scene s( 90 );
      s.add_ground();
      body &plate =
        s.add( geo::make_box( vec3( 0, 0.5, 0 ), quat::identity(), vec3( 5, 0.5, 5 ) ), 1000 );
      for( uint32 i = 0; i < 81; ++i ) {
        const vec3 at( i % 9 - 4.0, 1.25, i / 9 - 4.0 );
        s.add( geo::make_box( at, quat::identity(), vec3( 0.25 ) ), 1000 );
      }
      s.step( 20 );
      REQUIRE( s.w.contacts.count == 82 );
      check_groups<ph::f64x4>( s );
#if defined( VECMATH_HAS_AVX512 )
      check_groups<ph::f64x8>( s );
#endif
      fp64 off = std::fabs( plate.position.y - 0.5 );
      for( uint32 i = 2; i < s.w.body_count; ++i ) {
        off = std::fmax( off, std::fabs( s.w.bodies[i].position.y - 1.25 ) );
      }
      CHECK( off < 0.01 );
    }

    // Sleeping bodies are as static ones, and their contacts keep what they had. Scratch is given
    // back, and what it held before doesn't matter.
    TEST_CASE( "physics_soft_step_sleepers_and_scratch" ) {
      vec3 ended[2];
      for( uint32 run = 0; run < 2; ++run ) {
        soft_scene s( 6 );
        s.add_ground();
        body &low =
          s.add( geo::make_box( vec3( 0, 0.5, 0 ), quat::identity(), vec3( 0.5 ) ), 1000 );
        body &top =
          s.add( geo::make_box( vec3( 0.1, 1.5, 0 ), quat::identity(), vec3( 0.5 ) ), 1000 );
        s.step( 10 );
        s.w.gentle_speed          = 10; // so that the search lets it sleep on
        low.asleep                = true;
        low.inverse_mass          = 0;
        low.inverse_inertia_local = low.inverse_inertia = mat3( 0.0 );
        low.velocity = low.angular_velocity = vec3( 0, 0, 0 );
        const vec3  at                      = low.position;
        const usize mark                    = s.scratch.pos();
        find_contacts( s.w, find_pairs( s.w, s.found.reach, 0, s.scratch ), s.found, 0, s.scratch );
        REQUIRE( s.w.resting.held > 0 );
        const contact_impulse held = s.w.resting.items[0].contact.impulse;
        s.scratch.pop( s.scratch.pos() - mark );
        const usize bytes = 1 << 18;
        std::memset( s.scratch.push_bytes( bytes, 16 ), run == 0 ? 0 : 0xCD, bytes );
        s.scratch.pop( s.scratch.pos() - mark );
        soft_step( s.w, s.dt, s.soft, s.scratch );
        CHECK( s.scratch.pos() == mark );
        CHECK( s.w.resting.items[0].contact.impulse.normal[0] == held.normal[0] );
        CHECK( held.normal[0] > 0 );
        top.velocity = vec3( 0.5, 0, 0 );
        s.step( 10 );
        CHECK( len( low.position - at ) == 0 );
        ended[run] = top.position;
      }
      CHECK( len( ended[0] - ended[1] ) == 0 );
      CHECK( ended[0].x > 0.1 );
    }

    // A contact that a caller empties between the search and the step pushes nothing, and what
    // scratch held before doesn't matter, though the group that it is in has no point at all.
    TEST_CASE( "physics_soft_step_emptied_contact_and_scratch" ) {
      for( uint32 k = 0; k < 2; ++k ) {
        vec3 velocity[2], turning[2];
        for( uint32 run = 0; run < 2; ++run ) {
          soft_scene s( 2 );
          s.add_ground();
          body &ball    = s.add( geo::make_sphere( vec3( 0, 0.5, 0 ), 0.5 ), 1000 );
          ball.velocity = vec3( 1, -1, 0 );
          ball.rolling  = k * 0.5;
          find_contacts(
            s.w, find_pairs( s.w, s.found.reach, 0, s.scratch ), s.found, 0, s.scratch
          );
          REQUIRE( s.w.contacts.count == 1 );
          s.w.contacts.keys[0].count = 0;
          const usize mark           = s.scratch.pos();
          const usize bytes          = 1 << 18;
          std::memset( s.scratch.push_bytes( bytes, 16 ), run == 0 ? 0 : 0xFF, bytes );
          s.scratch.pop( s.scratch.pos() - mark );
          soft_step( s.w, s.dt, s.soft, s.scratch );
          velocity[run] = ball.velocity;
          turning[run]  = ball.angular_velocity;
        }
        CAPTURE( k );
        CHECK( std::isfinite( len( velocity[1] ) + len( turning[1] ) ) );
        CHECK( velocity[0] == velocity[1] );
        CHECK( turning[0] == turning[1] );
        CHECK( velocity[0].x == 1 ); // untouched but for gravity
      }
    }
  } // namespace physics_test
} // namespace styx
