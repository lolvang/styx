#pragma once
// The scenes: each a function that fills a stage, and what goes on in it besides the physics.
#include "../../src/styx.h"
#include "limbs.h"
#include "parts.h"
#include "roaming.h"
#include <cmath>

namespace scenes {
  using namespace styx;
  using geometric::shape;

  constexpr fp64 pi = 3.14159265358979323846;

  // Where the page looks from at first: at a point, from a distance (m), turned (radians) about the
  // vertical and up from level.
  struct camera {
    vec3 at;
    fp64 distance, yaw, pitch;
  };

  // A figure's bodies, those in pairs with the one at -z first, and its joints.
  struct figure_parts {
    physics::body_id  pelvis, chest, head;
    physics::body_id  upper[2], lower[2], thigh[2], shin[2];
    physics::joint_id waist, neck, shoulder[2], elbow[2], hip[2], knee[2];
  };

  // Where a jumping dancer is in its jump, by what its body does and not by the clock.
  enum jump_phase : uint8 { phase_floor, phase_push, phase_air, phase_landing };
  struct jumper {
    jump_phase phase;
    fp64       last;   // the jump it pushed off for last, -1 before the first
    fp64       height; // m: where the hips are led on the floor, or how low a landing takes them
    fp64       rise;   // m/s: how fast they are led, or m/s^2: how hard a landing brakes
  };

  struct stage;
  // How far a scene has got, one number to compare the runs by.
  struct progress {
    const char *name;
    fp64 ( *count )( stage &s );
  };

  struct stage {
    mem::arena_ref              arena, scratch, grid_memory, swapped;
    physics::world              w;
    split_mix::Rng64            rng;
    fp64                        seconds; // how long it runs, with time to fall asleep
    camera                      view;
    uint32                      gate; // a static body's slot, removed at gate_time; or no_body
    fp64                        gate_time;
    uint32                      hook; // a static body's slot, drawn away from hook_time; or no_body
    fp64                        hook_time;
    vec3                        blast; // where a charge goes off at blast_time, s, or 0 for none
    fp64                        blast_time;
    fp64                        attraction; // above 0, m^3/(kg s^2): every body pulls every other
    physics::joint_id           strings[2 * dance_points]; // the springs that pull the dancers
    uint32                      string_count;
    physics::joint_id           grips[dance_grip_count]; // where the dancers hold each other
    bool                        holds[dance_grip_count];
    figure_parts                dancers[2];
    jumper                      jumpers[2];
    bool                        jumping; // whether the dancers' own legs carry them now
    fp64                        clock;   // s, how far the strings have been played
    bool                        sleep;
    const geometric::hull_data *rock[12]; // shared by all rocks
    progress                    done;
    roaming                    *trip;        // where only a part of the world is loaded, or null
    vec3                       *start;       // per slot, where it was when all was built
    uint32                      tracked[32]; // the slots that done counts by, where it needs any
    uint32                      tracked_count;
    uint8                      *colour; // per slot, 0 to 6: which of the page's colours
    thr::worker *threads;               // whose pool the steps may use, or null: all on this thread

    stage(
      mem::arena_ref memory, mem::arena_ref temporary, mem::arena_ref contacts_a,
      mem::arena_ref contacts_b, mem::arena_ref resting, mem::arena_ref cells, mem::arena_ref swaps
    )
    : arena( memory ), scratch( temporary ), grid_memory( cells ), swapped( swaps ),
      w( physics::make_world( 2000, 1000, memory, contacts_a, contacts_b, resting ) ), rng( 12345 ),
      seconds( 15 ), view{ vec3( 0, 0, 0 ), 20, 0, 0 }, gate( physics::no_body ), gate_time( 0 ),
      hook( physics::no_body ), hook_time( 0 ), blast( 0, 0, 0 ), blast_time( 0 ), attraction( 0 ),
      string_count( 0 ), holds{}, jumpers{}, jumping( false ), clock( 0 ), sleep( true ),
      done{ nullptr, nullptr }, trip( nullptr ), start( memory.push_array_zeroed<vec3>( 2000 ) ),
      tracked_count( 0 ), colour( memory.push_array_zeroed<uint8>( 2000 ) ), threads( nullptr ) {
      for( const geometric::hull_data *&r : rock ) { // 14 points about 0.5 m from the middle
        vec3 points[14];
        for( vec3 &p : points ) {
          do {
            p.x = rng.drand( -1, 1 );
            p.y = rng.drand( -1, 1 );
            p.z = rng.drand( -1, 1 );
          } while( len( p ) < 0.1 || len( p ) > 1 );
          p = p * ( rng.drand( 0.42, 0.55 ) / len( p ) );
        }
        r = geometric::make_hull_data( points, 14, arena, scratch ).hull;
      }
    }

    physics::body &at( physics::body_id id ) { return *physics::find_body( w, id ); }

    physics::body_id add( const shape &s, fp64 density, uint32 paint = 0 ) {
      const physics::body_id id = physics::add_body( w, s, density, scratch );
      colour[id.slot]           = uint8( paint );
      return id;
    }
    physics::body_id box( const vec3 &p, const vec3 &half, fp64 density, uint32 paint = 0 ) {
      return add( geometric::make_box( p, quat::identity(), half ), density, paint );
    }
    physics::body_id box(
      const vec3 &p, const quat &q, const vec3 &half, fp64 density, uint32 paint = 0
    ) {
      return add( geometric::make_box( p, q, half ), density, paint );
    }
    physics::body_id add(
      const geometric::shape &c, const vec3 &p, const quat &q, fp64 density, uint32 paint
    ) {
      const geometric::shape at = { p, q, c.core };
      const physics::body_id id = physics::add_body( w, at, density, scratch );
      colour[id.slot]           = uint8( paint );
      return id;
    }
    void ground() { box( vec3( 0, -1, 0 ), vec3( 150, 1, 150 ), 0 ); }

    physics::joint_id hinge(
      physics::body_id a, physics::body_id b, const vec3 &p, const vec3 &axis, fp64 lower,
      fp64 upper, fp64 friction = 0
    ) {
      const physics::joint_id id = physics::add_hinge( w, a, b, p, axis );
      physics::joint         &j  = *physics::find_joint( w, id );
      j.limit                    = true;
      j.lower                    = lower;
      j.upper                    = upper;
      j.friction                 = friction;
      return id;
    }
    // A ball joint that holds b's axis within `tilt` of `middle`, which a carries, and its twist
    // within `twist` either way.
    physics::joint_id ball(
      physics::body_id a, physics::body_id b, const vec3 &p, const vec3 &axis, const vec3 &middle,
      fp64 tilt, fp64 twist, fp64 friction
    ) {
      const physics::joint_id id = physics::add_ball( w, a, b, p, axis, middle );
      physics::joint         &j  = *physics::find_joint( w, id );
      j.limit = j.tilt_limit = true;
      j.lower                = -twist;
      j.upper                = twist;
      j.most_tilt            = tilt;
      j.friction             = friction;
      return id;
    }
    // A motor on a hinge: to a speed, rad/s, with the torque that brings its second body alone
    // there at `most` rad/s^2.
    void turn( physics::joint_id hinge, fp64 speed, fp64 most ) {
      physics::joint &j = *physics::find_joint( w, hinge );
      j.motor_speed     = speed;
      j.friction        = most * dot( j.axis_b, w.bodies[j.b].inertia_local * j.axis_b );
    }
  };

  // ---- How far each scene has got ----

  // Bodies that move, sleeping or not; the scenes' colour 3 is what does the work: balls, rotors.
  inline bool is_loose( const stage &s, uint32 slot ) {
    return s.w.bodies[slot].used && !physics::is_static( s.w.bodies[slot] ) && s.colour[slot] != 3;
  }
  inline fp64 bricks_moved( stage &s ) {
    uint32 count = 0;
    for( uint32 i = 0; i < s.w.body_count; ++i ) {
      count += is_loose( s, i ) && len( s.w.bodies[i].position - s.start[i] ) > 0.5 ? 1 : 0;
    }
    return count;
  }
  inline fp64 things_moved( stage &s ) { // in memory or not
    uint32 count = 0;
    for( uint32 i = 0; i < s.trip->total; ++i ) {
      const bool loose = s.colour[i] != 3 && s.colour[i] != 6;
      count += loose && len( s.trip->seen[i].position - s.start[i] ) > 0.5 ? 1 : 0;
    }
    return count;
  }
  inline fp64 fallen( stage &s ) {
    uint32 count = 0;
    for( uint32 i = 0; i < s.w.body_count; ++i ) {
      const bool moves = !physics::is_static( s.w.bodies[i] );
      count += moves && s.w.bodies[i].position.y < s.start[i].y - 0.08 ? 1 : 0;
    }
    return count;
  }
  inline fp64 rocks_down( stage &s ) {
    uint32 count = 0;
    for( uint32 i = 0; i < s.w.body_count; ++i ) {
      count += is_loose( s, i ) && s.start[i].x < 15 && s.w.bodies[i].position.x > 14.6 ? 1 : 0;
    }
    return count;
  }
  inline fp64 metres_driven( stage &s ) {
    fp64 sum = 0;
    for( uint32 i = 0; i < s.tracked_count; ++i ) {
      sum += s.w.bodies[s.tracked[i]].position.x - s.start[s.tracked[i]].x;
    }
    return sum / s.tracked_count;
  }
  inline fp64 figures_down( stage &s ) {
    uint32 count = 0;
    for( uint32 i = 0; i < s.tracked_count; ++i ) {
      count += s.w.bodies[s.tracked[i]].position.x > 9 ? 1 : 0;
    }
    return count;
  }
  // How far the two sides of all joints are apart, in all; springs are meant to be.
  inline fp64 mm_of_gaps( stage &s ) {
    fp64 sum = 0;
    for( uint32 i = 0; i < s.w.joint_count; ++i ) {
      const physics::joint &j = s.w.joints[i];
      if( j.used && !( j.hertz > 0 ) ) {
        const physics::body &a = s.w.bodies[j.a], &b = s.w.bodies[j.b];
        sum += 1000 * len(
                        a.position + rotate( j.local_a, a.rotation ) - b.position -
                        rotate( j.local_b, b.rotation )
                      );
      }
    }
    return sum;
  }
  inline fp64 metres_out( stage &s ) {
    fp64   sum   = 0;
    uint32 count = 0;
    for( uint32 i = 0; i < s.w.body_count; ++i ) {
      if( is_loose( s, i ) ) {
        sum += len( vec3( s.w.bodies[i].position.x, 0, s.w.bodies[i].position.z ) );
        ++count;
      }
    }
    return sum / count;
  }
  inline physics::joint &string_of( stage &s, uint32 dancer, uint32 point ) {
    return *physics::find_joint( s.w, s.strings[dancer * dance_points + point] );
  }
  inline fp64 mm_off( stage &s ) {
    fp64 sum = 0;
    for( uint32 dancer = 0; dancer < 2; ++dancer ) {
      const dance_targets to = targets_at( s.clock, dancer );
      for( uint32 i = 0; i < dance_points; ++i ) {
        const physics::joint &j = string_of( s, dancer, i );
        const physics::body  &b = s.w.bodies[j.b];
        sum += 1000 * len( b.position + rotate( j.local_b, b.rotation ) - to.p[i] );
      }
    }
    return sum / s.string_count;
  }
  inline fp64 clumps_of_five( stage &s ) {
    const usize         mark   = s.scratch.pos();
    algo::disjoint_sets clumps = algo::make_disjoint_sets( s.w.body_count, s.scratch );
    for( uint32 i = 0; i < s.w.contacts.count; ++i ) {
      const physics::contact_key &c = s.w.contacts.keys[i];
      if( c.count > 0 && s.w.contacts.manifolds[i].points[0].distance < 0.005 ) {
        algo::join( clumps, c.a, c.b );
      }
    }
    algo::flatten( clumps );
    uint32 *size  = s.scratch.push_array_zeroed<uint32>( s.w.body_count );
    uint32  count = 0;
    for( uint32 i = 0; i < s.w.body_count; ++i ) {
      count += ++size[clumps.root[i]] == 5 ? 1 : 0;
    }
    s.scratch.pop( s.scratch.pos() - mark );
    return count;
  }

  // ---- What goes on besides the physics, before each step ----

  // Newton's attraction, each body with each other. The world knows one gravity for all, so this
  // changes the velocities, as any force of a caller's does.
  inline void attract( stage &s, fp64 dt ) {
    physics::world &w     = s.w;
    const usize     mark  = s.scratch.pos();
    const uint32    count = w.body_count;
    vec3           *pull  = s.scratch.push_array_zeroed<vec3>( count );
    for( uint32 i = 0; i < count; ++i ) {
      const physics::body &a = w.bodies[i];
      if( a.inverse_mass == 0 ) {
        continue;
      }
      for( uint32 j = i + 1; j < count; ++j ) {
        const physics::body &b = w.bodies[j];
        if( b.inverse_mass == 0 ) {
          continue;
        }
        const vec3 d     = b.position - a.position;
        const fp64 d2    = dot( d, d ) + 0.01;
        const vec3 force = d / ( d2 * std::sqrt( d2 ) );
        pull[i] += force / b.inverse_mass;
        pull[j] -= force / a.inverse_mass;
      }
    }
    for( uint32 i = 0; i < count; ++i ) {
      w.bodies[i].velocity += pull[i] * ( s.attraction * dt );
    }
    s.scratch.pop( s.scratch.pos() - mark );
  }

  constexpr fp64 string_hertz = 8;

  // Moves the points that the dancers' springs pull to. A spring's damping holds against all speed
  // of the body it pulls, as it doesn't know that its other end moves too, and so lags behind by
  // 1 / ( pi hertz ) when damped critically: the points go ahead by that.
  inline void play_strings( stage &s, fp64 time ) {
    for( uint32 dancer = 0; dancer < 2; ++dancer ) {
      const dance_targets to = targets_at( time + 1 / ( pi * string_hertz ), dancer );
      for( uint32 i = 0; i < dance_points; ++i ) {
        physics::joint &j = string_of( s, dancer, i );
        j.local_a         = to.p[i] - s.w.bodies[j.a].position;
        j.hertz           = s.jumping ? 1e-3 : string_hertz;
      }
    }
    for( uint32 i = 0; i < dance_grip_count; ++i ) {
      const dance_grip &g   = dance_grips[i];
      physics::joint   &his = string_of( s, 0, g.his ), &hers = string_of( s, 1, g.hers );
      const bool        held = is_held( i, time );
      if( held && !s.holds[i] ) {
        const uint32 a = his.b, b = hers.b; // the strings hold their bodies as b
        // Held at their surfaces, so that they don't overlap when they let go: the hands at the
        // fingertips, 45 mm on from where the string is tied, and the hips at their ends.
        const fp64 tip  = len( his.local_b );
        const vec3 on_a = his.local_b * ( 1 + 0.045 / tip );
        const vec3 on_b = hers.local_b * ( g.hers < point_head ? 0.21 / 0.09 : 1 + 0.045 / tip );
        s.grips[i]      = physics::add_spring(
          s.w, physics::id_of_body( s.w, a ), physics::id_of_body( s.w, b ), s.w.bodies[a].position,
          string_hertz, 1
        );
        physics::joint &grip = *physics::find_joint( s.w, s.grips[i] );
        // the forearms are light, so a spring as soft as the strings lets go of a flying partner
        grip.hertz   = s.jumping ? 40 : string_hertz;
        grip.local_a = on_a;
        grip.local_b = on_b;
      } else if( !held && s.holds[i] ) {
        physics::remove_joint( s.w, s.grips[i] );
      }
      s.holds[i] = held;
      if( held ) { // next to no string: the grip leads it
        string_of( s, g.leads_him ? 0 : 1, g.leads_him ? g.his : g.hers ).hertz = 1e-3;
      }
    }
  }

  // ---- Jumping ----

  // The dancers' muscles: how soon they follow, s, and what a shoulder can do, N m. Two who swing
  // around each other in the air pull with more than 600 N, and arms that give way tip them over.
  // The legs' strength comes with the jump, and is more than a person's, as they have no ankles.
  constexpr fp64 muscle_time = 0.04;
  constexpr fp64 arm_torque  = 250;

  // B's rotation in A's frame, or a hinge's angle.
  inline void flex( stage &s, physics::joint_id id, const quat &pose, fp64 angle, fp64 torque ) {
    physics::joint &j = *physics::find_joint( s.w, id );
    j.target_pose     = pose;
    j.target_angle    = angle;
    j.target_time     = muscle_time;
    j.friction        = torque;
  }
  inline void relax( stage &s, physics::joint_id id, fp64 friction ) {
    physics::joint &j = *physics::find_joint( s.w, id );
    j.target_time     = 0;
    j.friction        = friction;
  }

  // The figure's joints to the pose that has its points where these are. They follow muscle_time
  // late, so give them points as far ahead.
  inline void pose_figure( stage &s, uint32 dancer, const dance_targets &points, fp64 legs ) {
    const figure_parts &f     = s.dancers[dancer];
    const limb_pose     to    = limbs_of( points );
    const quat          lying = quat::rotation_x( -pi / 2 ), as_built = quat::identity();
    flex( s, f.waist, lying * to.chest, 0, 300 );
    flex( s, f.neck, to.head, 0, 30 );
    for( uint32 i = 0; i < 2; ++i ) {
      flex( s, f.shoulder[i], to.upper[i], 0, arm_torque );
      flex( s, f.elbow[i], as_built, to.elbow[i], 0.7 * arm_torque );
      flex( s, f.hip[i], lying * to.thigh[i], 0, legs );
      flex( s, f.knee[i], as_built, to.knee[i], legs );
    }
  }
  inline void relax_figure( stage &s, uint32 dancer ) {
    const figure_parts &f = s.dancers[dancer];
    relax( s, f.waist, 12 );
    relax( s, f.neck, 3 );
    for( uint32 i = 0; i < 2; ++i ) {
      relax( s, f.shoulder[i], 2 );
      relax( s, f.elbow[i], 1.5 );
      relax( s, f.hip[i], 8 );
      relax( s, f.knee[i], 4 );
    }
  }

  struct mass_point {
    vec3 at, velocity;
    fp64 mass;
  };
  inline mass_point middle_of( const stage &s, uint32 dancer ) {
    const uint32 first = s.dancers[dancer].pelvis.slot;
    mass_point   m     = { vec3( 0, 0, 0 ), vec3( 0, 0, 0 ), 0 };
    for( uint32 i = first; i < first + 11; ++i ) {
      const physics::body &b = s.w.bodies[i];
      m.at += b.position / b.inverse_mass;
      m.velocity += b.velocity / b.inverse_mass;
      m.mass += 1 / b.inverse_mass;
    }
    m.at       = m.at / m.mass;
    m.velocity = m.velocity / m.mass;
    return m;
  }
  // How high the lowest foot's end is over where it stands, m.
  inline fp64 feet_over( stage &s, uint32 dancer ) {
    fp64 low = 9;
    for( uint32 i = 0; i < 2; ++i ) {
      const physics::body &b = s.at( s.dancers[dancer].shin[i] );
      low = std::fmin( low, ( b.position + rotate( vec3( 0, -0.16, 0 ), b.rotation ) ).y - 0.06 );
    }
    return low;
  }
  inline bool stands( stage &s, uint32 dancer ) { return feet_over( s, dancer ) < 0.015; }

  // v, shortened to a length of most.
  inline vec3 held_to( const vec3 &v, fp64 most ) {
    const fp64 l = len( v );
    return l > most ? v * ( most / l ) : v;
  }

  // The direction that a frame faces, radians about the vertical.
  inline fp64 facing_of( const quat &q ) {
    const vec3 ahead = rotate( vec3( 1, 0, 0 ), q );
    return std::atan2( -ahead.z, ahead.x );
  }
  inline fp64 pelvis_facing( stage &s, uint32 dancer ) {
    return facing_of( s.at( s.dancers[dancer].pelvis ).rotation * quat::rotation_x( -pi / 2 ) );
  }
  inline vec3 hips_at( const dance_targets &t ) {
    return ( t.p[point_hip] + t.p[point_hip + 1] ) * 0.5;
  }
  // How far the script turns a dancer from one time to a later, radians, more than half around or
  // not.
  inline fp64 scripted_turn( uint32 dancer, fp64 from, fp64 to ) {
    const couple_place a = place_at( beats_at( from ) ), b = place_at( beats_at( to ) );
    return b.heading + b.turn[dancer] - a.heading - a.turn[dancer];
  }

  // How the whole of a dancer spins about its middle: its angular momentum, and its inertia about a
  // level axis and about the vertical, near enough.
  struct whole_spin {
    vec3 momentum;
    fp64 level, upright;
  };
  inline whole_spin spin_of( const stage &s, uint32 dancer, const mass_point &m ) {
    const uint32 first = s.dancers[dancer].pelvis.slot;
    whole_spin   sum   = { vec3( 0, 0, 0 ), 0, 0 };
    for( uint32 i = first; i < first + 11; ++i ) {
      const physics::body &b    = s.w.bodies[i];
      const fp64           mass = 1 / b.inverse_mass;
      const vec3           r    = b.position - m.at;
      sum.momentum +=
        cross( r, b.velocity - m.velocity ) * mass +
        rotate( b.inertia_local * rotate( b.angular_velocity, conj( b.rotation ) ), b.rotation );
      sum.level += ( r.y * r.y + 0.01 ) * mass;
      sum.upright += ( r.x * r.x + r.z * r.z + 0.01 ) * mass;
    }
    return sum;
  }
  // Changes the speed and the spin of the whole of it, which bends no joint.
  inline void nudge(
    stage &s, uint32 dancer, const mass_point &m, const vec3 &push, const vec3 &turn
  ) {
    const uint32 first = s.dancers[dancer].pelvis.slot;
    for( uint32 i = first; i < first + 11; ++i ) {
      physics::body &b = s.w.bodies[i];
      b.velocity += push + cross( turn, b.position - m.at );
      b.angular_velocity += turn;
    }
  }

  // Two round feet can't balance a body, so while one is on the floor, something steadies it: a
  // level push on the whole of it towards where it should be, and a torque that brings its trunk
  // upright. Neither lifts it nor turns it to face anywhere.
  inline void steady( stage &s, uint32 dancer, fp64 time, fp64 dt ) {
    if( !stands( s, dancer ) ) {
      return;
    }
    constexpr fp64      w = 2 * pi * 1.5, tilt_w = 2 * pi * 2.5;          // critically damped
    constexpr fp64      most_push = 10, most_turn = 40, most_brake = 100; // m/s^2, rad/s^2
    const figure_parts &f    = s.dancers[dancer];
    const mass_point    m    = middle_of( s, dancer );
    const whole_spin    spin = spin_of( s, dancer, m );
    const dance_targets to = targets_at( time, dancer ), next = targets_at( time + 0.01, dancer );
    const vec3          here = hips_at( to ), there = hips_at( next );
    vec3 push = ( here - m.at ) * ( w * w ) + ( ( there - here ) / 0.01 - m.velocity ) * ( 2 * w );
    push.y    = 0;
    const vec3 trunk = s.at( f.head ).position - s.at( f.pelvis ).position;
    vec3 turn = cross( norm( trunk ), norm( to.p[point_head] - here ) ) * ( tilt_w * tilt_w ) -
                spin.momentum * ( 2 * tilt_w / spin.level );
    turn.y    = 0;
    turn      = held_to( turn, most_turn );
    // planted feet stop what spin a landing has left
    if( s.jumpers[dancer].phase != phase_push ) {
      turn.y =
        std::fmax( -most_brake, std::fmin( -spin.momentum.y / spin.upright * 25, most_brake ) );
    }
    nudge( s, dancer, m, held_to( push, most_push ) * dt, turn * dt );
  }

  // As its feet leave the floor a dancer gives itself what it can't get in the air: no tumbling,
  // and the level speed and the spin that take it to where the script lands, facing as it does
  // there, in the time that the legs' push will keep it up.
  inline void toe_off( stage &s, uint32 dancer, fp64 time ) {
    const fp64       t     = beats_at( time );
    const dance_move move  = dance_parts[part_at( t )].move;
    const bool       alone = move == move_leap;
    const flight     f     = flight_in( move, t );
    const fp64       lands = time + ( leaves + f.airborne - f.in ) * jump_beat;
    const mass_point m     = middle_of( s, dancer );
    const whole_spin spin  = spin_of( s, dancer, m );
    // until it is a little lower than now, as the knees give when it lands
    const fp64 rise   = std::fmax( m.velocity.y, 0.5 );
    const fp64 aloft  = ( rise + std::sqrt( rise * rise + 2 * 10 * 0.03 ) ) / 10;
    const fp64 behind = std::remainder(
      facing_of( hips_of( targets_at( time, dancer ) ) ) - pelvis_facing( s, dancer ), 2 * pi
    );
    // arms that fall out slow a leap's spin, and a pair loses a little to its hold
    const fp64 give  = alone ? 1.05 : 1.1;
    const fp64 left  = scripted_turn( dancer, time, lands ) + behind; // radians
    const vec3 there = hips_at( targets_at( lands, dancer ) );
    vec3       push  = ( there - m.at ) / aloft - m.velocity;
    if( !alone ) {
      // the two swing around the middle between them, held together by their hands
      const vec3 out = m.at - place_at( t ).middle;
      push           = cross( vec3( 0, left / aloft * give, 0 ), out ) - m.velocity;
    }
    push.y = 0;
    nudge( s, dancer, m, push, vec3( 0, left / aloft * give - spin.momentum.y / spin.upright, 0 ) );
    // A body with a knee drawn up isn't even around the vertical, so the spin alone makes it
    // tumble. Stop that, but for what brings a leaning trunk upright on the way.
    const figure_parts &parts = s.dancers[dancer];
    const vec3          trunk = norm( s.at( parts.head ).position - s.at( parts.pelvis ).position );
    const vec3          right = cross( trunk, vec3( 0, 1, 0 ) ) * ( 1 / aloft );
    for( uint32 round = 0; round < 2; ++round ) {
      const mass_point now       = middle_of( s, dancer );
      const whole_spin left_over = spin_of( s, dancer, now );
      vec3             turn      = right - left_over.momentum / left_over.level;
      turn.y                     = 0;
      nudge( s, dancer, now, vec3( 0, 0, 0 ), turn );
    }
  }

  // One dancer's jump. The clock says when to push off, and the rest is up to what the body does:
  // the legs drive the hips over the feet where those stand, and reach for the floor in the air by
  // how it flies, however high that is.
  inline void leap_off( stage &s, uint32 dancer, fp64 time, fp64 dt ) {
    constexpr fp64       standing = 0.885, off = 0.91; // m, of the hips
    jumper              &j      = s.jumpers[dancer];
    const fp64           t      = beats_at( time );
    const flight         f      = flight_in( dance_parts[part_at( t )].move, t );
    const fp64           speed  = std::sqrt( 2 * 10 * f.height ); // m/s, to leave with
    const mass_point     m      = middle_of( s, dancer );
    const physics::body &pelvis = s.at( s.dancers[dancer].pelvis );
    const bool           floor  = stands( s, dancer );
    const fp64           high   = pelvis.position.y;
    if( !s.jumping ) {
      j = jumper{ phase_floor, -1, high, 0 };
    }
    // The legs are all but straight as the feet touch, and give from there on. A step may already
    // have thrown the body up again, so go by how fast it fell before.
    const fp64 fall = j.phase == phase_air ? std::fmin( j.rise, m.velocity.y ) : 0;
    if( j.phase == phase_air ) {
      j.rise = fall;
    }
    if( fall < -0.5 && feet_over( s, dancer ) < 0.015 - 0.017 * fall ) {
      j.phase = phase_landing;
      // The legs brake the fall evenly, so they fold the more the faster it is: a hand's breadth or
      // two after these jumps, and all but wholly after a fall from 2.5 m.
      constexpr fp64 brakes = 25, folded = 0.4; // m/s^2, and m of the hips
      j.height = std::fmax( std::fmin( high, standing ) - fall * fall / ( 2 * brakes ), folded );
      j.rise   = std::fmax( fall * fall / ( 2 * std::fmax( high - j.height, 0.01 ) ), brakes );
    } else if( j.phase == phase_push && m.velocity.y > speed / 2 && ( high > off || !floor ) ) {
      j.phase       = phase_air;
      j.rise        = 0;
      jumper &other = s.jumpers[1 - dancer];
      if( dance_parts[part_at( t )].move == move_jump && other.phase == phase_push ) {
        // hand in hand they leave the floor together, as fast as the two are on average
        const uint32     partner = 1 - dancer;
        const mass_point his     = middle_of( s, partner );
        const vec3       even( 0, ( his.velocity.y - m.velocity.y ) / 2, 0 ), none( 0, 0, 0 );
        nudge( s, dancer, m, even, none );
        nudge( s, partner, his, even * -1.0, none );
        other.phase = phase_air;
        other.rise  = 0;
        toe_off( s, partner, time );
      }
      toe_off( s, dancer, time );
    } else if(
      j.phase != phase_air && j.phase != phase_push && f.in >= sinks && f.in < leaves &&
      j.last < f.jump
    ) {
      j.phase = phase_push;
      j.last  = f.jump;
    } else if( j.phase == phase_landing && ( high < j.height + 0.02 || pelvis.velocity.y > 0 ) ) {
      j.phase  = phase_floor;
      j.height = high;
      j.rise   = 0;
    }

    // the time on the script whose pose fits: in the air, the one as far through its flight
    fp64 seconds = time;
    if( j.phase == phase_air ) {
      const fp64 through = std::fmax( 0.0, std::fmin( 0.5 - 0.5 * m.velocity.y / speed, 1.0 ) );
      seconds += ( leaves + through * f.airborne - f.in ) * jump_beat;
    }
    dance_targets to    = targets_at( seconds + muscle_time, dancer );
    const vec3    hips  = ( to.p[point_hip] + to.p[point_hip + 1] ) * 0.5;
    const quat    level = hips_of( to );
    if( j.phase == phase_air ) {
      // the hips as they are, and the feet where they are to be under the body, were it upright
      const quat now   = pelvis.rotation * quat::rotation_x( -pi / 2 );
      const vec3 ahead = rotate( vec3( 1, 0, 0 ), now ), want = rotate( vec3( 1, 0, 0 ), level );
      const quat yaw =
        quat::rotation_y( std::atan2( -ahead.z, ahead.x ) - std::atan2( -want.z, want.x ) );
      const vec3 under( m.at.x + 0.08 * m.velocity.x, high, m.at.z + 0.08 * m.velocity.z );
      for( uint32 i = 0; i < 5; ++i ) {
        to.p[i] = pelvis.position + rotate( rotate( to.p[i] - hips, conj( level ) ), now );
      }
      for( uint32 i = point_foot; i < dance_points; ++i ) {
        to.p[i] = under + rotate( to.p[i] - hips, yaw );
      }
      pose_figure( s, dancer, to, f.legs );
      return;
    }

    fp64 lift = 0; // m/s, of the hips
    if( j.phase == phase_push ) {
      // hand in hand the two push as one, and the lower one catches up
      const bool pair  = dance_parts[part_at( t )].move == move_jump;
      const fp64 other = pair ? s.at( s.dancers[1 - dancer].pelvis ).position.y : high;
      const fp64 even  = ( high + other ) / 2;
      const fp64 share = std::fmax( 0.06, ( even - f.crouch ) / ( off - f.crouch ) );
      // more than it leaves with, as the legs lag, until the whole body is as fast as it needs to
      // be
      const fp64 more = m.velocity.y < speed ? 1.15 + 0.4 * share : 1;
      lift            = speed * std::sqrt( share ) * more + 15 * ( even - high );
    } else if( j.phase == phase_landing ) {
      lift = -std::sqrt( 2 * j.rise * std::fmax( high - j.height, 0.0 ) );
    } else {
      // up between the jumps, and down in time for the next, no faster than a body falls
      const fp64 left = ( f.in < sinks ? sinks - f.in :
                          f.last       ? 9 :
                                         f.bar + sinks - f.in ) *
                        jump_beat;
      const fp64 goal = left > 0.45 ? standing : f.crouch, w = 2 * pi * 2;
      const fp64 pull = ( goal - j.height ) * w * w - 2 * w * j.rise;
      j.rise += std::fmax( -8.0, std::fmin( pull, 8.0 ) ) * dt;
      j.height += j.rise * dt;
      lift = j.rise + 10 * ( j.height - high );
    }
    const vec3 later =
      pelvis.position + vec3( pelvis.velocity.x, lift, pelvis.velocity.z ) * muscle_time;
    for( vec3 &p : to.p ) {
      p += later - hips;
    }
    for( uint32 i = point_foot; i < dance_points; ++i ) {
      to.p[i].y = 0.06;
    }
    pose_figure( s, dancer, to, f.legs );
  }

  // The jumps are the dancers' own: their strings let go, and their joints push off from the floor.
  inline void jump( stage &s, fp64 time, fp64 dt ) {
    const bool jumping = is_jump( dance_parts[part_at( beats_at( time ) )].move );
    for( uint32 dancer = 0; dancer < 2; ++dancer ) {
      if( jumping ) {
        leap_off( s, dancer, time, dt );
        steady( s, dancer, time, dt );
      } else if( s.jumping ) {
        relax_figure( s, dancer );
      }
    }
    s.jumping = jumping;
  }

  // The loop that the journey's ball follows, m, its speed, m/s, and the hardest that its spin is
  // changed, rad/s^2.
  constexpr fp64 loop_radius = 20, loop_speed = 7, loop_spin_up = 25;

  // Turns the ball towards a point ahead on the loop. The ground's friction does the rest. For the
  // last seconds it brakes, so that all has come to rest at the end.
  inline void roll( stage &s, fp64 time, fp64 dt ) {
    physics::wake( s.w, s.trip->focus );
    physics::body &b     = s.at( s.trip->focus );
    const vec3     at    = b.position + moved_origin( *s.trip );
    const fp64     ahead = std::atan2( at.z, at.x ) + 0.3;
    vec3           way   = vec3( std::cos( ahead ), 0, std::sin( ahead ) ) * loop_radius - at;
    way.y                = 0;
    const fp64 speed     = time < s.seconds - 5 ? loop_speed / b.core.radius : 0;
    const vec3 to        = cross( vec3( 0, 1, 0 ), way * ( speed / std::fmax( len( way ), 0.1 ) ) );
    const vec3 change    = to - b.angular_velocity;
    const fp64 most = loop_spin_up * dt, asked = len( change );
    b.angular_velocity += asked > most ? change * ( most / asked ) : change;
  }

  // Throws every body away from the blast, the closest at up to 40 m/s. A caller's own push has to
  // wake what it pushes.
  inline void blow_up( stage &s ) {
    for( uint32 i = 0; i < s.w.body_count; ++i ) {
      if( !is_loose( s, i ) ) {
        continue;
      }
      const vec3 d = s.w.bodies[i].position - s.blast;
      physics::wake( s.w, physics::id_of_body( s.w, i ) );
      s.w.bodies[i].velocity += d * ( 40 / ( len( d ) * ( 1 + dot( d, d ) / 9 ) ) );
    }
  }

  // How the wrecking ball's hook is drawn away from the house, m/s and s: about as fast as the ball
  // swings back from its first hit, so that it goes along and hardly swings after.
  constexpr fp64 hook_speed = 2.5, hook_seconds = 4;

  // Returns true when it removed the gate.
  inline bool act( stage &s, fp64 time, fp64 dt ) {
    if( s.hook != physics::no_body && time >= s.hook_time && time < s.hook_time + hook_seconds ) {
      s.w.bodies[s.hook].position.x -= hook_speed * dt;
    }
    if( s.blast_time > 0 && time >= s.blast_time ) {
      blow_up( s );
      s.blast_time = 0;
    }
    if( s.trip != nullptr ) {
      roll( s, time, dt );
    }
    if( s.attraction > 0 ) {
      attract( s, dt );
    }
    if( s.string_count > 0 ) {
      s.clock = time + dt;
      jump( s, s.clock, dt );
      play_strings( s, s.clock );
    }
    if( s.gate != physics::no_body && time >= s.gate_time ) {
      const bool there = s.w.bodies[s.gate].used;
      physics::remove_body( s.w, physics::id_of_body( s.w, s.gate ) );
      return there;
    }
    return false;
  }

  // ---- The scenes ----

  // One course of bricks of 1 x 0.5 x 0.5 m round a house of 6 x 5 m, with a door in the front.
  inline void bricks( stage &s, fp64 y, uint32 course, bool door ) {
    const vec3 along( 0.5, 0.25, 0.25 ), side( 0.25, 0.25, 0.5 );
    const bool odd   = course % 2 == 1;
    const fp64 brick = 1800;
    for( int32 wall = -1; wall <= 1; wall += 2 ) {
      const bool front = wall == 1;
      for( uint32 i = 0; i < ( odd ? 5u : 6u ); ++i ) {
        const fp64 x      = i - ( odd ? 2.0 : 2.5 );
        const bool lintel = front && door && course == 4 && std::fabs( x ) < 2;
        const bool open   = front && door && course < 4 && std::fabs( x ) < 1.2;
        if( !open && !lintel ) {
          s.box( vec3( x, y, 2.25 * wall ), along, brick, course % 2 );
        } else if( open && odd && x != 0 ) {
          s.box( vec3( x > 0 ? 1.25 : -1.25, y, 2.25 ), side * vec3( 1, 1, 0.5 ), brick, 1 );
        }
      }
      if( front && door && course == 4 ) {
        s.box( vec3( 0, y, 2.25 ), vec3( 2, 0.25, 0.25 ), brick, 2 );
      }
      for( uint32 i = 0; i < ( odd ? 5u : 4u ); ++i ) {
        s.box( vec3( 2.75 * wall, y, i - ( odd ? 2.0 : 1.5 ) ), side, brick, course % 2 );
      }
    }
  }

  inline void wrecking_ball( stage &s ) {
    s.ground();
    fp64 y = 0;
    for( uint32 storey = 0; storey < 2; ++storey ) {
      for( uint32 c = 0; c < 8; ++c ) {
        bricks( s, y + 0.25, c, storey == 0 );
        y += 0.5;
      }
      for( uint32 i = 0; i < 6; ++i ) { // the floor's planks
        s.box( vec3( i - 2.5, y + 0.1, 0 ), vec3( 0.49, 0.1, 2.5 ), 600, 2 );
      }
      y += 0.2;
    }
    // eight links and the ball, held out level
    const vec3       hook( -4.2, 13, 0.4 );
    const vec3       down = vec3( -1, 0, 0 );
    const quat       turn = quat::rotation_z( std::atan2( -down.x, down.y ) );
    physics::body_id last = s.add( geometric::make_sphere( hook, 0.15 ), 0 );
    s.at( last ).group    = 1;
    s.hook                = last.slot;
    s.hook_time           = 3.5;
    for( uint32 i = 0; i < 8; ++i ) {
      const physics::body_id link =
        s.add( geometric::make_segment( hook + down * ( i + 0.5 ), turn, 0.4, 0.1 ), 7800, 3 );
      s.at( link ).group = 1;
      physics::add_ball( s.w, last, link, hook + down * fp64( i ) );
      last = link;
    }
    const physics::body_id ball =
      s.add( geometric::make_sphere( hook + down * 8.9, 0.9 ), 8000, 3 );
    s.at( ball ).group = 1;
    physics::add_ball( s.w, last, ball, hook + down * 8.0 );
    s.done    = progress{ "bricks moved", bricks_moved };
    s.view    = camera{ vec3( 0, 4, 0 ), 24, -0.6, 0.3 };
    s.seconds = 22;
  }

  // Two rows of dominoes wind out from the middle, each to ten pins.
  inline void dominoes( stage &s ) {
    s.ground();
    // smooth as real ones: with the default 0.6 the wave runs a third slower than any measured
    s.w.bodies[0].friction = 0.2;
    const fp64 apart = 0.55, winding = 1.5; // m between two dominoes, and two windings of one arm
    for( uint32 arm = 0; arm < 2; ++arm ) {
      fp64 angle = 2.2;
      vec3 p, ahead;
      for( uint32 i = 0; i < 150; ++i ) {
        const fp64 r    = winding * angle / pi;
        const fp64 turn = angle + arm * pi;
        const vec3 out( std::cos( turn ), 0, std::sin( turn ) );
        ahead                    = norm( vec3( -out.z, 0, out.x ) + out * ( winding / pi / r ) );
        p                        = out * r + vec3( 0, 0.5, 0 );
        const quat             q = quat::rotation_y( std::atan2( -ahead.z, ahead.x ) );
        const physics::body_id id =
          s.box( p, q, vec3( 0.08, 0.5, 0.25 ), 700, i % 10 == 9 ? 3 : arm );
        s.at( id ).friction = 0.2;
        if( i == 0 ) {
          s.at( id ).angular_velocity = cross( vec3( 0, 1, 0 ), ahead ) * 2; // tips over
          s.at( id ).velocity         = ahead;
        }
        angle += apart / r;
      }
      const vec3 across( -ahead.z, 0, ahead.x );
      for( uint32 row = 0; row < 4; ++row ) {
        for( uint32 k = 0; k <= row; ++k ) {
          const vec3 at = p + ahead * ( 0.7 + 0.45 * row ) + across * ( 0.5 * ( k - row * 0.5 ) );
          s.add( geometric::make_cylinder( at, quat::identity(), 0.5, 0.13 ), 700, 2 );
        }
      }
    }
    s.view    = camera{ vec3( 0, 0, 0 ), 22, 0.4, 0.85 };
    s.seconds = 28;
    s.done    = progress{ "fallen", fallen };
  }

  // A tetrahedron ahead of a truck whose chassis is at c, as wide as its wheels, whose two faces
  // throw what it meets up and to the sides. Its underside rises to the tip like a ski's: where a
  // bridge sags under the wheels, a lower tip digs in under the next plank.
  inline geometric::shape make_plow( stage &s, const vec3 &c ) {
    // c is 1.1 m up, and 1 when the springs carry it
    const vec3 points[4] = {
      c + vec3( 3.3, -0.3, 0 ),
      c + vec3( 2.1, -0.6, 1.2 ),
      c + vec3( 2.1, -0.6, -1.2 ),
      c + vec3( 2.1, 0.5, 0 ),
    };
    const geometric::hull_data_placed h =
      geometric::make_hull_data( points, 4, s.arena, s.scratch );
    return geometric::make_hull( h.centroid, quat::identity(), h.hull );
  }

  // A truck that drives along +x: a body of a chassis with a bed, a cab and maybe a plow, and four
  // wheels, each on an arm that a spring holds. `at` is the ground below the chassis' middle.
  inline void truck(
    stage &s, const vec3 &at, uint32 group, uint32 crates, fp64 speed, fp64 strength,
    bool plows = false
  ) {
    const vec3 c     = at + vec3( 0, 1.1, 0 );
    const quat level = quat::identity();
    shape      parts[6];
    parts[0] = geometric::make_box( c, level, vec3( 2.2, 0.15, 0.8 ) );
    parts[1] = geometric::make_box( c + vec3( 1.55, 0.75, 0 ), level, vec3( 0.6, 0.6, 0.8 ) );
    parts[2] = geometric::make_box( c + vec3( -0.65, 0.4, 0.76 ), level, vec3( 1.55, 0.25, 0.04 ) );
    parts[3] =
      geometric::make_box( c + vec3( -0.65, 0.4, -0.76 ), level, vec3( 1.55, 0.25, 0.04 ) );
    parts[4] = geometric::make_box( c + vec3( -2.16, 0.4, 0 ), level, vec3( 0.04, 0.25, 0.72 ) );
    if( plows ) {
      parts[5] = make_plow( s, c );
    }
    const fp64             densities[6] = { 700, 200, 400, 400, 400, 150 }; // kg/m^3
    const physics::body_id chassis      = s.add(
      geometric::make_combined( parts, plows ? 6 : 5, s.arena, s.scratch, densities ), 1, 3
    );
    s.at( chassis ).group = group;
    if( plows ) { // smooth, so that nothing is dragged along; the bed's sides hold the crates
      s.at( chassis ).friction = 0.05;
    }
    s.tracked[s.tracked_count++] = chassis.slot;
    for( uint32 i = 0; i < 4; ++i ) {
      const fp64 out = i % 2 == 0 ? 1 : -1;
      const vec3 hub = at + vec3( i < 2 ? 1.5 : -1.3, 0.52, 1.0 * out );
      // the arms lie between the wheels: one ahead of a front wheel would meet a hill before it
      const vec3             pivot( hub.x + ( i < 2 ? -0.7 : 0.7 ), hub.y + 0.2, 0.7 * out + at.z );
      const vec3             end( hub.x, hub.y, 0.7 * out + at.z ), arm = end - pivot;
      const physics::body_id lever = s.box(
        ( pivot + end ) * 0.5, quat::rotation_z( std::atan2( arm.y, arm.x ) ),
        vec3( len( arm ) / 2, 0.07, 0.07 ), 6000, 4
      );
      const physics::body_id wheel =
        s.add( geometric::make_cylinder( hub, quat::rotation_x( pi / 2 ), 0.15, 0.5 ), 500, 4 );
      s.at( lever ).group = s.at( wheel ).group = group;
      s.at( wheel ).friction                    = 1.2;
      s.hinge( chassis, lever, pivot, vec3( 0, 0, 1 ), -0.4, 0.4 );
      physics::add_ball( s.w, lever, wheel, hub );
      // The spring and the drive in one. The motor turns the wheel against the chassis, as one
      // there does through a shaft: one in the wheel would turn the arm, and tip the truck more
      // often.
      //
      // The spring is soft and well damped, as a stiff one tips the truck over on a bank. It pulls
      // from below the hub, so that the truck sinks only about 0.12 m and has way left before the
      // stops.
      const physics::joint_id drive =
        physics::add_hinge( s.w, chassis, wheel, hub, vec3( 0, 0, 1 ) );
      physics::joint &spring = *physics::find_joint( s.w, drive );
      spring.hertz           = 2.4;
      spring.damping_ratio   = 1.07;
      spring.local_a.y -= 0.275;
      s.turn( drive, -speed / 0.5, strength );
    }
    for( uint32 i = 0; i < crates; ++i ) {
      const vec3 p( -1.7 + 0.72 * ( i % 4 ), 0.46 + 0.6 * ( i / 8 ), ( i / 4 % 2 ) * 0.7 - 0.35 );
      s.box( c + p, vec3( 0.28 ), 300, i % 2 );
    }
  }

  inline fp64 hill( fp64 x, fp64 z ) {
    const fp64 in = x < 4 ? 0 : x < 14 ? ( x - 4 ) / 10 : 1; // level where the trucks start
    return in * ( 0.75 * std::sin( 0.55 * x + 0.25 * z ) + 0.3 * std::sin( 1.1 * z + 0.3 * x ) +
                  0.25 * std::sin( 1.5 * x - 0.6 * z ) );
  }

  // Hills of 1408 static hulls with three trucks driving over them.
  inline void hills( stage &s ) {
    const fp64 tile = 2, bottom = -3;
    s.box( vec3( 31, bottom - 0.5, -1 ), vec3( 60, 0.5, 30 ), 0 ); // for what falls off the edge
    for( uint32 i = 0; i < 44; ++i ) {
      for( uint32 k = 0; k < 16; ++k ) {
        const fp64 x = i * tile - 8, z = k * tile - 16;
        const vec2 corner[4] =
          { vec2( x, z ), vec2( x + tile, z ), vec2( x + tile, z + tile ), vec2( x, z + tile ) };
        for( uint32 half = 0; half < 2; ++half ) {
          vec3 points[6];
          for( uint32 j = 0; j < 3; ++j ) {
            const vec2 c      = corner[j == 0 ? 0 : j + half];
            points[2 * j]     = vec3( c.x, hill( c.x, c.y ), c.y );
            points[2 * j + 1] = vec3( c.x, bottom, c.y );
          }
          const geometric::hull_data_placed h =
            geometric::make_hull_data( points, 6, s.arena, s.scratch );
          s.add( geometric::make_hull( h.centroid, quat::identity(), h.hull ), 0 );
        }
      }
    }
    truck( s, vec3( 0, 0, -4.5 ), 1, 12, 5, 150 );
    truck( s, vec3( -3, 0, 0 ), 2, 0, 6, 150 );
    truck( s, vec3( 0, 0, 4.5 ), 3, 16, 4, 150 );
    s.done    = progress{ "mean metres driven", metres_driven };
    s.view    = camera{ vec3( 24, 0, 0 ), 42, 0.35, 0.45 };
    s.seconds = 14;
  }

  // A hanging bridge of planks between two cliffs, a load of crates on it and two trucks that plow
  // their way across.
  inline void bridge( stage &s ) {
    const fp64 span = 20, sag = 1.6;
    s.box( vec3( 0, -9, 0 ), vec3( 40, 1, 20 ), 0 );
    const physics::body_id left  = s.box( vec3( -span / 2 - 10, -4, 0 ), vec3( 10, 4, 5 ), 0 );
    const physics::body_id right = s.box( vec3( span / 2 + 20, -4, 0 ), vec3( 20, 4, 5 ), 0 );
    // points along a parabola, equally far from each other as the curve goes
    constexpr uint32 planks = 24, fine = 2400;
    vec3             joint[planks + 1];
    fp64             length = 0;
    for( uint32 pass = 0; pass < 2; ++pass ) {
      fp64   gone = 0;
      uint32 next = 0;
      vec3   last( -span / 2, -0.12, 0 );
      for( uint32 i = 0; i <= fine; ++i ) {
        const fp64 u = fp64( i ) / fine;
        const vec3 p( span * ( u - 0.5 ), -0.12 - 4 * sag * u * ( 1 - u ), 0 );
        gone += len( p - last );
        last = p;
        if( pass == 1 && next <= planks && gone >= length * next / planks - 1e-9 ) {
          joint[next++] = p;
        }
      }
      length = gone;
    }
    joint[planks]         = vec3( span / 2, -0.12, 0 );
    physics::body_id last = left;
    for( uint32 i = 0; i <= planks; ++i ) {
      physics::body_id plank = right;
      if( i < planks ) {
        const vec3 d = joint[i + 1] - joint[i];
        plank        = s.box(
          ( joint[i] + joint[i + 1] ) * 0.5, quat::rotation_z( std::atan2( d.y, d.x ) ),
          vec3( len( d ) / 2 - 0.02, 0.1, 1.8 ), 700, i % 2
        );
      }
      for( fp64 z = -1.6; z < 2; z += 3.2 ) {
        physics::add_ball( s.w, last, plank, joint[i] + vec3( 0, 0, z ) );
      }
      last = plank;
    }
    for( uint32 i = 0; i < 12; ++i ) {
      const vec3 p( ( i % 3 ) * 0.7 - 0.7, -1.2 + 0.62 * ( i / 6 ), i / 3 % 2 ? 0.4 : -0.4 );
      s.box( p, vec3( 0.3 ), 200, 2 );
    }
    // strong enough for the climb at the end of the bridge
    truck( s, vec3( -13, 0, 0 ), 1, 8, 3, 90, true );
    truck( s, vec3( -20.5, 0, 0 ), 2, 8, 3, 90, true );
    s.done    = progress{ "mean metres driven", metres_driven };
    s.view    = camera{ vec3( 0, -2, 0 ), 26, 0.35, 0.25 };
    s.seconds = 15;
  }

  // 500 rocks behind a gate on a slope with posts, and a wall of crates below.
  inline void landslide( stage &s ) {
    s.ground();
    const quat tilt = quat::rotation_z( -pi / 5 );
    const vec3 middle( 0, 12, 0 );
    s.box( middle, tilt, vec3( 18, 0.5, 6 ), 0 );
    for( fp64 z = -6.3; z < 7; z += 12.6 ) {
      s.box( middle + rotate( vec3( 0, 2, z ), tilt ), tilt, vec3( 18, 2.5, 0.3 ), 0 );
    }
    s.box( middle + rotate( vec3( -17.7, 2.5, 0 ), tilt ), tilt, vec3( 0.3, 2, 6 ), 0 );
    for( uint32 i = 0; i < 9; ++i ) {
      const uint32 row = i / 3;
      const vec3   p( 3.0 * row, 1.5, ( i % 3 ) * 4.0 - 5.0 + 2 * ( row % 2 ) );
      s.add( geometric::make_cylinder( middle + rotate( p, tilt ), tilt, 1, 0.25 ), 0 );
    }
    s.gate =
      s.box( middle + rotate( vec3( -5, 3, 0 ), tilt ), tilt, vec3( 0.2, 2.5, 6 ), 0, 3 ).slot;
    s.gate_time = 1;
    for( uint32 i = 0; i < 500; ++i ) {
      const vec3 p(
        -16.5 + 1.02 * ( i % 11 ), 1.1 + 1.05 * ( i / 121 ), -5.2 + 1.04 * ( i / 11 % 11 )
      );
      const vec3 at = middle + rotate( p, tilt );
      if( i % 7 == 6 ) {
        s.add( geometric::make_sphere( at, 0.42 ), 2500, 1 );
      } else {
        s.add( geometric::make_hull( at, tilt, s.rock[i % 12] ), 2500, i % 3 == 0 ? 2 : 0 );
      }
    }
    for( uint32 i = 0; i < 48; ++i ) {
      const vec3 p( 22, 0.5 + i / 12, ( i % 12 ) * 1.02 - 5.6 );
      s.box( p, vec3( 0.5 ), 300, 1 + i % 2 );
    }
    s.done    = progress{ "rocks down", rocks_down };
    s.view    = camera{ vec3( 8, 5, 0 ), 42, 0.7, 0.4 };
    s.seconds = 26;
  }

  // A figure of 11 capsules, its pelvis at p: hinges at elbows and knees, ball joints elsewhere,
  // with about a person's reach. It faces +x before `facing` turns it: shoulders reach forwards and
  // out, hips forwards. Their friction, N m, is that of a limp body: it lets the figure sink
  // together but not swing on.
  inline figure_parts figure(
    stage &s, const vec3 &p, const vec3 &velocity, uint32 group, uint32 paint,
    const quat &facing = quat::identity()
  ) {
    const quat   lying = facing * quat::rotation_x( pi / 2 );
    const vec3   y( 0, 1, 0 ), across = rotate( vec3( 0, 0, 1 ), facing );
    figure_parts f;
    f.pelvis = s.add( geometric::make_segment( p, lying, 0.09, 0.12 ), 1000, paint );
    f.chest  = s.add( geometric::make_segment( p + y * 0.38, facing, 0.14, 0.15 ), 1000, paint );
    f.head   = s.add( geometric::make_sphere( p + y * 0.85, 0.13 ), 1000, 5 );
    s.tracked[s.tracked_count++] = f.pelvis.slot;
    const vec3 forward           = rotate( vec3( 0.2, 1, 0 ), facing );
    f.waist = s.ball( f.pelvis, f.chest, p + y * 0.14, y, forward, 0.7, 0.6, 12 );
    f.neck  = s.ball( f.chest, f.head, p + y * 0.7, y, y, 0.9, 1.2, 3 );
    for( uint32 i = 0; i < 2; ++i ) {
      const fp64 z        = i == 0 ? -1 : 1;
      const vec3 shoulder = p + y * 0.55 + across * ( 0.22 * z );
      const vec3 hip      = p - y * 0.08 + across * ( 0.11 * z );
      f.upper[i] =
        s.add( geometric::make_segment( shoulder - y * 0.14, facing, 0.11, 0.05 ), 1000, paint );
      f.lower[i] =
        s.add( geometric::make_segment( shoulder - y * 0.42, facing, 0.1, 0.045 ), 1000, 5 );
      f.thigh[i] =
        s.add( geometric::make_segment( hip - y * 0.2, facing, 0.14, 0.075 ), 1000, paint );
      f.shin[i] = s.add( geometric::make_segment( hip - y * 0.6, facing, 0.16, 0.06 ), 1000, 5 );
      const vec3 reach = rotate( vec3( 0.6, -0.5, 0.8 * z ), facing );
      const vec3 swing = rotate( vec3( 0.8, -1, 0.35 * z ), facing );
      f.shoulder[i]    = s.ball( f.chest, f.upper[i], shoulder, -y, reach, 1.7, 1.2, 2 );
      f.elbow[i] = s.hinge( f.upper[i], f.lower[i], shoulder - y * 0.28, across, 0, 2.4, 1.5 );
      f.hip[i]   = s.ball( f.pelvis, f.thigh[i], hip, -y, swing, 1.1, 0.7, 8 );
      f.knee[i]  = s.hinge( f.thigh[i], f.shin[i], hip - y * 0.4, across, -2.4, 0, 4 );
    }
    for( uint32 slot = f.pelvis.slot; slot < f.pelvis.slot + 11; ++slot ) { // one after another
      s.w.bodies[slot].group    = group;
      s.w.bodies[slot].velocity = velocity;
    }
    return f;
  }

  // 20 figures thrown down a flight of stairs, and balls and cubes after them that spin and bounce.
  inline void stairs( stage &s ) {
    s.ground();
    const uint32 steps = 16;
    s.box( vec3( -4, steps * 0.2, 0 ), vec3( 4, steps * 0.2, 5 ), 0 );
    for( uint32 i = 1; i < steps; ++i ) {
      const fp64 height = ( steps - i ) * 0.4;
      s.box( vec3( 0.6 * i - 0.3, height / 2, 0 ), vec3( 0.3, height / 2, 5 ), 0 );
    }
    for( uint32 i = 0; i < 20; ++i ) {
      const vec3 p(
        -0.8 - 1.4 * ( i / 5 ), steps * 0.4 + 1.0, 1.8 * ( i % 5 ) - 3.6 + 0.3 * ( i / 5 % 2 )
      );
      // the rows behind have further to go before the stairs
      const fp64 push = 4 + i / 5;
      const vec3 v( s.rng.drand( push, push + 2 ), s.rng.drand( 0, 2 ), s.rng.drand( -0.3, 0.3 ) );
      figure( s, p, v, i + 1, i % 4 );
    }
    for( uint32 i = 0; i < 30; ++i ) { // over the figures' heads
      const vec3 p(
        -7.6 + 0.8 * ( i / 5 % 2 ), steps * 0.4 + 1 + 0.8 * ( i / 10 ), 1.8 * ( i % 5 ) - 3.6
      );
      const vec3 spin( s.rng.drand( -1, 1 ), s.rng.drand( -1, 1 ), s.rng.drand( -1, 1 ) );
      const physics::body_id id = i % 2 == 0 ? s.add( geometric::make_sphere( p, 0.25 ), 400, 3 ) :
                                               s.box( p, vec3( 0.22, 0.22, 0.22 ), 400, 2 );
      physics::body         &b  = s.at( id );
      b.restitution             = 0.8;
      b.rolling                 = 0.5;
      b.velocity                = vec3( s.rng.drand( 5, 8 ), s.rng.drand( 3, 5 ), 0 );
      b.angular_velocity        = spin * 20;
    }
    s.done    = progress{ "figures down", figures_down };
    s.view    = camera{ vec3( 6.5, 2, 0 ), 23, 0.7, 0.35 };
    s.seconds = 16;
  }

  // Two figures dance: springs pull their hips, heads, hands and feet after scripted points
  // (dance.h), and their joints have to find how the rest gets there. Where they hold each other a
  // spring joins the two, and the one that is led is not pulled there. The springs hang on a static
  // body inside the floor. In the jumps they let go, and the dancers' own legs push off.
  inline void dance( stage &s ) {
    s.ground();
    const physics::body_id frame = s.box( vec3( 0, -0.5, 0 ), vec3( 0.1, 0.1, 0.1 ), 0, 5 );
    for( uint32 dancer = 0; dancer < 2; ++dancer ) {
      const quat         facing = quat::rotation( vec3( 0, 1, 0 ), pi * dancer );
      const vec3         p      = placed( place_at( 0 ), dancer, vec3( 0, 0.9, 0 ) ), y( 0, 1, 0 );
      const vec3         side   = rotate( vec3( 0, 0, 1 ), facing );
      const figure_parts f      = figure( s, p, vec3( 0, 0, 0 ), dancer + 1, dancer * 3, facing );
      s.dancers[dancer]         = f;
      for( uint32 i = 0; i < 2; ++i ) { // their arms go straight up
        physics::find_joint( s.w, f.shoulder[i] )->most_tilt = 2.1;
      }
      const physics::body_id pulled[dance_points] = { f.pelvis,   f.pelvis,  f.head,   f.lower[0],
                                                      f.lower[1], f.shin[0], f.shin[1] };
      const vec3             at[dance_points]     = {
        side * -0.09,
        side * 0.09,
        y * 0.85,
        y * 0.03 - side * 0.22,
        y * 0.03 + side * 0.22,
        y * -0.84 - side * 0.11,
        y * -0.84 + side * 0.11,
      };
      for( uint32 i = 0; i < dance_points; ++i ) {
        s.strings[s.string_count++] =
          physics::add_spring( s.w, frame, pulled[i], p + at[i], string_hertz, 1 );
      }
    }
    s.sleep   = false;
    s.done    = progress{ "mean mm from the moves", mm_off };
    s.view    = camera{ vec3( 0, 0.9, 0 ), 5.2, 0.5, 0.25 };
    s.seconds = dance_seconds();
  }

  // A cross spins flat above an open floor and a column of 240 blocks and rocks falls on it, which
  // it throws outwards. Nothing round, as that would roll on for ever.
  inline void mixer( stage &s ) {
    s.box( vec3( 0, -0.5, 0 ), vec3( 40, 0.5, 40 ), 0 );
    const vec3             hub( 0, 0.45, 0 );
    const physics::body_id post = s.add( geometric::make_sphere( hub, 0.1 ), 0 );
    shape                  bars[3]; // the one across in two, as what overlaps would weigh twice
    bars[0] = geometric::make_box( hub, quat::identity(), vec3( 2.6, 0.35, 0.2 ) );
    for( uint32 i = 0; i < 2; ++i ) {
      const vec3 at = hub + vec3( 0, 0, i == 0 ? 1.4 : -1.4 );
      bars[1 + i]   = geometric::make_box( at, quat::identity(), vec3( 0.2, 0.35, 1.2 ) );
    }
    const physics::body_id cross =
      s.add( geometric::make_combined( bars, 3, s.arena, s.scratch ), 1500, 3 );
    s.at( post ).group = s.at( cross ).group = 1;
    s.turn( physics::add_hinge( s.w, post, cross, hub, vec3( 0, 1, 0 ) ), 3, 30 );
    for( uint32 i = 0; i < 240; ++i ) {
      const vec3   p( -1.2 + 0.8 * ( i % 4 ), 1.8 + 0.8 * ( i / 16 ), -1.2 + 0.8 * ( i / 4 % 4 ) );
      const uint32 layer = i / 80;
      switch( i % 3 ) {
        case 0: {
          s.box( p, vec3( 0.25, 0.3, 0.2 ), 800, layer );
        } break;
        case 1: {
          s.box( p, vec3( 0.32, 0.12, 0.32 ), 800, layer );
        } break;
        default: {
          s.add( geometric::make_hull( p, quat::identity(), s.rock[i % 12] ), 800, layer );
        } break;
      }
    }
    s.done    = progress{ "mean metres from the hub", metres_out };
    s.view    = camera{ vec3( 0, 1, 0 ), 24, 0.25, 0.55 };
    s.seconds = 15;
  }

  // A thick, slowly turning disc of rocks that pull each other into clumps, which then fall
  // together one by one. It turns as fast as its own pull bends the way of what lies at its rim.
  // Each rock is coloured by the quarter that it starts in.
  inline void rubble( stage &s ) {
    s.w.gravity     = vec3( 0, 0, 0 );
    s.sleep         = false;
    s.attraction    = 3e-4;
    const fp64 wide = 32, high = 8, apart = 1.3, bob = 0.4; // m, m, m and m/s
    fp64       mass = 0;
    while( s.w.body_count < 600 ) {
      const vec3 p(
        s.rng.drand( -wide, wide ), s.rng.drand( -high, high ), s.rng.drand( -wide, wide )
      );
      bool fits = ( p.x * p.x + p.z * p.z ) / ( wide * wide ) + p.y * p.y / ( high * high ) < 1;
      for( uint32 i = 0; i < s.w.body_count && fits; ++i ) {
        fits = len( s.w.bodies[i].position - p ) > apart;
      }
      if( !fits ) {
        continue;
      }
      const physics::body_id id = s.add(
        geometric::make_hull( p, quat::identity(), s.rock[s.w.body_count % 12] ), 2500,
        ( p.x < 0 ? 0 : 1 ) + ( p.z < 0 ? 0 : 2 )
      );
      mass += 1 / s.at( id ).inverse_mass;
    }
    const vec3 turning( 0, std::sqrt( s.attraction * mass / ( wide * wide * wide ) ), 0 );
    for( uint32 i = 0; i < s.w.body_count; ++i ) {
      physics::body &b = s.w.bodies[i];
      b.velocity       = cross( turning, b.position ) + vec3( 0, s.rng.drand( -bob, bob ), 0 );
    }
    s.done    = progress{ "clumps of 5 rocks or more", clumps_of_five };
    s.view    = camera{ vec3( 0, 0, 0 ), 66, 0.3, 0.6 };
    s.seconds = 30;
  }

  // A square pyramid of 1015 boxes, put down with gaps between them. It settles and falls asleep,
  // and then a charge inside it goes off.
  inline void pyramid( stage &s ) {
    s.ground();
    const uint32 rows = 14;
    for( uint32 row = 0; row < rows; ++row ) {
      const uint32 wide = rows - row;
      const fp64   half = ( wide - 1 ) * 0.5;
      for( uint32 i = 0; i < wide * wide; ++i ) {
        const vec3 p( 1.1 * ( i % wide - half ), 0.51 + 1.02 * row, 1.1 * ( i / wide - half ) );
        const vec3 off( s.rng.drand( -0.02, 0.02 ), 0, s.rng.drand( -0.02, 0.02 ) );
        const quat turn = quat::rotation_y( s.rng.drand( -0.03, 0.03 ) );
        s.box( p + off, turn, vec3( 0.5 ), 1000, row % 3 );
      }
    }
    s.blast      = vec3( 0.3, 1.5, 0.2 );
    s.blast_time = 8;
    s.done       = progress{ "mean metres from the middle", metres_out };
    s.view       = camera{ vec3( 0, 5, 0 ), 46, 0.6, 0.3 };
    s.seconds    = 18;
  }

  // Bodies of several parts, 2320 in all: tables of 5, corners of 2, bowls of 48 tiles and blocks
  // cracked into 48 pieces, with balls among them that bounce. They fall in a heap and come to
  // rest, and then a charge goes off under them.
  inline void furniture( stage &s ) {
    // the balls bounce up to 250 m away after the blast
    s.box( vec3( 0, -1, 0 ), vec3( 400, 1, 400 ), 0 );
    const geometric::shape table = make_table( s.arena, s.scratch );
    const geometric::shape ell   = make_ell( s.arena, s.scratch );
    const geometric::shape bowl  = make_bowl( 0.8, 48, s.arena, s.scratch );
    geometric::shape       block[4];
    for( geometric::shape &b : block ) {
      b = make_cracked( 0.55, 48, s.rng, s.arena, s.scratch );
    }
    for( uint32 i = 0; i < 160; ++i ) {
      const vec3 at(
        2.6 * ( i % 4 ) - 3.9 + s.rng.drand( -0.1, 0.1 ), 1.4 + 2.3 * ( i / 16 ),
        2.6 * ( i / 4 % 4 ) - 3.9 + s.rng.drand( -0.1, 0.1 )
      );
      const quat turn =
        norm( quat( s.rng.drand( -0.3, 0.3 ), s.rng.drand( -1, 1 ), s.rng.drand( -0.3, 0.3 ), 1 ) );
      switch( ( i + i / 16 ) % 8 ) {
        case 0:
        case 3:
        case 5: {
          s.add( table, at, turn, 500, 1 );
        } break;
        case 1:
        case 6: {
          s.add( ell, at, turn, 700, 2 );
        } break;
        case 2: {
          s.add( bowl, at, turn, 900, 0 );
        } break;
        case 4: {
          s.add( block[i / 8 % 4], at, turn, 1000, 4 );
        } break;
        default: {
          s.at( s.add( geometric::make_sphere( at, 0.3 ), 800, 5 ) ).restitution = 0.7;
        } break;
      }
    }
    s.blast      = vec3( 0.4, -0.5, 0.3 );
    s.blast_time = 10;
    s.done       = progress{ "mean metres from the middle", metres_out };
    s.view       = camera{ vec3( 0, 3, 0 ), 30, 0.6, 0.35 };
    s.seconds    = 20;
  }

  // Crates in a heap that gets narrower upwards, `wide` in the lowest row and two deep.
  inline void crates( stage &s, const vec3 &at, const quat &q, uint32 wide, uint32 paint ) {
    const fp64 h = 0.4;
    for( uint32 row = 0; row < wide; ++row ) {
      for( uint32 i = 0; i < wide - row; ++i ) {
        for( uint32 k = 0; k < 2; ++k ) {
          const vec3 p(
            2.1 * h * k - h, h + 2 * h * row, 2.1 * h * ( i - 0.5 * ( wide - row - 1 ) )
          );
          s.box( at + rotate( p, q ), q, vec3( h, h, h ), 300, paint );
        }
      }
    }
  }

  // A heavy ball rolls round a loop in a world where only what is close to it is in memory. The
  // second time round it meets what it knocked over the first time.
  inline void journey( stage &s ) {
    for( int32 x = -4; x <= 4; ++x ) {
      for( int32 z = -4; z <= 4; ++z ) {
        s.box( vec3( 8.0 * x, -0.5, 8.0 * z ), vec3( 4, 0.5, 4 ), 0, 6 );
      }
    }
    const vec3 up( 0, 1, 0 );
    for( uint32 n = 0; n < 8; ++n ) { // in the way
      const fp64 angle = pi / 4 * ( n + 0.6 );
      const quat q     = quat::rotation( up, -angle - pi / 2 ); // x along the way
      const vec3 at    = vec3( std::cos( angle ), 0, std::sin( angle ) ) * loop_radius;
      switch( n % 4 ) {
        case 0: { // a wall
          for( uint32 i = 0; i < 6 * 5; ++i ) {
            const vec3 p( 0, 0.25 + 0.5 * ( i / 6 ), i % 6 - 2.75 + 0.5 * ( i / 6 % 2 ) );
            s.box( at + rotate( p, q ), q, vec3( 0.25, 0.25, 0.49 ), 900, 0 );
          }
        } break;
        case 1: {
          crates( s, at, q, 5, 1 );
        } break;
        case 2: { // people
          for( uint32 i = 0; i < 4; ++i ) {
            const vec3 p( 1.2 * ( i % 2 ), 1.0, 1.4 * i - 2.1 );
            figure( s, at + rotate( p, q ), vec3( 0, 0, 0 ), n * 8 + i + 1, i, q );
          }
        } break;
        default: { // barrels
          for( uint32 i = 0; i < 4 * 3 * 3; ++i ) {
            const vec3 p(
              0.8 * ( i / 4 % 3 ) - 0.8, 0.45 + 0.9 * ( i / 12 ), 0.8 * ( i % 4 ) - 1.2
            );
            s.add( geometric::make_cylinder( at + rotate( p, q ), q, 0.45, 0.38 ), 400, 2 );
          }
        } break;
      }
    }
    for( uint32 n = 0; n < 12; ++n ) { // beside it, inside and outside
      const fp64 angle = pi / 6 * n, out = n % 2 == 0 ? 29 : 11;
      const vec3 at( std::cos( angle ) * out, 0, std::sin( angle ) * out );
      if( n % 3 == 0 ) {
        for( uint32 i = 0; i < 12; ++i ) {
          const vec3 p( 1.1 * ( i % 3 ) - 1.1, 0.7 + 1.1 * ( i / 6 ), 1.1 * ( i / 3 % 2 ) );
          s.add( geometric::make_hull( at + p, quat::identity(), s.rock[i] ), 2500, 4 );
        }
      } else {
        crates( s, at, quat::rotation( up, angle ), 4, n % 2 );
      }
    }
    // what is put down comes to rest first
    physics::step_options o;
    for( uint32 i = 0; i < 180; ++i ) {
      physics::step( s.w, nullptr, 1.0 / 60, o, s.scratch, s.threads );
    }
    const physics::body_id ball =
      s.add( geometric::make_sphere( vec3( loop_radius, 0.9, 0 ), 0.9 ), 2500, 3 );

    geometric::named_hull *hulls = s.arena.push_array<geometric::named_hull>( 12 );
    for( uint32 i = 0; i < 12; ++i ) {
      const vec3 none( 0, 0, 0 );
      hulls[i] = geometric::named_hull{
        i + 1, geometric::make_hull( none, quat::identity(), s.rock[i] ).core
      };
    }
    physics::grid_options go;
    go.side   = 6;
    go.around = 2;
    s.trip    = make_roaming( s.w, go, ball, hulls, 12, s.arena, s.grid_memory, s.swapped );
    s.done    = progress{ "things moved", things_moved };
    s.view    = camera{ vec3( 0, 0, 0 ), 38, 0.5, 0.75 };
    s.seconds = 40;
  }

  // ---- Things that hang ----

  // A chain of `count` links from one point to another, the first on the body `from`. Its bodies
  // don't touch each other. Returns the last link, for what hangs from it.
  inline physics::body_id chain(
    stage &s, physics::body_id from, const vec3 &a, const vec3 &b, uint32 count, uint32 group
  ) {
    const vec3 step = ( b - a ) / fp64( count ), along = norm( step );
    // the turn that takes y along the chain, about what lies across both
    const vec3 across( along.z, 0, -along.x );
    const fp64 sine = len( across ), angle = std::atan2( sine, along.y );
    const quat turn = quat::rotation( sine > 1e-6 ? across / sine : vec3( 1, 0, 0 ), angle );
    for( uint32 i = 0; i < count; ++i ) {
      const physics::body_id link = s.add(
        geometric::make_segment( a + step * ( i + 0.5 ), turn, 0.4 * len( step ), 0.05 ), 7800, 4
      );
      s.at( link ).group = group;
      physics::add_ball( s.w, from, link, a + step * fp64( i ) );
      from = link;
    }
    return from;
  }

  // An iron ball of 6 tonnes on a chain whose links weigh 25 kg.
  inline void hang_ball( stage &s, physics::body_id rail, const vec3 &top ) {
    const vec3             end = top + vec3( 0, -3.2, 3.2 );
    const physics::body_id ball =
      s.add( geometric::make_sphere( end + vec3( 0, -0.4, 0.4 ), 0.57 ), 7800, 3 );
    s.at( ball ).group = 1;
    physics::add_ball( s.w, chain( s, rail, top, end, 9, 1 ), ball, end );
  }

  // A shelf on four chains with crates on it, let go askew.
  inline void hang_shelf( stage &s, physics::body_id rail, const vec3 &top ) {
    const vec3             middle = top + vec3( 0.8, -4.5, 0 );
    const physics::body_id shelf  = s.box( middle, vec3( 1.3, 0.08, 1.2 ), 700, 1 );
    s.at( shelf ).group           = 2;
    for( uint32 i = 0; i < 4; ++i ) {
      const vec3 corner( i % 2 == 0 ? 1.2 : -1.2, 0, i < 2 ? 1.1 : -1.1 );
      const vec3 end = middle + corner + vec3( 0, 0.08, 0 );
      physics::add_ball( s.w, chain( s, rail, top + corner, end, 8, 2 ), shelf, end );
    }
    for( uint32 i = 0; i < 12; ++i ) {
      const vec3 p( 0.65 * ( i % 3 ) - 0.65, 0.34 + 0.52 * ( i / 6 ), i / 3 % 2 ? 0.35 : -0.35 );
      s.box( middle + p, vec3( 0.25 ), 600, i % 3 );
    }
  }

  // A chain drawn out nearly level, which pulls with many times its weight, with a crate hung in
  // its middle. A heavier one falls on it when the gate below that opens.
  inline void hang_level(
    stage &s, physics::body_id rail, physics::body_id other, const vec3 &top
  ) {
    const vec3             low = top + vec3( 0, -0.7, 0 ), out( 2.4, 0, 0 );
    const physics::body_id mid = chain( s, rail, top - out, low, 8, 3 );
    const physics::body_id end = chain( s, mid, low, top + out, 8, 3 );
    physics::add_ball( s.w, end, other, top + out );
    const vec3             below = low + vec3( 0, -1.2, 0 );
    const physics::body_id crate = s.box( below + vec3( 0, -0.4, 0 ), vec3( 0.4 ), 1000, 0 );
    s.at( crate ).group          = 3;
    physics::add_ball( s.w, chain( s, mid, low, below, 3, 3 ), crate, below );
    const vec3 over = top + vec3( 0.1, 2.5, 0 );
    s.gate          = s.box( over, vec3( 0.8, 0.05, 0.8 ), 0, 3 ).slot;
    s.gate_time     = 6;
    s.box( over + vec3( 0, 0.56, 0 ), vec3( 0.5 ), 1500, 2 );
  }

  // A mobile: bars that hang from the ends of bars, with balls that keep them level.
  inline void hang_mobile(
    stage &s, physics::body_id from, const vec3 &top, fp64 half, uint32 levels
  ) {
    const vec3             end = top + vec3( 0, -1, 0 );
    const physics::body_id bar = s.box( end, vec3( half, 0.05, 0.05 ), 7800, 1 );
    s.at( bar ).group          = 4;
    physics::add_ball( s.w, chain( s, from, top, end, 3, 4 ), bar, end );
    for( fp64 side = -1; side < 2; side += 2 ) {
      const vec3 tip = end + vec3( side * ( half - 0.05 ), 0, 0 );
      if( levels > 1 ) {
        hang_mobile( s, bar, tip, half / 2, levels - 1 );
        continue;
      }
      const vec3             under = tip + vec3( 0, -0.8, 0 );
      const physics::body_id ball =
        s.add( geometric::make_sphere( under + vec3( 0, -0.25, 0 ), 0.25 ), 1000, 2 );
      s.at( ball ).group = 4;
      physics::add_ball( s.w, chain( s, bar, tip, under, 2, 4 ), ball, under );
    }
  }

  // A disc on an upright shaft that a motor turns, with weights that swing out on chains.
  inline void hang_carousel( stage &s, physics::body_id rail, const vec3 &top ) {
    const vec3             middle = top + vec3( 0, -0.8, 0 );
    const physics::body_id disc =
      s.add( geometric::make_cylinder( middle, quat::identity(), 0.1, 1 ), 2000, 3 );
    s.at( disc ).group = 5;
    s.turn( physics::add_hinge( s.w, rail, disc, middle, vec3( 0, 1, 0 ) ), 2.2, 4 );
    for( uint32 i = 0; i < 6; ++i ) {
      const fp64             angle = i * pi / 3;
      const vec3             from = middle + vec3( std::cos( angle ), 0, std::sin( angle ) ) * 0.95;
      const vec3             end  = from + vec3( 0, -2, 0 );
      const physics::body_id seat = s.box( end + vec3( 0, -0.2, 0 ), vec3( 0.2 ), 1000, i % 3 );
      s.at( seat ).group          = 5;
      physics::add_ball( s.w, chain( s, disc, from, end, 5, 5 ), seat, end );
    }
  }

  // Plates on hinges that fold only so far, held out level, with a weight on the last.
  inline void hang_shutter( stage &s, physics::body_id rail, const vec3 &top ) {
    physics::body_id last = rail;
    for( uint32 i = 0; i < 7; ++i ) {
      const vec3             from  = top + vec3( 0, 0, 0.6 * i );
      const bool             heavy = i == 6;
      const physics::body_id plate =
        s.box( from + vec3( 0, 0, 0.3 ), vec3( 0.7, heavy ? 0.3 : 0.05, 0.27 ), 2000, i % 2 );
      s.at( plate ).group = 6;
      const fp64 most     = i == 0 ? 3 : 0.5;
      s.hinge( last, plate, from, vec3( 1, 0, 0 ), -most, most );
      last = plate;
    }
  }

  // A crate on a spring, and a ring of links that hangs from the crate.
  inline void hang_spring( stage &s, physics::body_id rail, const vec3 &top ) {
    const physics::body_id crate = s.box( top + vec3( 0, -1, 0 ), vec3( 0.35 ), 1000, 2 );
    s.at( crate ).group          = 7;
    const physics::joint_id id =
      physics::add_spring( s.w, rail, crate, top + vec3( 0, -0.65, 0 ), 0.6, 0.05 );
    physics::find_joint( s.w, id )->local_a = top - s.at( rail ).position;
    const vec3       hold                   = top + vec3( 0, -1.35, 0 );
    const vec3       left = hold + vec3( -0.8, -1, 0 ), right = hold + vec3( 0.8, -1, 0 );
    const vec3       foot = hold + vec3( 0, -2, 0 );
    const uint32     g    = 7;
    physics::body_id last = chain( s, crate, hold, left, 3, g );
    last                  = chain( s, last, left, foot, 3, g );
    last                  = chain( s, last, foot, right, 3, g );
    last                  = chain( s, last, right, hold, 3, g );
    physics::add_ball( s.w, last, crate, hold );
  }

  // A stiff hose: ball joints that bend and twist only so far, and drag, with a weight at the end.
  inline void hang_hose( stage &s, physics::body_id post, const vec3 &top ) {
    physics::body_id last = post;
    const vec3       out( 1, 0, 0 );
    for( uint32 i = 0; i < 6; ++i ) {
      const vec3             from  = top + out * ( 0.6 * i );
      const bool             heavy = i == 5;
      const physics::body_id piece = s.add(
        geometric::make_segment(
          from + out * 0.3, quat::rotation_z( -pi / 2 ), 0.2, heavy ? 0.25 : 0.1
        ),
        3000, heavy ? 3 : 0
      );
      s.at( piece ).group = 8;
      s.ball( last, piece, from, out, out, 0.35, 0.2, 20 );
      last = piece;
    }
  }

  // One of each under a frame, for the joints: a heavy ball, a loaded shelf, a chain drawn out
  // level, a mobile, a carousel, a folding shutter, a spring with a ring of links, and a hose.
  inline void hanging( stage &s ) {
    s.ground();
    const fp64 high = 9;
    // with an opening over the level chain, for what falls on it
    const physics::body_id rail =
      s.box( vec3( 6.45, high + 0.15, 0 ), vec3( 10.05, 0.15, 1.3 ), 0 );
    const physics::body_id other =
      s.box( vec3( -12.45, high + 0.15, 0 ), vec3( 4.05, 0.15, 1.3 ), 0 );
    const vec3 top( 0, high, 0 );
    hang_ball( s, other, top + vec3( -15, 0, 0 ) );
    hang_shelf( s, other, top + vec3( -11.5, 0, 0 ) );
    hang_level( s, other, rail, top + vec3( -6, 0, 0 ) );
    hang_mobile( s, rail, top, 2, 3 );
    hang_carousel( s, rail, top + vec3( 7, 0, 0 ) );
    hang_shutter( s, rail, top + vec3( 12, 0, 0 ) );
    hang_spring( s, rail, top + vec3( 14.5, 0, 0 ) );
    hang_hose( s, rail, top + vec3( 16.5, 0.15, 0 ) );
    s.done    = progress{ "mm of gaps", mm_of_gaps };
    s.view    = camera{ vec3( 0, 5, 0 ), 32, 0.25, 0.1 };
    s.seconds = 16;
  }

  struct scene {
    const char *name, *title;
    void ( *build )( stage & );
  };
  const scene all_scenes[] = {
    { "wrecking", "Wrecking ball into a brick house", wrecking_ball },
    { "dominoes", "Dominoes in a spiral", dominoes },
    { "hills", "Trucks over hills of 1408 pieces", hills },
    { "bridge", "Trucks over a hanging bridge", bridge },
    { "hanging", "Things that hang from chains, hinges and springs", hanging },
    { "landslide", "Landslide of 500 rocks", landslide },
    { "stairs", "Figures down a flight of stairs", stairs },
    { "dance", "Two figures dance a waltz", dance },
    { "mixer", "Spinning cross under a falling column", mixer },
    { "rubble", "A disc of rocks under its own gravity", rubble },
    { "pyramid", "A pyramid settles, sleeps and is blown up", pyramid },
    { "furniture", "Tables, bowls and cracked blocks in a heap", furniture },
    { "journey", "A world loaded round a rolling ball", journey },
  };
} // namespace scenes
