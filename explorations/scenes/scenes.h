#pragma once
// The scenes: each a function that fills a stage, and what goes on in it besides the physics.
#include "../../src/styx.h"
#include "dance.h"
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

  struct stage;
  // How far a scene has got, one number to compare the runs by.
  struct progress {
    const char *name;
    fp64 ( *count )( stage &s );
  };

  struct stage {
    mem::arena_ref              arena, scratch;
    physics::world              w;
    split_mix::Rng64            rng;
    fp64                        seconds; // how long it runs, with time to fall asleep
    camera                      view;
    uint32                      gate; // a static body's slot, removed at gate_time; or no_body
    fp64                        gate_time;
    fp64                        attraction; // above 0, m^3/(kg s^2): every body pulls every other
    physics::joint_id           strings[2 * dance_points]; // the springs that pull the dancers
    uint32                      string_count;
    physics::joint_id           grips[dance_grip_count]; // where the dancers hold each other
    bool                        holds[dance_grip_count];
    fp64                        clock; // s, how far the strings have been played
    bool                        sleep;
    const geometric::hull_data *rock[12]; // shared by all rocks
    progress                    done;
    vec3                       *start;       // per slot, where it was when all was built
    uint32                      tracked[32]; // the slots that done counts by, where it needs any
    uint32                      tracked_count;
    uint8                      *colour; // per slot, 0 to 5: which of the page's colours

    stage(
      mem::arena_ref memory, mem::arena_ref temporary, mem::arena_ref contacts_a,
      mem::arena_ref contacts_b, mem::arena_ref resting
    )
    : arena( memory ), scratch( temporary ),
      w( physics::make_world( 2000, 1000, memory, contacts_a, contacts_b, resting ) ), rng( 12345 ),
      seconds( 15 ), view{ vec3( 0, 0, 0 ), 20, 0, 0 }, gate( physics::no_body ), gate_time( 0 ),
      attraction( 0 ), string_count( 0 ), holds{}, clock( 0 ), sleep( true ),
      done{ nullptr, nullptr }, start( memory.push_array_zeroed<vec3>( 2000 ) ), tracked_count( 0 ),
      colour( memory.push_array_zeroed<uint8>( 2000 ) ) {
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
    void ground() { box( vec3( 0, -1, 0 ), vec3( 150, 1, 150 ), 0 ); }

    // Two bodies held as one: a hinge that can't turn.
    void weld( physics::body_id a, physics::body_id b, const vec3 &p ) {
      const physics::joint_id id = physics::add_hinge( w, a, b, p, vec3( 0, 1, 0 ) );
      physics::joint         &j  = *physics::find_joint( w, id );
      j.limit                    = true;
      j.lower = j.upper = 0;
    }
    void hinge(
      physics::body_id a, physics::body_id b, const vec3 &p, const vec3 &axis, fp64 lower,
      fp64 upper, fp64 friction = 0
    ) {
      physics::joint &j = *physics::find_joint( w, physics::add_hinge( w, a, b, p, axis ) );
      j.limit           = true;
      j.lower           = lower;
      j.upper           = upper;
      j.friction        = friction;
    }
    // A ball joint that holds b's axis within `tilt` of `middle`, which a carries, and its twist
    // within `twist` either way.
    void ball(
      physics::body_id a, physics::body_id b, const vec3 &p, const vec3 &axis, const vec3 &middle,
      fp64 tilt, fp64 twist, fp64 friction
    ) {
      physics::joint &j = *physics::find_joint( w, physics::add_ball( w, a, b, p, axis, middle ) );
      j.limit = j.tilt_limit = true;
      j.lower                = -twist;
      j.upper                = twist;
      j.most_tilt            = tilt;
      j.friction             = friction;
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
      const physics::contact_pair &c = s.w.contacts.items[i];
      if( c.m.count > 0 && c.m.points[0].distance < 0.005 ) {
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
        j.hertz           = string_hertz;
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
        grip.local_a         = on_a;
        grip.local_b         = on_b;
      } else if( !held && s.holds[i] ) {
        physics::remove_joint( s.w, s.grips[i] );
      }
      s.holds[i] = held;
      if( held ) { // next to no string: the grip leads it
        string_of( s, g.leads_him ? 0 : 1, g.leads_him ? g.his : g.hers ).hertz = 1e-3;
      }
    }
  }

  // Returns true when it removed the gate.
  inline bool act( stage &s, fp64 time, fp64 dt ) {
    if( s.attraction > 0 ) {
      attract( s, dt );
    }
    if( s.string_count > 0 ) {
      s.clock = time + dt;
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

  // A truck that drives along +x: a chassis with a bed, a cab and four wheels, each on an arm
  // that a spring holds. `at` is the ground below its middle. Returns the chassis.
  inline physics::body_id truck(
    stage &s, const vec3 &at, uint32 group, uint32 crates, fp64 speed, fp64 strength
  ) {
    const vec3             c       = at + vec3( 0, 1.1, 0 );
    const physics::body_id chassis = s.box( c, vec3( 2.2, 0.15, 0.8 ), 700, 3 );
    const physics::body_id parts[] = {
      s.box( c + vec3( 1.55, 0.75, 0 ), vec3( 0.6, 0.6, 0.8 ), 200, 3 ),
      s.box( c + vec3( -0.65, 0.4, 0.76 ), vec3( 1.55, 0.25, 0.04 ), 400, 3 ),
      s.box( c + vec3( -0.65, 0.4, -0.76 ), vec3( 1.55, 0.25, 0.04 ), 400, 3 ),
      s.box( c + vec3( -2.16, 0.4, 0 ), vec3( 0.04, 0.25, 0.72 ), 400, 3 ),
    };
    s.at( chassis ).group        = group;
    s.tracked[s.tracked_count++] = chassis.slot;
    for( physics::body_id part : parts ) {
      const vec3 p       = s.at( part ).position;
      s.at( part ).group = group;
      s.weld( chassis, part, vec3( p.x, c.y + 0.15, p.z ) );
    }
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
    return chassis;
  }

  // A tetrahedron ahead of a truck, as wide as its wheels, whose two faces throw what it meets up
  // and to the sides: smooth, so that nothing is dragged along. Its underside rises to the tip like
  // a ski's: where a bridge sags under the wheels, a lower tip digs in under the next plank.
  inline void plow( stage &s, physics::body_id chassis ) {
    const vec3 c         = s.at( chassis ).position; // 1.1 m up, and 1 when the springs carry it
    const vec3 points[4] = {
      c + vec3( 3.3, -0.3, 0 ),
      c + vec3( 2.1, -0.6, 1.2 ),
      c + vec3( 2.1, -0.6, -1.2 ),
      c + vec3( 2.1, 0.5, 0 ),
    };
    const geometric::hull_data_placed h =
      geometric::make_hull_data( points, 4, s.arena, s.scratch );
    const physics::body_id blade =
      s.add( geometric::make_hull( h.centroid, quat::identity(), h.hull ), 150, 4 );
    s.at( blade ).group    = s.at( chassis ).group;
    s.at( blade ).friction = 0.05;
    s.weld( chassis, blade, c + vec3( 2.2, 0, 0 ) );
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
    plow( s, truck( s, vec3( -13, 0, 0 ), 1, 8, 3, 90 ) );
    plow( s, truck( s, vec3( -20.5, 0, 0 ), 2, 8, 3, 90 ) );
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

  // A figure's bodies, those in pairs with the one at -z first.
  struct figure_parts {
    physics::body_id pelvis, chest, head;
    physics::body_id upper[2], lower[2], thigh[2], shin[2];
  };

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
    s.ball( f.pelvis, f.chest, p + y * 0.14, y, forward, 0.7, 0.6, 12 );
    s.ball( f.chest, f.head, p + y * 0.7, y, y, 0.9, 1.2, 3 );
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
      s.ball( f.chest, f.upper[i], shoulder, -y, reach, 1.7, 1.2, 2 );
      s.hinge( f.upper[i], f.lower[i], shoulder - y * 0.28, across, 0, 2.4, 1.5 );
      s.ball( f.pelvis, f.thigh[i], hip, -y, swing, 1.1, 0.7, 8 );
      s.hinge( f.thigh[i], f.shin[i], hip - y * 0.4, across, -2.4, 0, 4 );
    }
    for( uint32 slot = f.pelvis.slot; slot < f.pelvis.slot + 11; ++slot ) { // one after another
      s.w.bodies[slot].group    = group;
      s.w.bodies[slot].velocity = velocity;
    }
    return f;
  }

  // 20 figures thrown down a flight of stairs.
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
    s.done    = progress{ "figures down", figures_down };
    s.view    = camera{ vec3( 6.5, 2, 0 ), 23, 0.7, 0.35 };
    s.seconds = 16;
  }

  // Two figures dance: springs pull their hips, heads, hands and feet after scripted points
  // (dance.h), and their joints have to find how the rest gets there. Where they hold each other a
  // spring joins the two, and the one that is led is not pulled there. The springs hang on a static
  // body inside the floor.
  inline void dance( stage &s ) {
    s.ground();
    const physics::body_id frame = s.box( vec3( 0, -0.5, 0 ), vec3( 0.1, 0.1, 0.1 ), 0, 5 );
    for( uint32 dancer = 0; dancer < 2; ++dancer ) {
      const quat             facing = quat::rotation( vec3( 0, 1, 0 ), pi * dancer );
      const vec3             p = placed( place_at( 0 ), dancer, vec3( 0, 0.9, 0 ) ), y( 0, 1, 0 );
      const vec3             side = rotate( vec3( 0, 0, 1 ), facing );
      const figure_parts     f    = figure( s, p, vec3( 0, 0, 0 ), dancer + 1, dancer * 3, facing );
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
    const physics::body_id post   = s.add( geometric::make_sphere( hub, 0.1 ), 0 );
    const physics::body_id bar    = s.box( hub, vec3( 2.6, 0.35, 0.2 ), 1500, 3 );
    const physics::body_id across = s.box( hub, vec3( 0.2, 0.35, 2.6 ), 1500, 3 );
    s.at( post ).group = s.at( bar ).group = s.at( across ).group = 1;
    s.turn( physics::add_hinge( s.w, post, bar, hub, vec3( 0, 1, 0 ) ), 3, 60 );
    s.weld( bar, across, hub );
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

  struct scene {
    const char *name, *title;
    void ( *build )( stage & );
  };
  const scene all_scenes[] = {
    { "wrecking", "Wrecking ball into a brick house", wrecking_ball },
    { "dominoes", "Dominoes in a spiral", dominoes },
    { "hills", "Trucks over hills of 1408 pieces", hills },
    { "bridge", "Trucks over a hanging bridge", bridge },
    { "landslide", "Landslide of 500 rocks", landslide },
    { "stairs", "Figures down a flight of stairs", stairs },
    { "dance", "Two figures dance a waltz", dance },
    { "mixer", "Spinning cross under a falling column", mixer },
    { "rubble", "A disc of rocks under its own gravity", rubble },
  };
} // namespace scenes
