#pragma once

#include "../avbd.h"
#include "motion_helpers.inl"

// AVBD's contacts: a pair's rows as the step begins, the dual pass that updates their multipliers
// and stiffnesses after each sweep over the bodies, and storing them back. All of a pair is
// linearised at the step's start.
//
// A row pushes with its stiffness times its value plus its multiplier. The value is how far the
// bodies are from where the row wants them; the multiplier is the force found so far.

namespace styx {
  namespace physics {
    namespace helpers {
      // The contacts' points as a solve starts from them: the manifold's, or where overlaps were
      // pushed apart, a copy that moved with its bodies. Most contacts have none, and no memory is
      // touched for them.
      struct contact_points {
        geometric::manifold_point p[geometric::manifold_point_room];
      };
      struct moved_points {
        contact_points *copies;
        uint8          *copied; // per contact
      };

      inline const geometric::manifold_point *points_of(
        const contact_set &cs, const moved_points &moved, uint32 i
      ) {
        return moved.copied[i] ? moved.copies[i].p : cs.manifolds[i].points;
      }

      // Contact i's own copy, made now if it has none.
      inline geometric::manifold_point *copy_of(
        const contact_set &cs, const moved_points &moved, uint32 i
      ) {
        geometric::manifold_point *own = moved.copies[i].p;
        for( uint32 k = 0; k < cs.keys[i].count && !moved.copied[i]; ++k ) {
          own[k] = cs.manifolds[i].points[k];
        }
        moved.copied[i] = 1;
        return own;
      }

      // What is left of a contact's normal stiffness after a step's fading.
      inline fp64 normal_keep( const avbd_options &o ) {
        return std::fmax( 1 - o.tuning.normal_fade * o.iterations, 0.0 );
      }

      // One scalar row: its value at the step's start, its multiplier, and per side (0: A, 1: B)
      // its stiffness, the ramp and the cap.
      struct avbd_line {
        fp64 c0, lambda;
        fp64 penalty[2], ramp[2], most[2];
      };

      // What a pass reads of a contact's point.
      struct avbd_point {
        vec3      turn[2]; // the normal's angular Jacobian per side
        avbd_line push;
        fp64      last;  // its force at the end of last step, 0 or more, less when sliding
        fp64      lever; // its distance from the friction centre
      };

      // A pair's friction lines, in their order: the slide along the two tangents, the twist, and
      // the roll about the tangents.
      enum rub_line : uint32 { rub_slide = 0, rub_twist = 2, rub_roll = 3, rub_lines = 5 };

      // A touching pair, for the bodies that are solved one at a time; those in lanes are built
      // straight from the contacts (avbd_wide_helpers.inl). Its points' normals, two tangents and
      // the twist at the friction centre, and the rolling resistance, the relative rotation about
      // the tangents. One record, since the points share the normal, so a body's matrix takes their
      // linear parts once, and a pile's pairs stay in the cache. All of it is linearised at the
      // step's start.
      struct avbd_contact {
        uint32 a, b;
        uint32 count; // points
        uint32 pair;  // where it is stored back
        // the bounds from the points' pushes: the tangents', the twist's and the rolling's, 0 or
        // more
        fp64       bound_t, bound_w, bound_r;
        fp64       friction, rolling;
        vec3       normal; // from B towards A
        vec3       tangent[2];
        vec3       slide[2][2]; // the tangents' angular Jacobians per side
        avbd_line  rub[rub_lines];
        avbd_point point[geometric::manifold_point_room];
        // what only the step's start and even_velocities read
        vec3 arm_a[geometric::manifold_point_room]; // the points from the centres of mass, world
        vec3 arm_b[geometric::manifold_point_room];
        fp64 approach[geometric::manifold_point_room]; // the normal velocity, below 0 approaching
      };

      // How far a body has moved since the step's start, and turned, as a vector. In one cache
      // line, as every pair reads both for its other body.
      struct body_move {
        alignas( 64 ) vec3 moved;
        vec3 turned;
      };

      // The bodies' poses at the step's start, which the contacts' linearisation reads, and each
      // body's displacement from them (position, and rotation as a vector), kept current as the
      // bodies move so a contact row's value is a few dot products. A static body's stays 0.
      struct avbd_start {
        vec3      *position;
        quat      *rotation;
        body_move *move;
      };

      inline void grow( avbd_line &l, fp64 c ) {
        for( int side = 0; side < 2; ++side ) {
          l.penalty[side] =
            std::fmin( l.penalty[side] + l.ramp[side] * std::fabs( c ), l.most[side] );
        }
      }

      // The friction bounds from the points, each pushing with the larger of its multiplier and
      // last step's whole force, unless it slides: the multiplier alone lacks what the stiffness
      // carries, half the load at 2 iterations. The tangents to mu times the summed pushes, the
      // twist to mu times each one by its lever (Box3D's), the rolling to its share of mu times
      // each one by its lever, up to the reach.
      inline void set_friction_bounds( avbd_contact &c ) {
        fp64 total = 0, twist = 0, rolling = 0;
        for( uint32 k = 0; k < c.count; ++k ) {
          const fp64 lambda = c.point[k].push.lambda;
          const fp64 push   = lambda < 0 ? std::fmax( -lambda, c.point[k].last ) : 0;
          total += push;
          twist += push * c.point[k].lever;
          rolling += push * std::fmin( c.point[k].lever, rolling_reach );
        }
        c.bound_t = c.friction * total;
        c.bound_w = c.friction * twist;
        c.bound_r = c.rolling * c.friction * rolling;
      }

      // Whether the pair's friction can push. If not, its stiffness is left out of the bodies'
      // matrices.
      inline bool grips( const avbd_contact &c ) { return c.bound_t > 0 || c.bound_w > 0; }

      // How far the pair's bodies have moved against each other since the step's start.
      struct pair_move {
        vec3 moved; // A less B
        vec3 turned_a, turned_b;
      };

      inline pair_move move_of( const avbd_start &st, const avbd_contact &c ) {
        return pair_move{
          st.move[c.a].moved - st.move[c.b].moved, st.move[c.a].turned, st.move[c.b].turned
        };
      }

      // A point's gap: `left` of an overlap is left for later steps, and a gap is kept whole, so a
      // speculative point acts only once the gap closes. `along` is the bodies' move along the
      // normal.
      inline fp64 gap_of(
        const avbd_contact &c, uint32 k, const pair_move &m, fp64 along, fp64 left
      ) {
        const fp64 c0 = c.point[k].push.c0;
        return c0 - left * std::fmin( c0, 0.0 ) + along + dot( c.point[k].turn[0], m.turned_a ) +
               dot( c.point[k].turn[1], m.turned_b );
      }

      // The friction lines' values: the slide along the tangents, the twist, the roll about them,
      // with the share `corrected` of what they started the step with.
      struct rub_values {
        fp64 of[rub_lines];
      };

      inline rub_values rub_of( const avbd_contact &c, const pair_move &m, fp64 corrected ) {
        rub_values v;
        const vec3 turned = m.turned_a - m.turned_b;
        for( int i = 0; i < 2; ++i ) {
          v.of[rub_slide + i] = corrected * c.rub[rub_slide + i].c0 + dot( c.tangent[i], m.moved ) +
                                dot( c.slide[i][0], m.turned_a ) + dot( c.slide[i][1], m.turned_b );
          v.of[rub_roll + i]  = corrected * c.rub[rub_roll + i].c0 + dot( c.tangent[i], turned );
        }
        v.of[rub_twist] = corrected * c.rub[rub_twist].c0 + dot( c.normal, turned );
        return v;
      }

      // The dual pass on two lines whose force together is held to a bound.
      inline void update_pair( avbd_line *l, const fp64 *c, fp64 bound ) {
        fp64       f0 = std::fmin( l[0].penalty[0], l[0].penalty[1] ) * c[0] + l[0].lambda;
        fp64       f1 = std::fmin( l[1].penalty[0], l[1].penalty[1] ) * c[1] + l[1].lambda;
        const fp64 l2 = f0 * f0 + f1 * f1;
        if( l2 > bound * bound ) {
          const fp64 s = bound / std::sqrt( l2 );
          f0 *= s;
          f1 *= s;
        } else {
          grow( l[0], c[0] );
          grow( l[1], c[1] );
        }
        l[0].lambda = f0;
        l[1].lambda = f1;
      }

      // The dual pass on a pair: the points, the bounds they give, then the friction.
      inline void update_contact( avbd_contact &c, const avbd_start &st, const avbd_options &o ) {
        const pair_move m     = move_of( st, c );
        const fp64      along = dot( c.normal, m.moved );
        for( uint32 k = 0; k < c.count; ++k ) {
          avbd_line &l   = c.point[k].push;
          const fp64 gap = gap_of( c, k, m, along, o.tuning.overlap_left );
          l.lambda = std::fmin( std::fmin( l.penalty[0], l.penalty[1] ) * gap + l.lambda, 0.0 );
          if( l.lambda < 0 ) {
            grow( l, gap );
          }
        }
        set_friction_bounds( c );
        if( !grips( c ) ) {
          for( avbd_line &l : c.rub ) {
            l.lambda = 0;
          }
          return;
        }
        const rub_values v = rub_of( c, m, 1 - o.tuning.slip_left );
        update_pair( c.rub + rub_slide, v.of + rub_slide, c.bound_t );
        if( c.rolling > 0 ) {
          update_pair( c.rub + rub_roll, v.of + rub_roll, c.bound_r );
        }
        avbd_line &l = c.rub[rub_twist];
        const fp64 w = std::fmin( l.penalty[0], l.penalty[1] ) * v.of[rub_twist] + l.lambda;
        if( std::fabs( w ) < c.bound_w ) {
          grow( l, v.of[rub_twist] );
        }
        l.lambda = std::fmin( std::fmax( w, -c.bound_w ), c.bound_w );
      }

      // The effective mass of a row with these Jacobians, from the bodies' inverse masses and world
      // inverse inertias.
      inline fp64 effective_mass(
        const body &ba, const body &bb, const vec3 &ja_ang, const vec3 &jb_ang
      ) {
        const fp64 k = ba.inverse_mass + bb.inverse_mass +
                       dot( ja_ang, ba.inverse_inertia * ja_ang ) +
                       dot( jb_ang, bb.inverse_inertia * jb_ang );
        return k > 0 ? 1 / k : 0;
      }

      // What a neighbour counts for when a body shares its stiffness out over its contacts: 1, or
      // its mass over the body's when it is lighter. Else a large body follows the errors of the
      // small ones lying on it and trembles.
      inline fp64 neighbour_weight( const body &self, const body &other ) {
        return other.inverse_mass > self.inverse_mass ? self.inverse_mass / other.inverse_mass : 1;
      }

      // A line with last step's multiplier and stiffnesses.
      inline avbd_line line_of( fp64 c0, fp64 lambda, fp64 penalty_a, fp64 penalty_b ) {
        avbd_line l;
        l.c0         = c0;
        l.lambda     = lambda;
        l.penalty[0] = penalty_a;
        l.penalty[1] = penalty_b;
        return l;
      }

      // What a line's stiffnesses are counted in, per side: the body's mass as the line sees it, over
      // h^2, times its share. For the angular Jacobians ja and jb and the linear one's squared
      // length ll: 1, or 0 for a line that only turns the bodies.
      struct line_softness {
        fp64 of[2];
      };

      inline line_softness softness_of(
        const body &ba, const body &bb, const vec3 &ja, const vec3 &jb, fp64 ll, fp64 h,
        const fp64 *share
      ) {
        const fp64 ka = ba.inverse_mass * ll + dot( ja, ba.inverse_inertia * ja );
        const fp64 kb = bb.inverse_mass * ll + dot( jb, bb.inverse_inertia * jb );
        const fp64 a  = ka > 0 ? share[0] / ( ka * h * h ) : 0;
        const fp64 b  = kb > 0 ? share[1] / ( kb * h * h ) : 0;
        // one that can't move takes the other's
        return line_softness{ { a > 0 ? a : b, b > 0 ? b : a } };
      }

      // Sets a line's ramps and caps, and holds the stiffnesses it carried between start and cap:
      // each so many times the softness.
      inline void set_stiffness(
        avbd_line &l, const line_softness &soft, fp64 start, fp64 ramp, fp64 most
      ) {
        for( int side = 0; side < 2; ++side ) {
          const fp64 s    = soft.of[side];
          l.ramp[side]    = ramp * s;
          l.most[side]    = most * s;
          l.penalty[side] = std::fmin( std::fmax( l.penalty[side], start * s ), l.most[side] );
        }
      }

      // The stiffnesses of all of a pair's lines. Beside a sleeper the normals' may only grow
      // slowly (avbd_tuning::asleep_growth).
      inline void set_pair_stiffness(
        avbd_contact &c, const body &ba, const body &bb, const avbd_tuning &t, fp64 h,
        const fp64 *share
      ) {
        const bool asleep = ba.asleep || bb.asleep;
        const fp64 rise   = ( 1 + t.asleep_growth ) / t.normal_start;
        for( uint32 k = 0; k < c.count; ++k ) {
          avbd_point   &p    = c.point[k];
          line_softness soft = softness_of( ba, bb, p.turn[0], p.turn[1], 1, h, share );
          for( int side = 0; side < 2 && asleep; ++side ) {
            if( p.push.penalty[side] > 0 ) {
              soft.of[side] = std::fmin( soft.of[side], p.push.penalty[side] * rise );
            }
          }
          set_stiffness( p.push, soft, t.normal_start, t.ramp, t.most );
        }
        const fp64 slow = t.ramp * t.friction_ramp;
        for( int i = 0; i < 2; ++i ) {
          const vec3 &along = c.tangent[i];
          set_stiffness(
            c.rub[rub_slide + i], softness_of( ba, bb, c.slide[i][0], c.slide[i][1], 1, h, share ),
            1, slow, t.most
          );
          set_stiffness(
            c.rub[rub_roll + i], softness_of( ba, bb, along, along, 0, h, share ), 1, t.ramp, t.most
          );
        }
        set_stiffness(
          c.rub[rub_twist], softness_of( ba, bb, c.normal, c.normal, 0, h, share ), 1, slow, t.most
        );
      }

      // The parts of a pair's record that are its shape: its points from the manifold, and the
      // tangents and the twist at the friction centre, the mean of the points' midpoints. For the
      // bodies' positions at the step's start. Returns that centre from each body's.
      struct pair_centre {
        vec3 a, b;
      };

      inline pair_centre set_shape(
        avbd_contact &c, const world &w, const geometric::manifold_point *points,
        const avbd_start &st, uint32 pair
      ) {
        const contact_key &p  = w.contacts.keys[pair];
        const body        &ba = w.bodies[p.a];
        const body        &bb = w.bodies[p.b];
        const vec3         n  = w.contacts.manifolds[pair].normal;
        c.a                   = p.a;
        c.b                   = p.b;
        c.count               = p.count;
        c.pair                = pair;
        c.friction            = std::sqrt( ba.friction * bb.friction );
        c.rolling             = std::fmax( ba.rolling, bb.rolling );
        c.normal              = n;
        c.tangent[0]          = any_perpendicular( n );
        c.tangent[1]          = cross( n, c.tangent[0] );
        vec3 mid[geometric::manifold_point_room], centre( 0, 0, 0 );
        // the same on each body: another place while the pair has yet to meet
        pair_centre out = { vec3( 0, 0, 0 ), vec3( 0, 0, 0 ) };
        for( uint32 k = 0; k < c.count; ++k ) {
          const geometric::manifold_point &mp   = points[k];
          const vec3                       half = n * ( mp.distance * 0.5 );
          mid[k]                                = ( mp.point_a + mp.point_b ) * 0.5;
          centre                                = centre + mid[k];
          c.arm_a[k]                            = mp.point_a - st.position[p.a];
          c.arm_b[k]                            = mp.point_b - st.position[p.b];
          out.a                                 = out.a + ( c.arm_a[k] - half );
          out.b                                 = out.b + ( c.arm_b[k] + half );
          c.point[k].turn[0]                    = cross( c.arm_a[k], n );
          c.point[k].turn[1]                    = -cross( c.arm_b[k], n );
          c.point[k].push.c0                    = mp.distance;
        }
        centre = centre / fp64( c.count );
        out.a  = out.a / fp64( c.count );
        out.b  = out.b / fp64( c.count );
        for( uint32 k = 0; k < c.count; ++k ) {
          const vec3 d     = mid[k] - centre;
          c.point[k].lever = len( d - n * dot( d, n ) );
        }
        for( int i = 0; i < 2; ++i ) {
          c.slide[i][0] = cross( out.a, c.tangent[i] );
          c.slide[i][1] = -cross( out.b, c.tangent[i] );
        }
        return out;
      }

      // A pair's record, with what the last step left carried over. Built in place, as it is
      // large, and before the bodies' velocities change.
      inline void set_contact(
        avbd_contact &c, const world &w, const geometric::manifold_point *points,
        const avbd_start &st, const avbd_contact_memory &memory, uint32 pair, const avbd_options &o
      ) {
        const pair_centre centre = set_shape( c, w, points, st, pair );
        const body       &ba     = w.bodies[c.a];
        const body       &bb     = w.bodies[c.b];
        const vec3        n      = c.normal;
        const fp64        keep = o.tuning.force_kept, push = normal_keep( o );
        for( uint32 k = 0; k < c.count; ++k ) {
          const avbd_point_memory &s = memory.point[k];
          c.approach[k]              = dot( n, ba.velocity - bb.velocity ) +
                                       dot( c.point[k].turn[0], ba.angular_velocity ) +
                                       dot( c.point[k].turn[1], bb.angular_velocity );
          c.point[k].last            = s.push;
          c.point[k].push            = line_of(
            c.point[k].push.c0, s.lambda_n * keep, s.penalty[0] * push, s.penalty[1] * push
          );
        }
        const avbd_friction_memory &held = memory.friction;
        const fp64 keep_roll             = c.rolling > 0 ? keep : 0; // none once nothing resists it
        for( int i = 0; i < 2; ++i ) {
          c.rub[rub_slide + i] = line_of(
            dot( c.tangent[i], held.slid ), dot( held.lambda_t, c.tangent[i] ) * keep,
            held.penalty[0][i], held.penalty[1][i]
          );
          c.rub[rub_roll + i] = line_of(
            dot( held.rolled, c.tangent[i] ), dot( held.lambda_r, c.tangent[i] ) * keep_roll,
            held.rolling_penalty[0][i], held.rolling_penalty[1][i]
          );
        }
        c.rub[rub_twist] =
          line_of( held.twisted, held.lambda_w * keep, held.penalty[0][2], held.penalty[1][2] );
        // the last step's pushes count less the faster the pair slides (avbd_tuning)
        const vec3 slip  = ba.velocity + cross( ba.angular_velocity, centre.a ) - bb.velocity -
                           cross( bb.angular_velocity, centre.b );
        const fp64 speed = len( slip - n * dot( slip, n ) );
        const fp64 fade  = 2 - speed / o.tuning.slide_speed;
        for( uint32 k = 0; k < c.count; ++k ) {
          c.point[k].last *= std::fmin( std::fmax( fade, 0.0 ), 1.0 );
        }
        set_friction_bounds( c );
      }

      // Whether a pair hits: one of its points closes this step at more than impact_speed.
      inline bool hits( const avbd_contact &c, fp64 impact_speed, fp64 h ) {
        for( uint32 k = 0; k < c.count; ++k ) {
          if( c.approach[k] + std::fmax( c.point[k].push.c0, 0.0 ) / h < -impact_speed ) {
            return true;
          }
        }
        return false;
      }

      // A contact point that comes back from the other body: its normal, its arms at the step's
      // start and the speed along the normal there (below 0 approaching).
      struct bounce_point {
        uint32 a, b;
        vec3   normal, arm_a, arm_b;
        fp64   approach, restitution;
      };

      // Gives the point its bounce by an impulse, with `pushed` its normal impulse so far, held to
      // push only. Returns the new one. The arms are the step's start's, as the approach speed's,
      // the spins and the inertias are (turn_spins comes after). With arms turned to the end, a
      // cube that spun fast came off the ground with a tenth more energy than it had.
      inline fp64 bounce( world &w, const bounce_point &p, fp64 pushed ) {
        body      &ba = w.bodies[p.a];
        body      &bb = w.bodies[p.b];
        const fp64 vn = dot(
          p.normal, ( ba.velocity + cross( ba.angular_velocity, p.arm_a ) ) -
                      ( bb.velocity + cross( bb.angular_velocity, p.arm_b ) )
        );
        const vec3 ja    = cross( p.arm_a, p.normal );
        const vec3 jb    = cross( p.arm_b, p.normal );
        const fp64 mass  = effective_mass( ba, bb, ja, jb );
        const fp64 held  = std::fmax( pushed + ( -p.restitution * p.approach - vn ) * mass, 0.0 );
        const fp64 apply = held - pushed;
        ba.velocity      = ba.velocity + p.normal * ( apply * ba.inverse_mass );
        ba.angular_velocity = ba.angular_velocity + ba.inverse_inertia * ( ja * apply );
        bb.velocity         = bb.velocity - p.normal * ( apply * bb.inverse_mass );
        bb.angular_velocity = bb.angular_velocity - bb.inverse_inertia * ( jb * apply );
        return held;
      }

      // Friction sticks when its force is below this share of its bound. One that slides is scaled
      // to the bound itself, so compared with all of it, rounding would decide.
      constexpr fp64 below_bound = 1 - 1e-9;

      // How far a pair has slid, rolled and twisted by the step's end, each since its friction last
      // gave way: a row at its bound slips, and starts again from nothing.
      inline void store_slip(
        const avbd_contact &c, const pair_move &m, avbd_friction_memory &to
      ) {
        // the step's own move, without what it started from
        const rub_values v  = rub_of( c, m, 0 );
        const fp64       f0 = c.rub[rub_slide + 0].lambda, f1 = c.rub[rub_slide + 1].lambda;
        const fp64       r = std::hypot( c.rub[rub_roll + 0].lambda, c.rub[rub_roll + 1].lambda );
        to.slid = to.rolled = vec3( 0, 0, 0 );
        to.twisted          = 0;
        if( c.bound_t > 0 && std::sqrt( f0 * f0 + f1 * f1 ) < c.bound_t * below_bound ) {
          to.slid = c.tangent[0] * ( c.rub[rub_slide + 0].c0 + v.of[rub_slide + 0] ) +
                    c.tangent[1] * ( c.rub[rub_slide + 1].c0 + v.of[rub_slide + 1] );
        }
        if( r < c.bound_r * below_bound ) {
          to.rolled = c.tangent[0] * ( c.rub[rub_roll + 0].c0 + v.of[rub_roll + 0] ) +
                      c.tangent[1] * ( c.rub[rub_roll + 1].c0 + v.of[rub_roll + 1] );
        }
        if( std::fabs( c.rub[rub_twist].lambda ) < c.bound_w * below_bound ) {
          to.twisted = c.rub[rub_twist].c0 + v.of[rub_twist];
        }
      }

      // Stores a pair back to its memory for the next step.
      inline void store_contact(
        const avbd_contact &c, avbd_contact_memory &to, const avbd_start &st, const avbd_options &o
      ) {
        const pair_move m     = move_of( st, c );
        const fp64      along = dot( c.normal, m.moved );
        for( uint32 k = 0; k < c.count; ++k ) {
          const avbd_line   &l = c.point[k].push;
          avbd_point_memory &s = to.point[k];
          // the whole push, with what the last iteration's stiffness carried
          const fp64 stiff = std::fmax( l.penalty[0], l.penalty[1] );
          s.push =
            std::fmax( -l.lambda - stiff * gap_of( c, k, m, along, o.tuning.overlap_left ), 0.0 );
          s.lambda_n   = l.lambda;
          s.penalty[0] = l.penalty[0];
          s.penalty[1] = l.penalty[1];
        }
        const fp64 f0 = c.rub[rub_slide + 0].lambda, f1 = c.rub[rub_slide + 1].lambda;
        to.friction.lambda_t = c.tangent[0] * f0 + c.tangent[1] * f1;
        to.friction.lambda_w = c.rub[rub_twist].lambda;
        to.friction.lambda_r =
          c.tangent[0] * c.rub[rub_roll + 0].lambda + c.tangent[1] * c.rub[rub_roll + 1].lambda;
        for( int side = 0; side < 2; ++side ) {
          for( int k = 0; k < 2; ++k ) {
            to.friction.penalty[side][k]         = c.rub[rub_slide + k].penalty[side];
            to.friction.rolling_penalty[side][k] = c.rub[rub_roll + k].penalty[side];
          }
          to.friction.penalty[side][2] = c.rub[rub_twist].penalty[side];
        }
        store_slip( c, m, to.friction );
      }

      // The impulse that a pair of `count` points gave A over `h`, from its memory: a row's force
      // on A is minus its multiplier along its Jacobian.
      inline void store_impulse(
        uint32 count, const avbd_contact_memory &m, contact_impulse &to, contact_blow &blow, fp64 h
      ) {
        for( uint32 k = 0; k < count; ++k ) {
          to.normal[k]  = std::fmax( -m.point[k].lambda_n, 0.0 ) * h;
          blow.given[k] = to.normal[k];
        }
        to.friction = m.friction.lambda_t * -h;
        to.twist    = m.friction.lambda_w * -h;
        to.rolling  = m.friction.lambda_r * -h;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
