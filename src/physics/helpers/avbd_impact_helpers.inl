#pragma once

#include "avbd_energy_helpers.inl"
#include "avbd_hit_helpers.inl"
#include "avbd_joint_overlap_helpers.inl"

// Impacts of jointed bodies, taken before the step. BDF2 goes on from a body's last move, so one
// that the step stops would leave with half the speed it came with, and an implicit Euler step
// instead damps all of a tumbling tree. So the speed that an impact takes is taken first, by equal
// and opposite pushes along the contacts, joints and limits of the trees that are hit, and the
// bodies' past gets the same change, as if they had always gone that way.

namespace styx {
  namespace physics {
    namespace helpers {
      // Changes a body's past by what its velocity changed, as if it had always gone that way.
      inline void change_past( avbd_body_memory &m, const vec3 &dv, const vec3 &dw, fp64 h ) {
        m.previous_velocity = m.previous_velocity + dv;
        m.previous_angular  = m.previous_angular + dw;
        m.last_moved        = m.last_moved + dv * h;
        m.last_turned       = m.last_turned + dw * h;
      }

      enum impact_kind : uint8 {
        impact_joint, // both ways
        impact_push,  // apart only
        impact_slide, // friction, within what its contact point pushes
      };

      // One row of the passes: its Jacobians, along jl on A and against it on B, the speed it is
      // to have and its impulse so far. A slide has the row of its point's push and the friction.
      struct impact_row {
        uint32      a, b;
        vec3        jl, ja, jb;
        fp64        mass, target, impulse;
        impact_kind kind;
        uint32      push;
        fp64        friction;
      };

      inline impact_row impact_row_of(
        const world &w, uint32 a, uint32 b, impact_kind kind, const vec3 &jl, const vec3 &ja,
        const vec3 &jb
      ) {
        const body &ba = w.bodies[a];
        const body &bb = w.bodies[b];
        const fp64  k  = dot( jl, jl ) * ( ba.inverse_mass + bb.inverse_mass ) +
                         dot( ja, ba.inverse_inertia * ja ) + dot( jb, bb.inverse_inertia * jb );
        impact_row  r;
        r.a      = a;
        r.b      = b;
        r.jl     = jl;
        r.ja     = ja;
        r.jb     = jb;
        r.mass   = k > 0 ? 1 / k : 0;
        r.target = r.impulse = 0;
        r.kind               = kind;
        r.push               = 0;
        r.friction           = 0;
        return r;
      }

      // A limit's row with the forces that it takes at the joint's anchors to leave the gap between
      // them as it was. Without these its row and the anchors' undo each other's work where a
      // body's weight is far out from its anchor: four passes took 15% of the speed off a bar.
      inline impact_row with_anchors( const world &w, const avbd_joint &j, const impact_row &r ) {
        const body &ba = w.bodies[r.a];
        const body &bb = w.bodies[r.b];
        const vec3 &a = j.arm[0], &b = j.arm[1];
        vec3        k[3]; // what a unit force along each axis does to the gap
        for( uint32 i = 0; i < 3; ++i ) {
          const vec3 e = world_axis( i );
          k[i]         = e * ( ba.inverse_mass + bb.inverse_mass ) +
                         cross( ba.inverse_inertia * cross( a, e ), a ) +
                         cross( bb.inverse_inertia * cross( b, e ), b );
        }
        const vec3 opens =
          cross( ba.inverse_inertia * r.ja, a ) - cross( bb.inverse_inertia * r.jb, b );
        const vec3 force = inverse( mat3( k[0], k[1], k[2] ) ) * -opens;
        impact_row out   = impact_row_of(
          w, r.a, r.b, r.kind, force, r.ja + cross( a, force ), r.jb - cross( b, force )
        );
        out.target = r.target;
        return out;
      }

      // How fast a row's value grows before the passes, as they start with no impulse.
      inline fp64 speed_of( const world &w, const impact_row &r ) {
        return row_speed( w.bodies[r.a], w.bodies[r.b], r.jl, r.ja, r.jb );
      }

      inline void solve_impact_row( world &w, impact_row *rows, impact_row &r ) {
        const fp64 wanted = r.impulse - r.mass * ( speed_of( w, r ) - r.target );
        fp64       held   = wanted;
        switch( r.kind ) {
          case impact_joint: {
          } break;
          case impact_push: {
            held = std::fmax( wanted, 0.0 );
          } break;
          case impact_slide: {
            const fp64 most = r.friction * rows[r.push].impulse;
            held            = std::fmin( std::fmax( wanted, -most ), most );
          } break;
        }
        push_pair( w.bodies[r.a], w.bodies[r.b], r.jl, r.ja, r.jb, held - r.impulse );
        r.impulse = held;
      }

      // The normal row of contact i's point k. It may close its gap within the step, and bounces
      // where it would close it faster than the world's threshold.
      inline impact_row point_row(
        const world &w, uint32 i, const geometric::manifold_point &p, fp64 h
      ) {
        const contact_key &c  = w.contacts.keys[i];
        const body        &ba = w.bodies[c.a];
        const body        &bb = w.bodies[c.b];
        const vec3         n  = w.contacts.manifolds[i].normal;
        const vec3         ra = p.point_a - ba.position, rb = p.point_b - bb.position;
        impact_row         r =
          impact_row_of( w, c.a, c.b, impact_push, n, cross( ra, n ), -cross( rb, n ) );
        r.target         = -std::fmax( p.distance, 0.0 ) / h;
        const fp64 speed = speed_of( w, r );
        const fp64 give  = std::fmax( ba.restitution, bb.restitution );
        if( give > 0 && speed < r.target && speed <= -w.restitution_threshold ) {
          // Up here it has yet to fall the gap, and has the bounce ahead of it: it gets the speed
          // that takes it as high as if it had bounced down there.
          const fp64 up     = ba.inverse_mass > 0 ? dot( w.gravity, n ) : 0;
          const fp64 other  = bb.inverse_mass > 0 ? dot( w.gravity, n ) : 0;
          const fp64 fall   = 2 * ( up - other ) * std::fmax( p.distance, 0.0 );
          const fp64 square = give * give * ( speed * speed - fall ) + fall;
          r.target          = square > 0 ? std::sqrt( square ) : r.target;
        }
        return r;
      }

      // The friction row of the same point, along the way it slides.
      inline impact_row slide_row( const world &w, uint32 i, const geometric::manifold_point &p ) {
        const contact_key &c    = w.contacts.keys[i];
        const body        &ba   = w.bodies[c.a];
        const body        &bb   = w.bodies[c.b];
        const vec3         n    = w.contacts.manifolds[i].normal;
        const vec3         half = n * ( p.distance * 0.5 );
        const vec3         ra = p.point_a - half - ba.position, rb = p.point_b + half - bb.position;
        const vec3         slip  = ba.velocity + cross( ba.angular_velocity, ra ) - bb.velocity -
                                   cross( bb.angular_velocity, rb );
        const vec3         along = slip - n * dot( slip, n );
        const fp64         speed = len( along );
        const vec3         t     = speed > 1e-6 ? along / speed : any_perpendicular( n );
        impact_row         r =
          impact_row_of( w, c.a, c.b, impact_slide, t, cross( ra, t ), -cross( rb, t ) );
        r.friction = std::sqrt( ba.friction * bb.friction );
        return r;
      }

      // The rows of a joint's limits: the one that its angle is nearer to, and a ball's tilt.
      struct limit_rows {
        impact_row row[2];
        uint32     count;
      };

      inline limit_rows limit_rows_of( const world &w, const avbd_joint &j, fp64 h ) {
        const vec3 none( 0, 0, 0 );
        limit_rows out;
        out.count = 0;
        for( const uint32 k : { turn_stop, turn_lean } ) {
          if( !j.has[k] ) {
            continue;
          }
          impact_row &r = out.row[out.count++];
          r        = impact_row_of( w, j.a, j.b, impact_push, none, j.turn[0][k], j.turn[1][k] );
          r.target = -std::fmax( j.line[turn_from + k].c0, 0.0 ) / h;
        }
        return out;
      }

      // The trees of joints with a contact or a limit that closes faster than impact_speed.
      struct hit_trees {
        const uint32 *root; // per body, its tree
        uint8        *hit;  // per tree
        bool          any;
        usize         room; // for impact_rows_of, rows at most
      };

      inline hit_trees find_hit_trees(
        const world &w, const joint_rows &js, const moved_points &points, const avbd_tuning &t,
        fp64 h, mem::arena_ref scratch
      ) {
        const contact_set  &cs    = w.contacts;
        algo::disjoint_sets trees = listed_sets( w, scratch );
        for( uint32 i = 0; i < js.count; ++i ) {
          join_moving( trees, w, js.items[i].a, js.items[i].b );
        }
        algo::flatten( trees, listed_slots( w ) );
        hit_trees r = { trees.root.data, clear_marks( w, scratch ), false, 1 };
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_key &c        = cs.keys[i];
          const bool         joined_a = is_joined( js, c.a ), joined_b = is_joined( js, c.b );
          if( !joined_a && !joined_b ) {
            continue;
          }
          r.room += 2 * c.count;
          for( uint32 k = 0; k < c.count; ++k ) {
            const impact_row row = point_row( w, i, points_of( cs, points, i )[k], h );
            if( speed_of( w, row ) - row.target < -t.impact_speed ) {
              r.hit[r.root[c.a]] |= joined_a ? 1 : 0;
              r.hit[r.root[c.b]] |= joined_b ? 1 : 0;
              r.any = true;
            }
          }
        }
        for( uint32 i = 0; i < js.count; ++i ) {
          const avbd_joint &j = js.items[i];
          r.room += 7;
          const limit_rows limits = limit_rows_of( w, j, h );
          for( uint32 k = 0; k < limits.count; ++k ) {
            const impact_row &row   = limits.row[k];
            const fp64        reach = std::fmax( len( j.arm[0] ), len( j.arm[1] ) );
            if( ( speed_of( w, row ) - row.target ) * reach < -t.impact_speed ) {
              r.hit[r.root[moving_end( w, j )]] = 1;
              r.any                             = true;
            }
          }
        }
        return r;
      }

      // The rows of the trees that are hit: contacts first, so that the joints get the last word.
      struct impact_rows {
        impact_row *row;
        uint32     *point;    // per row of a contact, its point's place in take_impacts' result
        uint32      touching; // rows of contacts, each point's push and its slide
        uint32      count;
      };

      inline impact_rows impact_rows_of(
        const world &w, const joint_rows &js, const moved_points &points, const hit_trees &trees,
        fp64 h, mem::arena_ref scratch
      ) {
        const contact_set &cs = w.contacts;
        const vec3         none( 0, 0, 0 );
        impact_rows        r;
        r.row   = scratch.push_array<impact_row>( trees.room );
        r.point = scratch.push_array<uint32>( trees.room );
        r.count = 0;
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_key &c    = cs.keys[i];
          const bool         in_a = is_joined( js, c.a ) && trees.hit[trees.root[c.a]];
          const bool         in_b = is_joined( js, c.b ) && trees.hit[trees.root[c.b]];
          for( uint32 k = 0; k < c.count && ( in_a || in_b ); ++k ) {
            r.point[r.count]        = geometric::manifold_point_room * i + k;
            r.row[r.count]          = point_row( w, i, points_of( cs, points, i )[k], h );
            r.row[r.count + 1]      = slide_row( w, i, points_of( cs, points, i )[k] );
            r.row[r.count + 1].push = r.count;
            r.count += 2;
          }
        }
        r.touching = r.count;
        for( uint32 i = 0; i < js.count; ++i ) {
          const avbd_joint &j = js.items[i];
          if( j.spring || !trees.hit[trees.root[moving_end( w, j )]] ) {
            continue;
          }
          for( uint32 k = 0; k < 3; ++k ) {
            r.row[r.count++] = impact_row_of(
              w, j.a, j.b, impact_joint, world_axis( k ), pin_turn( j, k, 0 ), pin_turn( j, k, 1 )
            );
          }
          for( uint32 k = 0; k < 2 && j.source->hinge; ++k ) {
            r.row[r.count++] =
              impact_row_of( w, j.a, j.b, impact_joint, none, j.turn[0][k], j.turn[1][k] );
          }
          const limit_rows limits = limit_rows_of( w, j, h );
          for( uint32 k = 0; k < limits.count; ++k ) {
            r.row[r.count++] = with_anchors( w, j, limits.row[k] );
          }
        }
        return r;
      }

      // Takes the speed that impacts take from the trees of joints, before the step: those with a
      // contact or a limit that closes faster than impact_speed. Returns what the impacts pushed,
      // for the contacts' reported impulses: point k of contact i is at manifold_point_room * i +
      // k. Null when nothing hit.
      //
      // Takes 5 bytes per body, and where a tree is hit a row of 192 bytes for each line of its
      // joints and two for each point of its contacts, 48 bytes per body and 32 per contact from
      // scratch.
      inline const fp64 *take_impacts(
        world &w, col::slice<const uint32> touched, avbd_state &state, const joint_rows &js,
        const moved_points &points, const avbd_tuning &t, fp64 h, mem::arena_ref scratch
      ) {
        const hit_trees trees = find_hit_trees( w, js, points, t, h, scratch );
        if( !trees.any ) {
          return nullptr;
        }
        const impact_rows rows     = impact_rows_of( w, js, points, trees, h, scratch );
        vec3             *velocity = scratch.push_array<vec3>( w.body_count );
        vec3             *angular  = scratch.push_array<vec3>( w.body_count );
        for( const uint32 i : touched ) {
          velocity[i] = w.bodies[i].velocity;
          angular[i]  = w.bodies[i].angular_velocity;
        }
        // back and forth, so that a push gets through a tree either way
        for( uint32 pass = 0; pass < t.impact_passes; ++pass ) {
          for( uint32 i = 0; i < rows.count; ++i ) {
            solve_impact_row( w, rows.row, rows.row[pass % 2 == 0 ? i : rows.count - 1 - i] );
          }
        }
        for( const uint32 i : touched ) {
          const vec3 dv = w.bodies[i].velocity - velocity[i];
          const vec3 dw = w.bodies[i].angular_velocity - angular[i];
          change_past( state.bodies[i], dv, dw, h );
        }
        fp64 *pushed = scratch.push_array_zeroed<fp64>(
          usize( w.contacts.count ) * geometric::manifold_point_room
        );
        for( uint32 i = 0; i < rows.touching; i += 2 ) {
          pushed[rows.point[i]] = rows.row[i].impulse;
        }
        return pushed;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
