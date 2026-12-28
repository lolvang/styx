#pragma once

#include "avbd_body_helpers.inl"

// What AVBD does after the iterations of a step with a hit. Each body moved by the forces as they
// were at its own turn, so where the iterations didn't converge the two sides of a contact weren't
// pushed equally, and a ball that breaks a wall ends up with too much or too little momentum. Here
// the bodies on such contacts get their velocities anew, from one push per contact that is equal
// and opposite. Their positions stay.

namespace styx {
  namespace physics {
    namespace helpers {
      // What body i's pairs pushed it with, where it and the others stand now.
      inline void note_forces(
        uint32 i, const step_rows &s, const avbd_start &st, const avbd_tuning &t
      ) {
        for( uint32 k = s.first_pair[i]; k < s.first_pair[i + 1]; ++k ) {
          const uint32        at   = s.pair_index[k];
          const avbd_contact &c    = record_of( s, at );
          const int           side = c.a == i ? 0 : 1;
          body_sum            sum  = empty_sum();
          add_pair( sum, c, side, s, st, t );
          s.forces[at].push[side]  = sum.push;
          s.forces[at].twist[side] = sum.twist;
        }
      }

      // Per body, whether it is on a contact of two moving bodies whose sides were pushed so
      // unequally that the heavier one's speed is off by more than uneven_push over a second; null
      // when none is. 1 byte per body from scratch.
      inline const uint8 *mark_uneven(
        const world &w, const step_rows &s, uint32 count, const avbd_tuning &t,
        mem::arena_ref scratch
      ) {
        uint8 *uneven = scratch.push_array_zeroed<uint8>( w.body_count );
        bool   any    = false;
        for( uint32 i = 0; i < count; ++i ) {
          const algo::edge c  = s.ends[i];
          const fp64       ia = w.bodies[c.a].inverse_mass, ib = w.bodies[c.b].inverse_mass;
          if( ia == 0 || ib == 0 || !s.hit[c.a] ) {
            continue;
          }
          const vec3 excess = s.forces[i].push[0] + s.forces[i].push[1];
          if( len( excess ) * ( ia < ib ? ia : ib ) > t.uneven_push ) {
            uneven[c.a] = uneven[c.b] = 1;
            any                       = true;
          }
        }
        return any ? uneven : nullptr;
      }

      // Gives both bodies of a row the impulse p along it, on A along jl and on B against it.
      inline void push_pair(
        body &a, body &b, const vec3 &jl, const vec3 &ja, const vec3 &jb, fp64 p
      ) {
        a.velocity         = a.velocity + jl * ( p * a.inverse_mass );
        a.angular_velocity = a.angular_velocity + a.inverse_inertia * ( ja * p );
        b.velocity         = b.velocity - jl * ( p * b.inverse_mass );
        b.angular_velocity = b.angular_velocity + b.inverse_inertia * ( jb * p );
      }

      // How fast a row's value grows, m/s.
      inline fp64 row_speed(
        const body &a, const body &b, const vec3 &jl, const vec3 &ja, const vec3 &jb
      ) {
        return dot( jl, a.velocity - b.velocity ) + dot( ja, a.angular_velocity ) +
               dot( jb, b.angular_velocity );
      }

      // The impulses of a contact that still change: its points', their sum and the friction's.
      struct held_contact {
        uint32 record; // where its shape is
        fp64   push[geometric::manifold_point_room];
        fp64   all, drag[2];
      };

      // Makes a contact's forces equal and opposite and takes them to the velocities: a body that
      // starts afresh gets the whole of it, any other the difference to what it moved by. Between
      // two moving bodies the lighter one's force counts for more, by their masses, else only the
      // moving one's.
      inline held_contact share_force(
        world &w, const avbd_contact &c, const pair_force &f, const uint8 *afresh, fp64 h
      ) {
        body      &a = w.bodies[c.a], &b = w.bodies[c.b];
        const fp64 to_a      = a.inverse_mass / ( a.inverse_mass + b.inverse_mass );
        const bool both      = a.inverse_mass > 0 && b.inverse_mass > 0;
        const vec3 couple[2] = {
          f.twist[0] - cross( c.arm_a[0], f.push[0] ), f.twist[1] - cross( c.arm_b[0], f.push[1] )
        };
        // on A, and the opposite on B; the sums hold the forces' negatives
        const vec3 push   = both               ? f.push[0] * to_a - f.push[1] * ( 1 - to_a ) :
                            a.inverse_mass > 0 ? f.push[0] :
                                                 -f.push[1];
        const vec3 twist  = both               ? couple[0] * to_a - couple[1] * ( 1 - to_a ) :
                            a.inverse_mass > 0 ? couple[0] :
                                                 -couple[1];
        const vec3 arm[2] = { c.arm_a[0], c.arm_b[0] };
        for( int side = 0; side < 2; ++side ) {
          body      &to   = side == 0 ? a : b;
          const fp64 sign = side == 0 ? -h : h;
          vec3       dp = push * sign, dl = ( twist + cross( arm[side], push ) ) * sign;
          if( !afresh[side == 0 ? c.a : c.b] ) {
            dp = dp + f.push[side] * h;
            dl = dl + f.twist[side] * h;
          }
          to.velocity         = to.velocity + dp * to.inverse_mass;
          to.angular_velocity = to.angular_velocity + to.inverse_inertia * dl;
        }
        held_contact out;
        out.all     = std::fmax( -dot( push, c.normal ) * h, 0.0 );
        out.drag[0] = -dot( push, c.tangent[0] ) * h;
        out.drag[1] = -dot( push, c.tangent[1] ) * h;
        fp64 lambda = 0;
        for( uint32 k = 0; k < c.count; ++k ) {
          lambda += c.push[k].lambda;
        }
        for( uint32 k = 0; k < c.count; ++k ) {
          out.push[k] = out.all * ( lambda < 0 ? c.push[k].lambda / lambda : 1.0 / c.count );
        }
        return out;
      }

      // One pass over a contact: its friction stops the slide within what the points push, then
      // each point keeps the bodies from closing, or from closing a gap within the step. A push may
      // be taken back, down to none.
      inline void hold_contact( world &w, const avbd_contact &c, held_contact &g, fp64 h ) {
        body      &a = w.bodies[c.a], &b = w.bodies[c.b];
        const fp64 most = c.friction * g.all;
        for( int k = 0; k < 2; ++k ) {
          const vec3 &ja = c.slide[k][0], &jb = c.slide[k][1];
          const fp64  slide = row_speed( a, b, c.tangent[k], ja, jb );
          const fp64  drag  = g.drag[k] - effective_mass( a, b, ja, jb ) * slide;
          const fp64  held  = std::fmin( std::fmax( drag, -most ), most );
          push_pair( a, b, c.tangent[k], ja, jb, held - g.drag[k] );
          g.drag[k] = held;
        }
        for( uint32 k = 0; k < c.count; ++k ) {
          const vec3 &ja = c.turn[k][0], &jb = c.turn[k][1];
          const fp64  gap    = std::fmax( c.push[k].c0, 0.0 );
          const fp64  speed  = row_speed( a, b, c.normal, ja, jb ) + gap / h;
          const fp64  pushed = std::fmax( g.push[k] - effective_mass( a, b, ja, jb ) * speed, 0.0 );
          push_pair( a, b, c.normal, ja, jb, pushed - g.push[k] );
          g.all += pushed - g.push[k];
          g.push[k] = pushed;
        }
      }

      // Gives the bodies on contacts that were pushed unequally their velocities anew: from where
      // they would go by themselves and each contact's shared force, then in uneven_passes passes
      // over those contacts. Joined bodies keep theirs and get the difference. by_joint is null in
      // a world without joints. contact: per pair, the world's contact. Takes 1 byte per body, and
      // 2.2 KB per such contact, from scratch.
      inline void even_velocities(
        world &w, const step_rows &s, const avbd_start &st, const moved_points &points,
        const avbd_contact_memory *memory, const uint32 *contact, uint32 count,
        const algo::key_groups *by_joint, const avbd_tuning &t, fp64 h, mem::arena_ref scratch
      ) {
        const uint8 *uneven = mark_uneven( w, s, count, t, scratch );
        if( uneven == nullptr ) {
          return;
        }
        uint8 *afresh = scratch.push_array_zeroed<uint8>( w.body_count );
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i      = w.active.slots[nth];
          const bool   joined = by_joint != nullptr && by_joint->first[i] < by_joint->first[i + 1];
          if( uneven[i] && !joined ) {
            body &b            = w.bodies[i];
            b.velocity         = ( s.inertial[i] - st.position[i] ) / h;
            b.angular_velocity = rotation_delta( s.turn[i], st.rotation[i] ) / h;
            afresh[i]          = 1;
          }
        }
        uint32 *pair = scratch.push_array<uint32>( count );
        uint32  kept = 0;
        for( uint32 i = 0; i < count; ++i ) {
          if( uneven[s.ends[i].a] || uneven[s.ends[i].b] ) {
            pair[kept++] = i;
          }
        }
        // their shape as the step began, and the points' forces as it left them
        avbd_contact *shape = scratch.push_array<avbd_contact>( kept );
        held_contact *held  = scratch.push_array<held_contact>( kept );
        for( uint32 q = 0; q < kept; ++q ) {
          const uint32  at = contact[pair[q]];
          avbd_contact &c  = shape[q];
          set_shape( c, w, points_of( w.contacts, points, at ), st, at );
          for( uint32 k = 0; k < c.count; ++k ) {
            c.push[k].lambda = memory[at].point[k].lambda_n;
          }
          held[q]        = share_force( w, c, s.forces[pair[q]], afresh, h );
          held[q].record = q;
        }
        // back and forth, so that a push gets through a row of bodies either way
        for( uint32 pass = 0; pass < t.uneven_passes; ++pass ) {
          for( uint32 i = 0; i < kept; ++i ) {
            held_contact &g = held[pass % 2 == 0 ? i : kept - 1 - i];
            hold_contact( w, shape[g.record], g, h );
          }
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
