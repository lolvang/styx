#pragma once

#include "avbd_tree_helpers.inl"

// The energy that AVBD's joints lose: an implicit step damps what swings. Joint trees therefore
// step by BDF2, which damps far less, and one that only swings gets back what is still lost.

namespace styx {
  namespace physics {
    namespace helpers {
      // The energy, 1/2 w^T I w in its own frame, that a body has turning by `spin`, or as it does.
      inline fp64 turning_energy( const body &b, const vec3 &spin ) {
        const vec3 wl = rotate( spin, conj( b.rotation ) );
        return 0.5 * dot( wl, b.inertia_local * wl );
      }
      inline fp64 turning_energy( const body &b ) {
        return turning_energy( b, b.angular_velocity );
      }

      // The turning that none of a body's joints act on, as a chain link's about its own length.
      struct free_twist {
        vec3 line;  // in the body's frame, 0 when there is none
        bool stays; // the body is as heavy all round the line, so its twist never changes
        fp64 speed; // about the line, as the step began
      };

      // The line through a body's centre and all its anchors, along its hinges' axes too. Only if
      // the body turns steadily about it, else its other spin feeds on that about the line.
      inline free_twist free_twist_of( const world &w, const joint_rows &js, uint32 i ) {
        const body      &b     = w.bodies[i];
        const fp64       close = 1e-6; // of a radian, the bound or the inertia
        const vec3       zero( 0, 0, 0 );
        const free_twist none{ zero, false, 0 };
        vec3             line = zero;
        for( uint32 k = js.by_body.first[i]; k < js.by_body.first[i + 1]; ++k ) {
          const joint &j      = *js.items[js.by_body.index[k]].source;
          const vec3   arm    = j.a == i ? j.local_a : j.local_b;
          const fp64   length = len( arm );
          const vec3   along[2] =
            { length > close * b.bound ? arm / length : zero, !j.hinge ? zero :
                                                              j.a == i ? j.axis_a :
                                                                         j.axis_b };
          for( const vec3 &u : along ) {
            if( is_zero( u ) ) {
              continue;
            }
            if( is_zero( line ) ) {
              line = u;
            } else if( len( cross( line, u ) ) > close ) {
              return none;
            }
          }
        }
        if( is_zero( line ) ) {
          return none; // held at its centre alone
        }
        const mat3 &I     = b.inertia_local;
        const vec3  heavy = I * line;
        if( len( cross( line, heavy ) ) > close * len( heavy ) ) {
          return none;
        }
        const vec3 p  = any_perpendicular( line );
        const vec3 q  = cross( line, p );
        const fp64 ip = dot( p, I * p );
        const bool even =
          std::fabs( ip - dot( q, I * q ) ) + std::fabs( dot( p, I * q ) ) <= close * ip;
        return free_twist{ line, even, dot( rotate( line, b.rotation ), b.angular_velocity ) };
      }

      // The bodies that touch or are joined, straight or through others, as groups. A group that
      // joints alone hold, with no contact, limit, spring or friction, is free: nothing but gravity
      // gives it energy or takes any.
      struct joint_groups {
        const uint32 *group;   // per body, named by its first body
        uint8        *is_free; // per body
        fp64         *energy;  // per jointed body as the step began, moving, turning and falling
        free_twist   *twist;   // per free body
      };

      inline joint_groups group_joined(
        const world &w, const algo::edge *pairs, uint32 pair_count, const joint_rows &js,
        mem::arena_ref scratch
      ) {
        algo::disjoint_sets groups = algo::make_disjoint_sets( w.body_count, scratch );
        joint_groups        s;
        s.is_free    = scratch.push_array_zeroed<uint8>( w.body_count );
        s.energy     = scratch.push_array<fp64>( w.body_count );
        s.twist      = scratch.push_array<free_twist>( w.body_count );
        uint8 *keeps = scratch.push_array<uint8>( w.body_count );
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          const body  &b = w.bodies[i];
          keeps[i]       = 1;
          s.energy[i]    = 0;
          if( js.by_body.first[i] < js.by_body.first[i + 1] ) {
            const fp64 m = 1 / b.inverse_mass;
            s.energy[i]  = 0.5 * m * dot( b.velocity, b.velocity ) + turning_energy( b ) -
                           m * dot( w.gravity, b.position );
          }
        }
        for( uint32 k = 0; k < pair_count; ++k ) {
          const uint32 a = pairs[k].a, b = pairs[k].b;
          keeps[a] = keeps[b] = 0;
          if( w.bodies[a].inverse_mass > 0 && w.bodies[b].inverse_mass > 0 ) {
            algo::join( groups, a, b );
          }
        }
        for( uint32 k = 0; k < js.count; ++k ) {
          const avbd_joint &j = js.items[k];
          if( j.spring || j.side != 0 || j.leans || j.rub_count > 0 ) {
            keeps[j.a] = keeps[j.b] = 0;
          }
          if( w.bodies[j.a].inverse_mass > 0 && w.bodies[j.b].inverse_mass > 0 ) {
            algo::join( groups, j.a, j.b );
          }
        }
        algo::flatten( groups );
        s.group = groups.root.data;
        // a group is free only if all its bodies are
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          if( !keeps[i] || js.by_body.first[i] == js.by_body.first[i + 1] ) {
            keeps[s.group[i]] = 0;
          }
        }
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          s.is_free[i]   = w.bodies[i].inverse_mass > 0 && keeps[s.group[i]] ? 1 : 0;
          if( s.is_free[i] ) {
            s.twist[i] = free_twist_of( w, js, i );
          }
        }
        return s;
      }

      // Whether joints hold a body that moves. Such bodies step by BDF2, where a step behind them
      // allows it.
      inline bool is_joined( const joint_rows &js, uint32 body ) {
        return js.by_body.first[body] < js.by_body.first[body + 1];
      }

      // Gives each free group the energy that the step lost, by scaling its speeds. A step by
      // BDF2 (`smooth`) gives it all back, in a whip's crack more than a quarter of the kinetic
      // energy, but never more than the group has now: what is left is `owed` for the steps after.
      // A chain that hangs nearly still seems to lose more than it has when its gaps change a
      // little, and with all of that back at once it trembled without end. Another step gives back
      // at most `share` of the kinetic energy, as the first step from rest loses as much as it has,
      // and with all of that back the speed would be sqrt( 2 ) times too high.
      //
      // A twist that no joint acts on (free_twist) lost nothing. Scaled with the rest it would only
      // grow, and the steps change it too, a little and always more: the links of a swinging chain
      // went from 20 to 200 rad/s in a minute. Where it can't change it is set back to what it was.
      inline void give_energy_back(
        world &w, fp64 share, const joint_groups &s, const uint8 *smooth, avbd_body_memory *memory,
        mem::arena_ref scratch
      ) {
        // per group: the energy to give back, and the kinetic energy now but for the free spin
        vec3 *spin    = scratch.push_array<vec3>( w.body_count ); // per body, the free part
        fp64 *lost    = scratch.push_array<fp64>( w.body_count );
        fp64 *kinetic = scratch.push_array<fp64>( w.body_count );
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          lost[i] = kinetic[i] = 0;
        }
        // every body of a group holds what the group is owed
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          if( s.group[i] == i && s.is_free[i] && smooth[i] ) {
            lost[i] = memory[i].owed;
          }
        }
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          body        &b = w.bodies[i];
          const uint32 g = s.group[i];
          if( !s.is_free[i] ) {
            continue;
          }
          const free_twist &twist = s.twist[i];
          const vec3        line  = rotate( twist.line, b.rotation );
          const fp64        now   = dot( line, b.angular_velocity );
          spin[i]                 = line * ( twist.stays ? twist.speed : now );
          b.angular_velocity      = b.angular_velocity - line * now + spin[i];
          const fp64 m            = 1 / b.inverse_mass;
          const fp64 k            = 0.5 * m * dot( b.velocity, b.velocity ) + turning_energy( b );
          lost[g] += s.energy[i] - ( k - m * dot( w.gravity, b.position ) );
          kinetic[g] += k - turning_energy( b, spin[i] );
        }
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          body        &b = w.bodies[i];
          const uint32 g = s.group[i];
          memory[i].owed = 0;
          if( !s.is_free[i] || kinetic[g] <= 0 ) {
            continue;
          }
          const fp64 most    = smooth[i] ? kinetic[g] : share * kinetic[g];
          const fp64 gain    = std::fmin( std::fmax( lost[g], -most ), most );
          const fp64 scale   = std::sqrt( std::fmax( kinetic[g] + gain, 0.0 ) / kinetic[g] );
          b.velocity         = b.velocity * scale;
          b.angular_velocity = ( b.angular_velocity - spin[i] ) * scale + spin[i];
          if( smooth[i] ) {
            memory[i].owed = lost[g] - gain;
          }
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
