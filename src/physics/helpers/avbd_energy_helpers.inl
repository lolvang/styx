#pragma once

#include "avbd_tree_helpers.inl"

// The energy that AVBD's joints lose: an implicit step damps what swings. Joint trees therefore
// step by BDF2 where nothing hits them, which damps far less, and one that only swings gets back
// what is still lost.

namespace styx {
  namespace physics {
    namespace helpers {
      // A body's turning energy, 1/2 w^T I w, in its own frame.
      inline fp64 turning_energy( const body &b ) {
        const vec3 wl = rotate( b.angular_velocity, conj( b.rotation ) );
        return 0.5 * dot( wl, b.inertia_local * wl );
      }

      // The bodies that touch or are joined, straight or through others, as groups. A group that
      // joints alone hold, with no contact, no limit and no spring, is free: nothing but gravity
      // gives it energy or takes any.
      struct joint_groups {
        const uint32 *group;   // per body, named by its first body
        uint8        *is_free; // per body
        fp64         *energy;  // per jointed body as the step began, moving, turning and falling
      };

      inline joint_groups group_joined(
        const world &w, const avbd_contact *pairs, uint32 pair_count, const joint_rows &js,
        mem::arena_ref scratch
      ) {
        algo::disjoint_sets groups = algo::make_disjoint_sets( w.body_count, scratch );
        joint_groups        s;
        s.is_free    = scratch.push_array_zeroed<uint8>( w.body_count );
        s.energy     = scratch.push_array<fp64>( w.body_count );
        uint8 *keeps = scratch.push_array<uint8>( w.body_count );
        for( uint32 i = 0; i < w.body_count; ++i ) {
          const body &b = w.bodies[i];
          keeps[i]      = 1;
          s.energy[i]   = 0;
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
          if( j.spring || j.side != 0 ) {
            keeps[j.a] = keeps[j.b] = 0;
          }
          if( w.bodies[j.a].inverse_mass > 0 && w.bodies[j.b].inverse_mass > 0 ) {
            algo::join( groups, j.a, j.b );
          }
        }
        algo::flatten( groups );
        s.group = groups.root.data;
        // a group is free only if all its bodies are
        for( uint32 i = 0; i < w.body_count; ++i ) {
          if( !keeps[i] || js.by_body.first[i] == js.by_body.first[i + 1] ) {
            keeps[s.group[i]] = 0;
          }
        }
        for( uint32 i = 0; i < w.body_count; ++i ) {
          s.is_free[i] = w.bodies[i].inverse_mass > 0 && keeps[s.group[i]] ? 1 : 0;
        }
        return s;
      }

      // The bodies that may step by BDF2: those whose joint tree has no impact this step, neither a
      // contact that closes faster than `impact_speed` nor a limit held. Its velocity remembers the
      // last move, so after an impact a body would get part of its old speed back. Trees are bodies
      // held by joints alone, so a contact doesn't merge two; nor does a static body.
      inline uint8 *smooth_trees(
        const world &w, const avbd_contact *pairs, uint32 pair_count, const joint_rows &js,
        fp64 impact_speed, fp64 h, mem::arena_ref scratch
      ) {
        uint8              *smooth = scratch.push_array_zeroed<uint8>( w.body_count );
        uint8              *hit    = scratch.push_array_zeroed<uint8>( w.body_count );
        algo::disjoint_sets trees  = algo::make_disjoint_sets( w.body_count, scratch );
        for( uint32 i = 0; i < pair_count; ++i ) {
          const avbd_contact &c = pairs[i];
          if( hits( c, impact_speed, h ) ) {
            hit[c.a] = hit[c.b] = 1;
          }
        }
        for( uint32 i = 0; i < js.count; ++i ) {
          const avbd_joint &j = js.items[i];
          if( j.side != 0 ) {
            hit[j.a] = hit[j.b] = 1;
          }
          if( w.bodies[j.a].inverse_mass > 0 && w.bodies[j.b].inverse_mass > 0 ) {
            algo::join( trees, j.a, j.b );
          }
        }
        algo::flatten( trees );
        for( uint32 i = 0; i < w.body_count; ++i ) {
          if( hit[i] ) {
            hit[trees.root[i]] = 1;
          }
        }
        for( uint32 i = 0; i < w.body_count; ++i ) {
          const bool joined = js.by_body.first[i] < js.by_body.first[i + 1];
          smooth[i]         = joined && !hit[trees.root[i]] ? 1 : 0;
        }
        return smooth;
      }

      // Gives each free group the energy that the step lost, by scaling its speeds. A step by
      // BDF2 (`smooth`) gives it all back, in a whip's crack more than a quarter of the kinetic
      // energy, but never more than the group has now: what is left is `owed` for the steps after.
      // A chain that hangs nearly still seems to lose more than it has when its gaps change a
      // little, and with all of that back at once it trembled without end. Another step gives back
      // at most `share` of the kinetic energy, as the first step from rest loses as much as it has,
      // and with all of that back the speed would be sqrt( 2 ) times too high.
      inline void give_energy_back(
        world &w, fp64 share, const joint_groups &s, const uint8 *smooth, avbd_body_memory *memory,
        mem::arena_ref scratch
      ) {
        // per group: the energy to give back, and the kinetic energy now
        fp64 *lost    = scratch.push_array<fp64>( w.body_count );
        fp64 *kinetic = scratch.push_array<fp64>( w.body_count );
        for( uint32 i = 0; i < w.body_count; ++i ) {
          lost[i] = kinetic[i] = 0;
        }
        // every body of a group holds what the group is owed
        for( uint32 i = 0; i < w.body_count; ++i ) {
          if( s.group[i] == i && s.is_free[i] && smooth[i] ) {
            lost[i] = memory[i].owed;
          }
        }
        for( uint32 i = 0; i < w.body_count; ++i ) {
          const body  &b = w.bodies[i];
          const uint32 g = s.group[i];
          if( !s.is_free[i] ) {
            continue;
          }
          const fp64 m = 1 / b.inverse_mass;
          const fp64 k = 0.5 * m * dot( b.velocity, b.velocity ) + turning_energy( b );
          lost[g] += s.energy[i] - ( k - m * dot( w.gravity, b.position ) );
          kinetic[g] += k;
        }
        for( uint32 i = 0; i < w.body_count; ++i ) {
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
          b.angular_velocity = b.angular_velocity * scale;
          if( smooth[i] ) {
            memory[i].owed = lost[g] - gain;
          }
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
