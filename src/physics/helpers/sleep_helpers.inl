#pragma once

#include "../../algo/algo.h"
#include "active_helpers.inl"
#include "world_helpers.inl"

namespace styx {
  namespace physics {
    namespace helpers {
      inline bool both_move( const world &w, uint32 a, uint32 b ) {
        return w.bodies[a].inverse_mass != 0 && w.bodies[b].inverse_mass != 0;
      }

      // The force between the bodies over the last step.
      inline fp64 force_of( const contact_pair &c, fp64 dt ) {
        vec3 sum = c.impulse.friction;
        for( uint32 k = 0; k < c.m.count; ++k ) {
          sum = sum + c.impulse.given[k] * c.m.normal;
        }
        return len( sum ) / dt;
      }

      // The middle of the points on the sleeping one of the bodies, in its frame.
      inline vec3 middle_on_sleeper( const world &w, const contact_pair &c ) {
        const vec3 *at  = w.bodies[c.a].asleep ? c.local_a : c.local_b;
        vec3        sum = at[0];
        for( uint32 k = 1; k < c.m.count; ++k ) {
          sum = sum + at[k];
        }
        return ( 1.0 / c.m.count ) * sum;
      }

      // Whether the shapes are further apart than they rest. They rest at 0, and a support that has
      // sunk by a few mm no longer holds what lies on it.
      constexpr fp64 rest_gap = 0.001; // m
      inline bool    has_gap( const contact_pair &c ) {
        for( uint32 k = 0; k < c.m.count; ++k ) {
          if( c.m.points[k].distance < rest_gap ) {
            return false;
          }
        }
        return true;
      }

      // What the sleeper would weigh, awake; and how much force it takes to call it leaning.
      inline fp64 weight_of( const world &w, const body &b ) {
        return len( w.gravity ) / b.awake_inverse_mass;
      }
      constexpr fp64 leaning_share = 0.05;

      // After the solver: wakes the sleeping bodies that something awake pushes harder than when
      // they fell asleep, and those that leaned on something awake that has gone or gone elsewhere.
      // The next search then wakes their islands. Scratch holds a byte per last contact.
      inline void wake_leaned_on(
        world &w, fp64 dt, const sleep_options &o, mem::arena_ref scratch
      ) {
        const contact_set &old  = w.last_contacts;
        uint8             *goes = scratch.push_array_zeroed<uint8>( old.count );
        for( uint32 i = 0; i < w.contacts.count; ++i ) {
          contact_pair &c = w.contacts.items[i];
          if( c.from != no_contact && !c.from_resting ) {
            goes[c.from] = 1;
          }
          const body &a = w.bodies[c.a], &b = w.bodies[c.b];
          if( a.asleep && b.asleep ) {
            continue; // keeps the force: the first that slept has not pressed on the other since
          }
          if( a.asleep == b.asleep || is_static( a ) || is_static( b ) ) {
            c.asleep_force = -1;
            continue;
          }
          const uint32 slot  = a.asleep ? c.a : c.b;
          const body  &s     = w.bodies[slot];
          const fp64   force = force_of( c, dt ), weight = weight_of( w, s );
          const vec3   middle = middle_on_sleeper( w, c );
          if( c.from_resting ) { // both slept, and now the other one is awake
            c.asleep_force =
              std::fmax( c.asleep_force, force_of( w.resting.items[c.from].contact, dt ) );
            c.asleep_middle = middle;
          } else if( c.asleep_force < 0 ) {
            c.asleep_force  = s.slept_at == w.searches ? force : 0;
            c.asleep_middle = middle;
          }
          const bool leans = c.asleep_force > leaning_share * weight;
          const bool gone =
            has_gap( c ) || len( middle - c.asleep_middle ) > o.gentle_shift * s.bound;
          if( force > c.asleep_force + o.gentle_push * weight || ( leans && gone ) ) {
            wake_body( w, slot );
          }
        }
        for( uint32 i = 0; i < old.count; ++i ) {
          const contact_pair &c = old.items[i];
          if( c.asleep_force < 0 || goes[i] || w.bodies[c.a].asleep == w.bodies[c.b].asleep ) {
            continue;
          }
          const uint32 slot = w.bodies[c.a].asleep ? c.a : c.b;
          if( c.asleep_force > leaning_share * weight_of( w, w.bodies[slot] ) ) {
            wake_body( w, slot );
          }
        }
      }

      // Wakes the island of the one that sleeps if the other is awake.
      inline bool wake_other( world &w, uint32 a, uint32 b ) {
        const uint32 slot = w.bodies[a].asleep ? a : b, other = slot == a ? b : a;
        if( !w.bodies[slot].asleep || w.bodies[other].inverse_mass == 0 ) {
          return false;
        }
        wake_island( w, slot );
        return true;
      }

      // Wakes the islands that something awake is joined to or belongs to; the search has woken
      // what is touched.
      inline void wake_joined_islands( world &w ) {
        for( uint32 at = 0; at < w.active.count; ++at ) {
          const uint32 i = w.active.slots[at];
          if( !w.bodies[i].asleep && w.bodies[i].next_asleep != no_island ) {
            wake_island( w, i );
          }
        }
        bool more = true;
        while( more ) {
          more = false;
          for( uint32 i = 0; i < w.joint_count; ++i ) {
            const joint &j = w.joints[i];
            more           = ( j.used && wake_other( w, j.a, j.b ) ) || more;
          }
        }
      }

      // Each awake body's island (the root of its set), from the contact points and joints; statics
      // join nothing, or the ground would make one island of everything. Only the active slots'
      // places are set.
      inline const uint32 *find_islands( const world &w, mem::arena_ref scratch ) {
        const contact_set  &cs = w.contacts;
        algo::disjoint_sets islands;
        islands.root =
          col::slice<uint32>{ scratch.push_array<uint32>( w.body_count ), w.body_count };
        for( uint32 at = 0; at < w.active.count; ++at ) {
          islands.root[w.active.slots[at]] = w.active.slots[at];
        }
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_pair &c = cs.items[i];
          if( c.m.count > 0 && both_move( w, c.a, c.b ) ) {
            algo::join( islands, c.a, c.b );
          }
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( j.used && both_move( w, j.a, j.b ) ) {
            algo::join( islands, j.a, j.b );
          }
        }
        // rising, so each one's root is known by the time it is reached
        for( uint32 at = 0; at < w.active.count; ++at ) {
          const uint32 i  = w.active.slots[at];
          islands.root[i] = islands.root[islands.root[i]];
        }
        return islands.root.data;
      }

      // Which bodies fall asleep now, by slot: the islands that have been slow for long enough, and
      // of the others the bodies that have been so for longer and touch nothing that hasn't been
      // for long enough. Those on joints only with all that they are joined to.
      struct sleepers {
        uint8              *sleeps;
        algo::disjoint_sets rings; // those that touch or are joined, and fall asleep together
      };
      inline sleepers find_sleepers(
        const world &w, const uint32 *island, const fp64 *least, const sleep_options &o,
        mem::arena_ref scratch
      ) {
        const fp64 longer = o.time + o.gentle_wait;
        sleepers   r;
        r.sleeps = scratch.push_array<uint8>( w.body_count );
        r.rings.root =
          col::slice<uint32>{ scratch.push_array<uint32>( w.body_count ), w.body_count };
        for( uint32 at = 0; at < w.active.count; ++at ) {
          const uint32 i  = w.active.slots[at];
          r.sleeps[i]     = w.bodies[i].sleep_time >= longer && o.gentle_speed > 0 ? 1 : 0;
          r.rings.root[i] = i;
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( j.used && both_move( w, j.a, j.b ) ) {
            algo::join( r.rings, j.a, j.b );
          }
        }
        for( uint32 i = 0; i < w.contacts.count; ++i ) {
          const contact_pair &c = w.contacts.items[i];
          if( c.m.count > 0 && both_move( w, c.a, c.b ) ) {
            r.sleeps[c.a] &= w.bodies[c.b].sleep_time >= o.time ? 1 : 0;
            r.sleeps[c.b] &= w.bodies[c.a].sleep_time >= o.time ? 1 : 0;
          }
        }
        // one that stays awake keeps all that it is joined to
        for( uint32 at = 0; at < w.active.count; ++at ) {
          const uint32 i = w.active.slots[at];
          r.sleeps[algo::find( r.rings, i )] &= r.sleeps[i];
        }
        for( uint32 at = 0; at < w.active.count; ++at ) {
          const uint32 i = w.active.slots[at];
          r.sleeps[i]    = r.sleeps[algo::find( r.rings, i )];
        }
        for( uint32 at = 0; at < w.active.count; ++at ) {
          const uint32 i = w.active.slots[at];
          if( w.bodies[i].inverse_mass == 0 ) {
            r.sleeps[i] = 0;
          } else if( least[island[i]] >= o.time ) {
            r.sleeps[i] = 1;
          }
        }
        for( uint32 i = 0; i < w.contacts.count; ++i ) {
          const contact_pair &c = w.contacts.items[i];
          if( c.m.count > 0 && both_move( w, c.a, c.b ) && r.sleeps[c.a] && r.sleeps[c.b] ) {
            algo::join( r.rings, c.a, c.b );
          }
        }
        return r;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
