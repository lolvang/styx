#pragma once

#include "../../algo/algo.h"
#include "active_helpers.inl"
#include "motor_helpers.inl"
#include "world_helpers.inl"

namespace styx {
  namespace physics {
    namespace helpers {
      inline bool both_move( const world &w, uint32 a, uint32 b ) {
        return w.bodies[a].inverse_mass != 0 && w.bodies[b].inverse_mass != 0;
      }

      // The force between the bodies over the last step.
      inline fp64 force_of( const contact_set &s, uint32 i, fp64 dt ) {
        vec3 sum = s.impulses[i].friction;
        for( uint32 k = 0; k < s.keys[i].count; ++k ) {
          sum = sum + s.blows[i].given[k] * s.manifolds[i].normal;
        }
        return len( sum ) / dt;
      }

      // The middle of the points on the sleeping one of the bodies, in its frame.
      inline vec3 middle_on_sleeper( const world &w, uint32 i ) {
        const contact_key     &c       = w.contacts.keys[i];
        const contact_anchors &anchors = w.contacts.anchors[i];
        const vec3            *at      = w.bodies[c.a].asleep ? anchors.local_a : anchors.local_b;
        vec3                   sum     = at[0];
        for( uint32 k = 1; k < c.count; ++k ) {
          sum = sum + at[k];
        }
        return ( 1.0 / c.count ) * sum;
      }

      // Whether the shapes are further apart than they rest. They rest at 0, and a support that has
      // sunk by a few mm no longer holds what lies on it.
      constexpr fp64 rest_gap = 0.001; // m
      inline bool    has_gap( const contact_set &s, uint32 i ) {
        for( uint32 k = 0; k < s.keys[i].count; ++k ) {
          if( s.manifolds[i].points[k].distance < rest_gap ) {
            return false;
          }
        }
        return true;
      }

      // Whether the place where a sleeper touches one that is awake has left where it was, by more
      // than `most`, and the other one's part that was there has as well. Either alone says little:
      // the place jumps in a heap where all stand still, as points come and go with the last bit
      // of a pose, and a ball may turn on the spot.
      inline bool has_shifted(
        const body &sleeper, const body &other, const contact_sleep &held, const vec3 &middle,
        fp64 most
      ) {
        const vec3 was = vec3( held.middle );
        if( len( middle - was ) <= most ) {
          return false;
        }
        const vec3 there = sleeper.position + rotate( was, sleeper.rotation );
        const vec3 part  = other.position + rotate( vec3( held.under ), other.rotation );
        return len( part - there ) > most;
      }

      // What the sleeper would weigh, awake; and how much force it takes to call it leaning.
      inline fp64 weight_of( const world &w, const body &b ) {
        return len( w.gravity ) / b.awake_inverse_mass;
      }
      constexpr fp64 leaning_share = 0.05;

      // Whether a motor still has somewhere to turn its bodies.
      constexpr fp64 at_target = 0.01; // radians
      inline bool    still_turns( const world &w, const joint &j ) {
        if( !is_motor( j ) ) {
          return false;
        }
        const vec3 left = j.target_time > 0 ? left_to_target( w, j ) : vec3( 1, 0, 0 );
        return dot( left, left ) > at_target * at_target;
      }

      // Starts the wait for sleep over for the bodies of motors that have torque left and are not
      // at their target. One that turns them more slowly than what counts as slow would else stop.
      inline void keep_driven_awake( world &w, const uint32 *island, fp64 dt, fp64 *least ) {
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j    = w.joints[i];
          const fp64   most = j.friction * dt * ( 1 - 1e-6 );
          if(
            !j.used || !still_turns( w, j ) ||
            dot( j.impulse.friction, j.impulse.friction ) >= most * most
          ) {
            continue;
          }
          const uint32 ends[2] = { j.a, j.b };
          for( uint32 slot : ends ) {
            body &b = w.bodies[slot];
            if( !b.asleep && b.inverse_mass > 0 ) {
              b.sleep_time        = 0;
              least[island[slot]] = 0;
            }
          }
        }
      }

      constexpr fp64 no_force_yet = -1e-30; // contact_sleep::force: awake, and nothing borne

      // After the solver: wakes the sleeping bodies that something awake pushes harder than while
      // they lay still, and those that leaned on something awake that has gone or gone elsewhere.
      // The next search then wakes their islands. Scratch holds 5 bytes per last contact and 8 per
      // contact.
      //
      // Looks at everything first and wakes afterwards, as one that is woken meanwhile would make
      // the contacts that it has set aside look gone.
      inline void wake_leaned_on(
        world &w, fp64 dt, const sleep_options &o, mem::arena_ref scratch
      ) {
        const contact_set &old    = w.last_contacts;
        uint8             *goes   = scratch.push_array_zeroed<uint8>( old.count );
        uint32            *fallen = scratch.push_array<uint32>( w.contacts.count + old.count );
        uint32            *pushed = scratch.push_array<uint32>( w.contacts.count );
        uint32             fallen_count = 0, pushed_count = 0;
        for( uint32 i = 0; i < w.contacts.count; ++i ) {
          const contact_key &c    = w.contacts.keys[i];
          contact_sleep     &held = w.contacts.sleeps[i];
          if( c.from != no_contact && !c.from_resting ) {
            goes[c.from] = 1;
          }
          const body &a = w.bodies[c.a], &b = w.bodies[c.b];
          if( a.asleep && b.asleep ) {
            // the first that slept has not pressed on the other since
            held.force = std::fmax( held.force, force_of( w.contacts, i, dt ) );
            held.slot  = no_island;
            continue;
          }
          if( a.asleep == b.asleep || is_static( a ) || is_static( b ) ) {
            // what they bear without moving, for when one falls asleep
            const bool still = !is_static( a ) && !is_static( b ) && a.sleep_time >= o.time &&
                               b.sleep_time >= o.time;
            const fp64 borne = still ? force_of( w.contacts, i, dt ) : 0;
            held.force       = still ? -std::fmax( std::fabs( held.force ), borne ) : no_force_yet;
            held.force       = std::fmin( held.force, no_force_yet );
            held.slot        = no_island;
            continue;
          }
          const uint32 slot = a.asleep ? c.a : c.b;
          const body  &s = w.bodies[slot], &other = a.asleep ? b : a;
          const fp64   weight = weight_of( w, s ), force = force_of( w.contacts, i, dt );
          const vec3   middle = middle_on_sleeper( w, i );
          if( held.force < 0 ) {
            held.force = s.slept_at == w.searches ? std::fmax( force, -held.force ) : 0;
          }
          if( held.slot != slot ) {
            const vec3 there = s.position + rotate( middle, s.rotation );
            held.middle      = vec3f( middle );
            held.under       = vec3f( rotate( there - other.position, conj( other.rotation ) ) );
            held.slot        = slot;
          }
          const bool leans = held.force > leaning_share * weight;
          const bool gone  = has_gap( w.contacts, i ) ||
                             has_shifted( s, other, held, middle, o.gentle_shift * s.bound );
          if( leans && gone ) {
            fallen[fallen_count++] = slot;
          } else if( force > held.force + o.gentle_push * std::fmax( weight, held.force ) ) {
            pushed[pushed_count++] = slot;
          }
        }
        for( uint32 i = 0; i < old.count; ++i ) {
          const contact_key &c     = old.keys[i];
          const fp64         force = old.sleeps[i].force;
          if( force < 0 || goes[i] || w.bodies[c.a].asleep == w.bodies[c.b].asleep ) {
            continue;
          }
          const uint32 slot = w.bodies[c.a].asleep ? c.a : c.b;
          if( force > leaning_share * weight_of( w, w.bodies[slot] ) ) {
            fallen[fallen_count++] = slot;
          }
        }
        for( uint32 i = 0; i < fallen_count; ++i ) {
          wake_body( w, fallen[i] );
        }
        // What is only pushed has not moved, so it still counts as slow, and its island can sleep
        // whole. Otherwise a pile may keep itself awake: whenever some sleep the forces on the
        // others change, and push some awake.
        for( uint32 i = 0; i < pushed_count; ++i ) {
          if( w.bodies[pushed[i]].asleep ) {
            wake_body( w, pushed[i] );
            w.bodies[pushed[i]].sleep_time = o.time;
          }
        }
      }

      // Wakes the island of the one that sleeps if the other is awake.
      inline bool wake_other( world &w, uint32 a, uint32 b ) {
        const uint32 slot = w.bodies[a].asleep ? a : b, other = slot == a ? b : a;
        const body  &sleeper = w.bodies[slot];
        if( !sleeper.asleep || sleeper.frozen || w.bodies[other].inverse_mass == 0 ) {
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
          const contact_key &c = cs.keys[i];
          if( c.count > 0 && both_move( w, c.a, c.b ) ) {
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
          const contact_key &c = w.contacts.keys[i];
          if( c.count > 0 && both_move( w, c.a, c.b ) ) {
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
          const contact_key &c = w.contacts.keys[i];
          if( c.count > 0 && both_move( w, c.a, c.b ) && r.sleeps[c.a] && r.sleeps[c.b] ) {
            algo::join( r.rings, c.a, c.b );
          }
        }
        return r;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
