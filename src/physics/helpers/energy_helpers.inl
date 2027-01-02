#pragma once

#include "../../algo/disjoint_sets.h"
#include "../avbd.h"
#include "../world.h"
#include "hooks.inl"

// Contacts, friction and joints only take energy out of the bodies they act on. So bodies that
// touch or are joined can have no more after a step than if only gravity had acted on them. A
// solver that doesn't converge can give them any amount: a ball of 50 kg may send a block of 40
// tonnes off at 5,000 m/s. This finds such groups after a step and, with the cap, scales their
// speeds and moves down to what they could have. It doesn't know where in the group the energy
// should have gone, so it catches what is absurd and not every fault.
//
// The speeds and the moves are looked at apart, since a step can get one right and not the other.

#if STYX_PHYSICS_ENERGY_CAP || STYX_PHYSICS_ENERGY_TOLD

namespace styx {
  namespace physics {
    namespace helpers {
      // Only a group with more than this many times what it could have counts, and more on top than
      // its whole mass has at energy_slack, m/s: smaller faults are part of a step.
      constexpr fp64 energy_ratio = 2;
      constexpr fp64 energy_slack = 1;

      // A body as the step found it, but its velocity with the step's gravity.
      struct energy_start {
        vec3 position, velocity;
        quat rotation;
        fp64 spin; // J
      };

      // Bodies that touch or are joined, by the lowest slot among them.
      struct energy_group {
        vec3   mean; // the velocity of a floating group, 0 of one that something static holds
        fp64   mass;
        fp64   had, has, moved;         // J, apart from the mean velocity's
        fp64   drive;                   // m/s, the fastest that something static moves it
        fp64   overlap;                 // m, the deepest as the step began
        fp64   keep_speeds, keep_moves; // the shares left by the cap
        uint32 count;
        bool   held;   // by something static
        bool   driven; // by a spring or a motor, which do give energy
      };

      inline fp64 spin_energy( const body &b, const quat &rotation, const vec3 &angular ) {
        const vec3 own = rotate( angular, conj( rotation ) );
        return 0.5 * dot( own, b.inertia_local * own );
      }

      // The bodies as they are now, by slot. After list_touched, which has all that will move among
      // the active ones. sizeof( energy_start ) per slot of the world from scratch, for the caller
      // to pop.
      inline const energy_start *note_energy( const world &w, fp64 dt, mem::arena_ref scratch ) {
        energy_start *start = scratch.push_array<energy_start>( w.body_count );
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32  i = w.active.slots[nth];
          const body   &b = w.bodies[i];
          energy_start &s = start[i];
          if( b.inverse_mass > 0 ) {
            s.position = b.position;
            s.velocity = b.velocity + w.gravity * dt;
            s.rotation = b.rotation;
            s.spin     = spin_energy( b, b.rotation, b.angular_velocity );
          }
        }
        return start;
      }

      // The speed that a static body gives another one that it touches or is joined to.
      inline fp64 driving_speed( const body &still, const body &b ) {
        const vec3 arm = b.position - still.position;
        return len( still.velocity + cross( still.angular_velocity, arm ) );
      }

      // Two bodies that touch or are joined, at least one of which moves: the group's side of it.
      inline energy_group &tie_group(
        const world &w, const uint32 *root, energy_group *groups, uint32 a, uint32 b
      ) {
        const bool a_moves = w.bodies[a].inverse_mass > 0, b_moves = w.bodies[b].inverse_mass > 0;
        energy_group &g = groups[root[a_moves ? a : b]];
        if( !a_moves || !b_moves ) {
          const uint32 still = a_moves ? b : a, other = a_moves ? a : b;
          g.held  = true;
          g.drive = std::fmax( g.drive, driving_speed( w.bodies[still], w.bodies[other] ) );
        }
        return g;
      }

      inline bool either_moves( const world &w, uint32 a, uint32 b ) {
        return w.bodies[a].inverse_mass > 0 || w.bodies[b].inverse_mass > 0;
      }

      // How far above its limit an energy is, as a speed of the whole mass, m/s. Not a number for
      // an energy that is none.
      inline fp64 energy_excess( const energy_group &g, fp64 energy ) {
        const fp64 over = 2 * ( energy - energy_ratio * g.had ) / g.mass;
        return over <= 0 ? 0 : std::sqrt( over );
      }

      // The share of its speeds that a group keeps to have `most` of `energy`; 0 for one that isn't
      // a number.
      inline fp64 share_kept( fp64 most, fp64 energy ) {
        const fp64 share = std::sqrt( most / energy );
        if( share < 1 ) {
          return share;
        }
        return energy <= most ? 1 : 0;
      }

      // `keep` of v's difference from the mean; none of it at 0, so that one that isn't finite
      // goes.
      inline vec3 keep_share( const vec3 &mean, const vec3 &v, fp64 keep ) {
        return keep > 0 ? mean + ( v - mean ) * keep : mean;
      }

      // The groups' energies now, into `groups`, one per slot, of which the lowest of each group is
      // set. root: per slot, that lowest one.
      inline void sum_energies(
        const world &w, const energy_start *start, const uint32 *root, energy_group *groups, fp64 dt
      ) {
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          if( root[i] == i ) {
            groups[i]      = {};
            groups[i].mean = vec3( 0, 0, 0 );
          }
        }
        const contact_set &cs = w.contacts;
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_key &c = cs.keys[i];
          if( c.count == 0 || !either_moves( w, c.a, c.b ) ) {
            continue;
          }
          energy_group &g = tie_group( w, root, groups, c.a, c.b );
          for( uint32 k = 0; k < c.count; ++k ) {
            g.overlap = std::fmax( g.overlap, -cs.manifolds[i].points[k].distance );
          }
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( j.used && either_moves( w, j.a, j.b ) ) {
            energy_group &g = tie_group( w, root, groups, j.a, j.b );
            g.driven        = g.driven || j.hertz > 0 || j.motor_speed != 0 || j.target_time > 0;
          }
        }
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          const body  &b = w.bodies[i];
          if( b.inverse_mass > 0 ) {
            energy_group &g = groups[root[i]];
            g.mass += 1 / b.inverse_mass;
            g.mean = g.mean + start[i].velocity / b.inverse_mass;
            ++g.count;
          }
        }
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          energy_group &g = groups[root[w.active.slots[nth]]];
          if( root[w.active.slots[nth]] == w.active.slots[nth] && g.count > 0 ) {
            g.mean = g.held ? vec3( 0, 0, 0 ) : g.mean / g.mass;
            g.had  = 2 * g.mass * g.drive * g.drive; // up to twice as fast as what drives it
          }
        }
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          const body  &b = w.bodies[i];
          if( b.inverse_mass == 0 ) {
            continue;
          }
          const energy_start &s      = start[i];
          energy_group       &g      = groups[root[i]];
          const vec3          before = s.velocity - g.mean, after = b.velocity - g.mean;
          const vec3          move = ( b.position - s.position ) / dt - g.mean;
          const vec3          turn = rotation_delta( b.rotation, s.rotation ) / dt;
          const fp64          half = 0.5 / b.inverse_mass;
          g.had += half * dot( before, before ) + s.spin;
          g.has += half * dot( after, after ) + spin_energy( b, b.rotation, b.angular_velocity );
          g.moved += half * dot( move, move ) + spin_energy( b, b.rotation, turn );
        }
      }

      // Tells the hook of each group that a step gave too much and, with the cap, sets what each
      // keeps. Whether any has to give something back.
      inline bool judge_energies(
        const world &w, const uint32 *root, energy_group *groups, fp64 dt, bool cap
      ) {
        bool any = false;
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32  i = w.active.slots[nth];
          energy_group &g = groups[i];
          if( root[i] != i || g.count == 0 ) {
            continue;
          }
          g.keep_speeds = g.keep_moves = 1;
          // pushing an overlap apart moves bodies and gives them no speed
          const fp64 apart  = g.overlap / dt;
          const bool speeds = !( energy_excess( g, g.has ) <= energy_slack );
          const bool moves  = !( energy_excess( g, g.moved ) <= energy_slack + apart );
          if( g.driven || ( !speeds && !moves ) ) {
            continue;
          }
          STYX_HOOK_ENERGY_RISE( w, i, g.count, g.had, g.has, g.moved );
          const fp64 most = energy_slack + apart;
          if( cap && speeds ) {
            g.keep_speeds = share_kept( g.had + 0.5 * g.mass * energy_slack * energy_slack, g.has );
          }
          if( cap && moves ) {
            g.keep_moves = share_kept( g.had + 0.5 * g.mass * most * most, g.moved );
          }
          any = any || g.keep_speeds < 1 || g.keep_moves < 1;
        }
        return any;
      }

      // Per slot, the lowest one among the moving bodies that it touches or is joined to, straight
      // or through others. 4 bytes each from scratch, for the caller to pop.
      inline const uint32 *energy_roots( const world &w, mem::arena_ref scratch ) {
        algo::disjoint_sets sets = listed_sets( w, scratch );
        for( uint32 i = 0; i < w.contacts.count; ++i ) {
          const contact_key &c = w.contacts.keys[i];
          if( c.count > 0 && w.bodies[c.a].inverse_mass > 0 && w.bodies[c.b].inverse_mass > 0 ) {
            algo::join( sets, c.a, c.b );
          }
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( j.used && w.bodies[j.a].inverse_mass > 0 && w.bodies[j.b].inverse_mass > 0 ) {
            algo::join( sets, j.a, j.b );
          }
        }
        algo::flatten( sets, listed_slots( w ) );
        return sets.root.data;
      }

      // After a step from `start` (note_energy). root: as energy_roots gives, for a solver that has
      // no such groups of its own. `cap`: takes back what the groups have too much of. avbd: the
      // solver's memory, or nullptr, whose bodies then have no last move to go on from. From
      // scratch sizeof( energy_group ) per slot of the world.
      inline void check_energy(
        world &w, const energy_start *start, const uint32 *root, fp64 dt, bool cap,
        avbd_state *avbd, mem::arena_ref scratch
      ) {
        const usize   mark   = scratch.pos();
        energy_group *groups = scratch.push_array<energy_group>( w.body_count );
        sum_energies( w, start, root, groups, dt );
        const bool any = judge_energies( w, root, groups, dt, cap );
        for( uint32 nth = 0; any && nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          body        &b = w.bodies[i];
          if( b.inverse_mass == 0 ) {
            continue;
          }
          const energy_group &g    = groups[root[i]];
          const energy_start &s    = start[i];
          const vec3          none = vec3( 0, 0, 0 );
          if( g.keep_speeds < 1 ) {
            b.velocity         = keep_share( g.mean, b.velocity, g.keep_speeds );
            b.angular_velocity = keep_share( none, b.angular_velocity, g.keep_speeds );
          }
          if( g.keep_moves < 1 ) {
            const vec3 move = keep_share( g.mean * dt, b.position - s.position, g.keep_moves );
            const vec3 turn =
              keep_share( none, rotation_delta( b.rotation, s.rotation ), g.keep_moves );
            b.position = s.position + move;
            b.rotation = rotation_step( s.rotation, turn, 1 );
          }
          if( avbd != nullptr && ( g.keep_speeds < 1 || g.keep_moves < 1 ) ) {
            avbd->bodies[i].has_last = false;
          }
        }
        scratch.pop( scratch.pos() - mark );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx

#endif
