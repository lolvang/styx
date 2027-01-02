#pragma once

#include "../../algo/algo.h"
#include "avbd_joint_overlap_helpers.inl"

// Overlaps pushed apart before AVBD's solve: bodies are moved along their contacts' normals by
// position only, before the step records its start, so the move adds no speed and no energy.
//
// It goes from the ground up. A body's level is its distance in contacts from a static one, and
// contacts are taken from the lowest level up, the upper body moved the whole overlap, so a body
// never pushes down on its support. Bodies at the same level, or in a group touching nothing
// static, share the move by inverse mass. The contacts' points move with their bodies.
//
// Bodies on joints are left out of that, and pushed apart after it with their joints. The loose
// bodies that this moved are then gone over once more, so that they don't end inside others.
//
// A machine of joined bodies that hangs from a static one counts as lowest where it is, but gives
// a level only to bodies that nothing else holds up. A wrecking ball in a wall would otherwise
// make the bricks round it the lowest, and they would push the courses below them down.

namespace styx {
  namespace physics {
    namespace helpers {
      // The overlap that holds a contact still, as a multiple of its force over its stiffness. A
      // step starts with a share of the last force (force_kept), and the rest must come from the
      // faded stiffness times the share of the overlap that a step corrects:
      //   ( 1 - force_kept ) f = normal_keep k ( 1 - overlap_left ) overlap
      // Pushed apart, a resting pile would fall again every step to rebuild it. 0 when the solve
      // corrects no overlap, as nothing would come from it.
      inline fp64 held_overlap( const avbd_options &o ) {
        const fp64 corrects = normal_keep( o ) * ( 1 - o.tuning.overlap_left );
        return corrects > 0 ? ( 1 - o.tuning.force_kept ) / corrects : 0;
      }

      // The overlap of a contact's point that holds its load, for `held` (held_overlap); 0 for a
      // point that carried nothing.
      inline fp64 load_overlap( const avbd_point_memory &p, fp64 held ) {
        const fp64 stiff = std::fmin( p.penalty[0], p.penalty[1] );
        return stiff > 0 && p.lambda_n < 0 ? held * -p.lambda_n / stiff : 0;
      }

      // Moves contact i's points with its bodies' moves da and db: the points with each body, the
      // distance by the change along the normal (B to A).
      inline void move_points(
        const contact_set &cs, uint32 i, const moved_points &points, const vec3 &da, const vec3 &db
      ) {
        geometric::manifold_point *at    = copy_of( cs, points, i );
        const fp64                 along = dot( cs.manifolds[i].normal, da - db );
        for( uint32 k = 0; k < cs.keys[i].count; ++k ) {
          at[k].point_a = at[k].point_a + da;
          at[k].point_b = at[k].point_b + db;
          at[k].distance += along;
        }
      }

      // How deep a contact's points are, beyond what holds its load: 0 or below.
      inline fp64 depth_of(
        const geometric::manifold_point *at, uint32 count, const avbd_contact_memory &memory,
        fp64 held
      ) {
        fp64 deepest = 0;
        for( uint32 k = 0; k < count; ++k ) {
          deepest = std::fmin( deepest, at[k].distance + load_overlap( memory.point[k], held ) );
        }
        return deepest;
      }

      constexpr uint32 no_level = 0xffffffffu; // of a body that no static one is reached from

      // Sets the level of body i, and of all in its machine, and queues them; returns the new tail.
      inline uint32 reach(
        const joint_machines &machines, uint32 i, uint32 at, uint32 *level, uint32 *queue,
        uint32 tail
      ) {
        if( machines.count == 0 || machines.machine[i] == no_machine ) {
          level[i]      = at;
          queue[tail++] = i;
          return tail;
        }
        const uint32 t = machines.machine[i];
        for( uint32 q = machines.from[t]; q < machines.from[t + 1]; ++q ) {
          level[machines.body[q]] = at;
          queue[tail++]           = machines.body[q];
        }
        return tail;
      }

      // Sets the levels of the bodies that those in queue[head, tail) reach over the contacts;
      // returns the new tail. A body that has a level keeps it, and nothing is reached through it.
      inline uint32 spread_levels(
        const joint_machines &machines, const algo::key_groups &by_body, const algo::edge *ends,
        uint32 *level, uint32 *queue, uint32 head, uint32 tail
      ) {
        while( head < tail ) {
          const uint32 i = queue[head++];
          for( uint32 k = by_body.first[i]; k < by_body.first[i + 1]; ++k ) {
            const uint32 next = other_of( ends[by_body.index[k]], i );
            if( level[next] == no_level ) {
              tail = reach( machines, next, level[i] + 1, level, queue, tail );
            }
          }
        }
        return tail;
      }

      // The loose bodies' contacts to push apart, and how far the bodies have moved.
      struct loose_push {
        const algo::edge *ends;   // per contact
        const uint32     *order;  // the contacts from the ground up
        const uint32     *level;  // per body
        const uint8      *joined; // per body: left alone here
        vec3             *moved;  // per body
        vec3             *seen_a; // per contact: its bodies' moves that its points have followed
        vec3             *seen_b;
      };

      // Pushes the loose bodies apart, adding to p.moved; every contact's points follow, but the
      // bodies' own positions are the caller's to move. depth: each contact's before any move, or
      // null when only the contacts of bodies that have moved are to be looked at.
      inline void push_loose_apart(
        const world &w, const moved_points &points, const loose_push &p, const fp64 *depth,
        const avbd_contact_memory *memory, fp64 held, fp64 push_apart
      ) {
        const contact_set &cs = w.contacts;
        for( uint32 q = 0; q < cs.count; ++q ) {
          const uint32     i = p.order[q];
          const algo::edge c = p.ends[i];
          if( c.a == algo::no_group || p.joined[c.a] || p.joined[c.b] ) {
            continue;
          }
          const bool stands = is_zero( p.moved[c.a] ) && is_zero( p.moved[c.b] );
          if( stands && ( depth == nullptr || depth[i] >= 0 ) ) {
            continue;
          }
          const vec3 &n = cs.manifolds[i].normal;
          // bring the points up to the bodies' moves so far
          move_points( cs, i, points, p.moved[c.a] - p.seen_a[i], p.moved[c.b] - p.seen_b[i] );
          p.seen_a[i] = p.moved[c.a];
          p.seen_b[i] = p.moved[c.b];
          const fp64 deepest =
            depth_of( points_of( cs, points, i ), cs.keys[i].count, memory[i], held );
          const fp64 overlap = -deepest * push_apart;
          if( overlap <= 0 ) {
            continue;
          }
          const body &ba = w.bodies[c.a];
          const body &bb = w.bodies[c.b];
          // the shares of the overlap each moves: the upper body all of it, else by inverse mass
          fp64 sa = 0, sb = 0;
          if( ba.inverse_mass == 0 && bb.inverse_mass == 0 ) {
            continue;
          } else if( ba.inverse_mass == 0 || p.level[c.a] < p.level[c.b] ) {
            sb = 1;
          } else if( bb.inverse_mass == 0 || p.level[c.b] < p.level[c.a] ) {
            sa = 1;
          } else {
            sa = ba.inverse_mass / ( ba.inverse_mass + bb.inverse_mass );
            sb = 1 - sa;
          }
          const vec3 da = n * ( overlap * sa ), db = n * ( -overlap * sb );
          p.moved[c.a] = p.moved[c.a] + da;
          p.moved[c.b] = p.moved[c.b] + db;
          move_points( cs, i, points, da, db );
          p.seen_a[i] = p.moved[c.a];
          p.seen_b[i] = p.moved[c.b];
        }
        // the points that have not followed their bodies all the way
        for( uint32 i = 0; i < cs.count; ++i ) {
          const algo::edge c = p.ends[i];
          if( c.a == algo::no_group ) {
            continue;
          }
          const vec3 da = p.moved[c.a] - p.seen_a[i], db = p.moved[c.b] - p.seen_b[i];
          if( !is_zero( da ) || !is_zero( db ) ) {
            move_points( cs, i, points, da, db );
          }
        }
      }

      // The bodies that rigid joints hold, which are pushed apart with their joints.
      struct joined_bodies {
        uint8 *joined; // per body
        bool   any;
      };
      inline joined_bodies joined_bodies_of( const world &w, mem::arena_ref scratch ) {
        joined_bodies r = { clear_marks( w, scratch ), false };
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( holds_rigidly( w, j ) ) {
            r.joined[j.a] = w.bodies[j.a].inverse_mass > 0 ? 1 : 0;
            r.joined[j.b] = w.bodies[j.b].inverse_mass > 0 ? 1 : 0;
            r.any         = true;
          }
        }
        return r;
      }

      // Each body's level, its distance in contacts with points from a static body, or no_level: a
      // breadth-first search with a machine of joined bodies as one, from the statics, then on from
      // the machines that hang from one, at level 1. ends: each contact's bodies, by_body: the
      // contacts at each.
      inline const uint32 *levels_from_ground(
        const world &w, col::slice<const uint32> touched, const joint_machines &machines,
        const algo::key_groups &by_body, const algo::edge *ends, mem::arena_ref scratch
      ) {
        uint32 *level = scratch.push_array<uint32>( w.body_count );
        uint32 *queue = scratch.push_array<uint32>( w.body_count + 1 );
        uint32 *hung  = scratch.push_array<uint32>( w.body_count + 1 );
        uint32  tail = 0, hung_count = 0;
        for( const uint32 i : touched ) {
          level[i] = w.bodies[i].inverse_mass == 0 ? 0 : no_level;
          if( level[i] == 0 ) {
            queue[tail++] = i;
          }
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( !holds_rigidly( w, j ) ) {
            continue;
          }
          if( w.bodies[j.a].inverse_mass == 0 && level[j.b] == no_level ) {
            hung_count = reach( machines, j.b, 1, level, hung, hung_count );
          } else if( w.bodies[j.b].inverse_mass == 0 && level[j.a] == no_level ) {
            hung_count = reach( machines, j.a, 1, level, hung, hung_count );
          }
        }
        const uint32 grounded = spread_levels( machines, by_body, ends, level, queue, 0, tail );
        tail                  = grounded;
        for( uint32 i = 0; i < hung_count; ++i ) {
          queue[tail++] = hung[i];
        }
        spread_levels( machines, by_body, ends, level, queue, grounded, tail );
        return level;
      }

      // The contacts by their lower body's level, those of floating groups last.
      inline const uint32 *contacts_from_ground(
        const contact_set &cs, col::slice<const uint32> touched, const uint32 *level,
        mem::arena_ref scratch
      ) {
        uint32 most = 0;
        for( const uint32 i : touched ) {
          if( level[i] != no_level && level[i] > most ) {
            most = level[i];
          }
        }
        uint32 *bucket = scratch.push_array<uint32>( cs.count );
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_key &c  = cs.keys[i];
          const uint32       lo = level[c.a] < level[c.b] ? level[c.a] : level[c.b];
          bucket[i]             = lo == no_level ? most + 1 : lo;
        }
        return algo::group_by_key( { bucket, cs.count }, most + 2, scratch ).index.data;
      }

      // Pushes the jointed bodies apart, and then the loose ones that they moved from their loose
      // neighbours. p: as the loose bodies' push left it, the bodies moved by it. from: where the
      // bodies were before that. p.moved is the whole move after it.
      inline void push_joined_then_loose(
        world &w, col::slice<const uint32> touched, const moved_points &points, const loose_push &p,
        const joint_machines &machines, const vec3 *from, const avbd_contact_memory *memory,
        fp64 held, const avbd_tuning &t, mem::arena_ref scratch
      ) {
        push_joined_apart( w, touched, points, p.joined, p.level, machines, t, scratch );
        vec3 *start = scratch.push_array<vec3>( w.body_count );
        bool  any   = false;
        for( const uint32 i : touched ) {
          const vec3 d         = w.bodies[i].position - from[i] - p.moved[i];
          const bool by_joined = !p.joined[i] && dot( d, d ) > 1e-24; // not only rounding
          start[i] = p.moved[i] = by_joined ? d : vec3( 0, 0, 0 );
          any                   = any || by_joined;
        }
        if( any ) {
          // the points at joined bodies have followed already
          for( uint32 i = 0; i < w.contacts.count; ++i ) {
            const algo::edge c        = p.ends[i];
            const bool       followed = c.a != algo::no_group && ( p.joined[c.a] || p.joined[c.b] );
            p.seen_a[i]               = followed ? p.moved[c.a] : vec3( 0, 0, 0 );
            p.seen_b[i]               = followed ? p.moved[c.b] : vec3( 0, 0, 0 );
          }
          push_loose_apart( w, points, p, nullptr, memory, held, t.push_apart );
        }
        for( const uint32 i : touched ) {
          w.bodies[i].position = w.bodies[i].position + ( p.moved[i] - start[i] );
          p.moved[i]           = w.bodies[i].position - from[i];
        }
      }

      // Gravity added speed over the distance moved: a body that fell d into another spent about
      // d / |v| inside it, at most a step, and gained g t, which a bounce would return as height.
      // Takes that back.
      inline void take_back_fall(
        world &w, col::slice<const uint32> touched, const vec3 *moved, fp64 h
      ) {
        for( const uint32 i : touched ) {
          body      &b = w.bodies[i];
          const fp64 d = len( moved[i] );
          if( d == 0 ) {
            continue;
          }
          const vec3 u = moved[i] / d;
          // below 0: moving against the push, into the overlap, and gravity drove it in
          const fp64 vn = dot( b.velocity, u ), gn = dot( w.gravity, u );
          if( vn < 0 && gn < 0 ) {
            // the time inside, at most a step: gravity adds no more than a step's worth per step
            const fp64 inside = std::fmin( d / -vn, h );
            const fp64 back   = std::fmin( -gn * inside, -vn ); // never turned around
            b.velocity        = b.velocity + u * back;
          }
        }
      }

      // Moves the bodies apart, and `points` with them. depth: each contact's as they are now
      // (depth_of), so that those with nothing to push, most of them, need not be read again.
      // touched: touched_slots.
      inline void push_overlaps_apart(
        world &w, col::slice<const uint32> touched, const moved_points &points, const fp64 *depth,
        const avbd_contact_memory *memory, const avbd_options &o, fp64 h, mem::arena_ref scratch
      ) {
        const contact_set  &cs   = w.contacts;
        const usize         mark = scratch.pos();
        const joined_bodies jb   = joined_bodies_of( w, scratch );
        bool                deep = false;
        for( uint32 i = 0; i < cs.count && !deep; ++i ) {
          deep = depth[i] < 0;
        }
        if( !jb.any && !deep ) {
          scratch.pop( scratch.pos() - mark );
          return; // nothing to push
        }
        algo::edge *ends = scratch.push_array<algo::edge>( cs.count );
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_key &c = cs.keys[i];
          ends[i] =
            c.count > 0 ? algo::edge{ c.a, c.b } : algo::edge{ algo::no_group, algo::no_group };
        }
        const algo::key_groups by_body =
          algo::edges_by_node( { ends, cs.count }, w.body_count, listed_slots( w ), scratch );
        joint_machines machines{};
        if( jb.any ) {
          machines = find_machines( w, touched, by_body, scratch );
        }
        loose_push loose;
        loose.ends   = ends;
        loose.joined = jb.joined;
        loose.level  = levels_from_ground( w, touched, machines, by_body, ends, scratch );
        loose.order  = contacts_from_ground( cs, touched, loose.level, scratch );
        loose.moved  = scratch.push_array<vec3>( w.body_count );
        loose.seen_a = scratch.push_array<vec3>( cs.count + 1 );
        loose.seen_b = scratch.push_array<vec3>( cs.count + 1 );
        for( const uint32 i : touched ) {
          loose.moved[i] = vec3( 0, 0, 0 );
        }
        for( uint32 i = 0; i < cs.count; ++i ) {
          loose.seen_a[i] = loose.seen_b[i] = vec3( 0, 0, 0 );
        }
        const fp64 held = held_overlap( o );
        push_loose_apart( w, points, loose, depth, memory, held, o.tuning.push_apart );
        vec3 *from = jb.any ? scratch.push_array<vec3>( w.body_count ) : nullptr;
        for( const uint32 i : touched ) {
          const vec3 was = w.bodies[i].position;
          if( jb.any ) {
            from[i] = was;
          }
          w.bodies[i].position = was + loose.moved[i];
        }
        if( jb.any ) {
          push_joined_then_loose(
            w, touched, points, loose, machines, from, memory, held, o.tuning, scratch
          );
        }
        take_back_fall( w, touched, loose.moved, h );
        scratch.pop( scratch.pos() - mark );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
