#pragma once

#include "avbd_energy_helpers.inl"
#include "avbd_hit_helpers.inl"
#include "avbd_impact_helpers.inl"
#include "avbd_memory_helpers.inl"
#include "avbd_momentum_helpers.inl"
#include "avbd_overlap_helpers.inl"
#include "avbd_wide_helpers.inl"
#include "energy_helpers.inl"
#include "hits_helpers.inl"
#include "threads_helpers.inl"

// The AVBD step: one implicit Euler step, minimised one body at a time. Each body takes a Newton
// step on its 6 x 6 system, where its mass pulls it to where it would go by itself, and every row
// touching it pushes with its stiffness and the force found so far. After each sweep over the
// bodies the rows' forces and stiffnesses are updated. Bodies are coloured so that no two of one
// colour touch, and swept colour by colour. Those that joints hold together go before the others,
// each tree of them solved as one.
//
// Threads can share a colour, as each body reads only the others' poses, and so nothing that
// another thread writes: the result doesn't depend on who solves which. The same goes for the loops
// over the bodies and the pairs before and after the sweeps, which take as long together.

namespace styx {
  namespace physics {
    namespace helpers {
      // Per moving body the pairs that touch it, static bodies left out.
      inline algo::key_groups touching_of(
        const world &w, const algo::edge *ends, uint32 count, mem::arena_ref scratch
      ) {
        algo::edge *moving = scratch.push_array<algo::edge>( count );
        for( uint32 i = 0; i < count; ++i ) {
          moving[i].a = w.bodies[ends[i].a].inverse_mass > 0 ? ends[i].a : algo::no_group;
          moving[i].b = w.bodies[ends[i].b].inverse_mass > 0 ? ends[i].b : algo::no_group;
        }
        return algo::edges_by_node( { moving, count }, w.body_count, listed_slots( w ), scratch );
      }

      // What a step with joints has beside the pairs.
      struct joint_step {
        joint_rows   rows;
        joint_groups groups;
        tree_set     trees;
        uint8       *smooth; // per body, whether it steps by BDF2
        uint32       free_iterations;
      };

      // The joints with a body to move, as the step begins.
      inline joint_rows take_joints(
        const world &w, const avbd_state &state, const avbd_options &o, mem::arena_ref scratch
      ) {
        joint_rows js;
        js.count = 0;
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          js.count += holds_moving( w, w.joints[i] ) ? 1 : 0;
        }
        js.items = scratch.push_array<avbd_joint>( js.count );
        js.ends  = scratch.push_array<algo::edge>( js.count );
        uint32 n = 0;
        for( uint32 i = 0; i < w.joint_count && js.count > 0; ++i ) {
          if( holds_moving( w, w.joints[i] ) ) {
            set_joint( js.items[n], w, i, state.joints[i], joint_keep( o ), o.tuning );
            js.ends[n++] = algo::edge{ w.joints[i].a, w.joints[i].b };
          }
        }
        js.by_body = touching_of( w, js.ends, js.count, scratch );
        return js;
      }

      // Which bodies swing freely, which step by BDF2, and the trees.
      inline void begin_joints(
        joint_step &j, const world &w, col::slice<const uint32> touched, const avbd_state &state,
        const step_pairs &pairs, const avbd_options &o, mem::arena_ref scratch
      ) {
        const joint_rows &js = j.rows;
        j.groups             = group_joined( w, touched, pairs, js, scratch );
        const uint8 *is_free = j.groups.is_free;
        j.free_iterations    = o.free_iterations < o.iterations ? o.free_iterations : o.iterations;
        j.free_iterations    = j.free_iterations > 0 ? j.free_iterations : 1;
        // The joints of a free tree carry the share of the last forces that the iterations it took
        // then call for (joint_keep): with that of the most, a chain that stops after 2 every step
        // trembles.
        const fp64 all = 1 - 1.0 / fp64( o.iterations > 0 ? o.iterations : 1 );
        for( uint32 i = 0; i < js.count && all > 0; ++i ) {
          avbd_joint &r = js.items[i];
          if( is_free[r.a] || is_free[r.b] ) {
            const uint32 last     = state.bodies[is_free[r.a] ? r.a : r.b].taken;
            const fp64   own      = 1 - 1.0 / fp64( last > 0 ? last : j.free_iterations );
            avbd_line   *lines[6] = { &r.pin[0],   &r.pin[1],   &r.pin[2],
                                      &r.align[0], &r.align[1], &r.stop };
            for( int k = 0; k < 6; ++k ) {
              lines[k]->lambda *= own / all;
            }
          }
        }
        j.smooth = clear_marks( w, scratch );
        for( const uint32 i : touched ) {
          j.smooth[i] = is_joined( js, i ) && state.bodies[i].has_last ? 1 : 0;
        }
        j.trees = make_trees( w, touched, js, is_free, pairs, scratch );
      }

      // Gives a velocity that the caller changed since the last step to the past that BDF2 goes on
      // from too, as if the body had always had it. Else the change would grow to 1.5 times itself
      // over the next steps. A past step of another length is brought to this one's.
      //
      // Before overlaps are pushed apart: what that takes off a velocity is left to grow, as folded
      // hinge chains gain a little more energy without.
      inline void bring_past( const world &w, avbd_state &state, fp64 h, uint32 from, uint32 to ) {
        for( uint32 nth = from; nth < to; ++nth ) {
          const uint32      i = w.active.slots[nth];
          const body       &b = w.bodies[i];
          avbd_body_memory &m = state.bodies[i];
          if( b.inverse_mass == 0 || !m.has_last ) {
            continue;
          }
          if( state.step != h ) {
            m.last_moved  = m.last_moved * ( h / state.step );
            m.last_turned = m.last_turned * ( h / state.step );
          }
          change_past( m, b.velocity - m.left_velocity, b.angular_velocity - m.left_angular, h );
        }
      }

      // Brings the two sides of a hit's normals towards their harmonic mean, the stiffness of the
      // two in a row doubled, more the more uneven they are (avbd_tuning).
      inline void even_out( avbd_contact &c, const avbd_tuning &t ) {
        for( uint32 k = 0; k < c.count; ++k ) {
          avbd_line &l = c.point[k].push;
          const fp64 a = l.ramp[0], b = l.ramp[1];
          const fp64 low = std::fmin( a, b ), high = std::fmax( a, b );
          if( !( high > t.uneven_from * low ) ) {
            continue;
          }
          const fp64 share = high < t.uneven_all * low ?
                               ( high / low - t.uneven_from ) / ( t.uneven_all - t.uneven_from ) :
                               1;
          fp64      *lines[3] = { l.penalty, l.ramp, l.most };
          for( fp64 *of : lines ) {
            const fp64 both = 2 * of[0] * of[1] / ( of[0] + of[1] );
            of[0] += ( both - of[0] ) * share;
            of[1] += ( both - of[1] ) * share;
          }
        }
      }

      // How much a body was carried by its contacts in the last step, from 0 to 1
      // (avbd_tuning::carried_from). A contact that is new counts as if it bore the body's weight
      // where the other lies below it, as nothing yet says that it doesn't.
      inline fp64 carried_share(
        const world &w, uint32 i, const step_pairs &pairs, const avbd_contact_memory *memory,
        const avbd_tuning &t
      ) {
        const algo::key_groups &by_pair = pairs.by_body;
        fp64                    push    = 0;
        for( uint32 k = by_pair.first[i]; k < by_pair.first[i + 1]; ++k ) {
          const uint32       at  = pairs.contact[by_pair.index[k]];
          const contact_key &c   = w.contacts.keys[at];
          bool               met = false;
          for( uint32 p = 0; p < c.count; ++p ) {
            const avbd_point_memory &m = memory[at].point[p];
            push += m.push;
            met = met || m.penalty[0] > 0 || m.penalty[1] > 0;
          }
          if( !met ) {
            const fp64 down = dot( w.gravity, w.contacts.manifolds[at].normal );
            push += std::fmax( c.a == i ? -down : down, 0.0 ) / w.bodies[i].inverse_mass;
          }
        }
        const fp64 gravity = len( w.gravity );
        const fp64 share   = push * w.bodies[i].inverse_mass / ( gravity > 0 ? gravity : 10 );
        return std::fmin( std::fmax( 2 * share / t.carried_from - 1, 0.0 ), 1.0 );
      }

      // The start, ramps and caps of every pair's and joint's stiffnesses, the carried ones held
      // between start and cap. A body's stiffness is shared out over those it touches or is joined
      // to, by their weights. One on a joint counts whole: a heavy link on a light one would else
      // give their joint too little to pass a hit on.
      //
      // add_loads finds what each body's is shared over, share_stiffness gives it to a pair's
      // record, which it marks, and set_joint_stiffnesses to the joints.
      inline body_loads add_loads(
        const world &w, col::slice<const uint32> touched, const step_pairs &pairs,
        const joint_step *joints, const avbd_contact_memory *memory, const avbd_tuning &t,
        mem::arena_ref scratch
      ) {
        const algo::key_groups &by_pair  = pairs.by_body;
        fp64                   *weights  = scratch.push_array<fp64>( w.body_count );
        uint32                 *touching = scratch.push_array<uint32>( w.body_count );
        uint32 *seen = scratch.push_array<uint32>( w.body_count ); // the last to count it
        for( const uint32 i : touched ) {
          weights[i]  = 0;
          touching[i] = 0;
          seen[i]     = no_body;
        }
        for( const uint32 i : touched ) {
          if( joints != nullptr ) {
            const algo::key_groups &by_joint = joints->rows.by_body;
            for( uint32 k = by_joint.first[i]; k < by_joint.first[i + 1]; ++k ) {
              const algo::edge e     = joints->rows.ends[by_joint.index[k]];
              const uint32     other = e.a == i ? e.b : e.a;
              if( seen[other] != i ) {
                seen[other] = i;
                touching[i] += 1;
                weights[i] += 1;
              }
            }
          }
          for( uint32 k = by_pair.first[i]; k < by_pair.first[i + 1]; ++k ) {
            const algo::edge e     = pairs.ends[by_pair.index[k]];
            const uint32     other = e.a == i ? e.b : e.a;
            if( seen[other] != i ) {
              seen[other] = i;
              touching[i] += 1;
              weights[i] += neighbour_weight( w.bodies[i], w.bodies[other] );
            }
          }
          if( weights[i] > 0 && weights[i] < 1 && t.carried_from > 0 ) { // all are lighter
            const fp64 carried = carried_share( w, i, pairs, memory, t );
            weights[i]         = std::fmax( weights[i], 1 - carried );
          }
        }
        return body_loads{ weights, touching };
      }

      // Per pair, one over how many its two bodies have together. Those lie next to each other.
      inline const fp64 *parts_of( const step_pairs &pairs, mem::arena_ref scratch ) {
        const algo::edge *ends  = pairs.ends;
        const uint32      count = pairs.count;
        fp64             *part  = scratch.push_array<fp64>( count );
        for( uint32 i = 0; i < count; ) {
          uint32 end = i + 1;
          while( end < count && ends[end].a == ends[i].a && ends[end].b == ends[i].b ) {
            ++end;
          }
          const fp64 each = 1 / fp64( end - i );
          for( ; i < end; ++i ) {
            part[i] = each;
          }
        }
        return part;
      }

      inline void share_stiffness( avbd_contact &c, const row_source &from, uint32 pair ) {
        const avbd_options &o  = *from.o;
        const body         &ba = from.w->bodies[c.a], &bb = from.w->bodies[c.b];
        const bool          hit      = hits( c, o.tuning.impact_speed, from.h );
        const pair_share    a        = share_of( from, c.a, c.b, pair );
        const pair_share    b        = share_of( from, c.b, c.a, pair );
        const fp64          share[2] = { hit ? a.hit : a.calm, hit ? b.hit : b.calm };
        set_pair_stiffness( c, ba, bb, o, step_of( from, c.a, c.b ), share );
        if( hit ) {
          even_out( c, o.tuning );
        }
        const bool bounces = ba.restitution > 0 || bb.restitution > 0;
        from.marks[pair]   = uint8( ( hit ? mark_hit : 0 ) | ( bounces ? mark_bounces : 0 ) );
      }

      inline void set_joint_stiffnesses(
        const world &w, const joint_step &joints, const fp64 *weights,
        const avbd_body_memory *memory, const avbd_options &o, fp64 h
      ) {
        for( uint32 i = 0; i < joints.rows.count; ++i ) {
          avbd_joint  &j       = joints.rows.items[i];
          const uint8 *is_free = joints.groups.is_free;
          const fp64   share[2] =
            { weights[j.a] > 0 ? 1 / weights[j.a] : 1, weights[j.b] > 0 ? 1 / weights[j.b] : 1 };
          prepare_joint(
            j, w, o.tuning, smooth_step( h ), share, !is_free[j.a] && !is_free[j.b], memory
          );
        }
      }

      // Greedy colours in index order, so that no two bodies of one colour below last_colour touch.
      struct body_colours {
        uint32 *colour; // per body; above last_colour for one that can't move
        uint32  count;
      };

      inline body_colours colour_bodies(
        const world &w, col::slice<const uint32> touched, const step_pairs &pairs,
        const joint_step *joints, mem::arena_ref scratch
      ) {
        body_colours out;
        out.colour = scratch.push_array<uint32>( w.body_count );
        out.count  = 0;
        for( const uint32 i : touched ) {
          out.colour[i] = last_colour + 1;
          if( w.bodies[i].inverse_mass == 0 ) {
            continue;
          }
          uint64 used = 0;
          for( int list = 0; list < ( joints != nullptr ? 2 : 1 ); ++list ) {
            const algo::key_groups &by_body = list == 0 ? pairs.by_body : joints->rows.by_body;
            const algo::edge       *of      = list == 0 ? pairs.ends : joints->rows.ends;
            for( uint32 k = by_body.first[i]; k < by_body.first[i + 1]; ++k ) {
              const algo::edge e     = of[by_body.index[k]];
              const uint32     other = e.a == i ? e.b : e.a;
              if( other < i && out.colour[other] <= last_colour ) {
                used |= uint64( 1 ) << out.colour[other];
              }
            }
          }
          uint32 c = 0;
          while( c < last_colour && ( used & ( uint64( 1 ) << c ) ) != 0 ) {
            ++c;
          }
          out.colour[i] = c;
          out.count     = c + 1 > out.count ? c + 1 : out.count;
        }
        return out;
      }

      // Each body's group, named by its first body: moving bodies that touch, straight or through
      // others. They are done together.
      inline const uint32 *touching_groups(
        const world &w, const step_pairs &pairs, mem::arena_ref scratch
      ) {
        algo::disjoint_sets groups = listed_sets( w, scratch );
        for( uint32 i = 0; i < pairs.count; ++i ) {
          const algo::edge e = pairs.ends[i];
          if( w.bodies[e.a].inverse_mass > 0 && w.bodies[e.b].inverse_mass > 0 ) {
            algo::join( groups, e.a, e.b );
          }
        }
        algo::flatten( groups, listed_slots( w ) );
        return groups.root.data;
      }

      // Per body, whether it can move and its group has a pair that hits; null when none does.
      // 1 byte per body from scratch.
      inline const uint8 *mark_hits(
        const world &w, col::slice<const uint32> touched, const step_pairs &pairs,
        const uint8 *marks, const uint32 *group, mem::arena_ref scratch
      ) {
        uint8 *hit = clear_marks( w, scratch );
        bool   any = false;
        for( uint32 i = 0; i < pairs.count; ++i ) {
          if( ( marks[i] & mark_hit ) != 0 ) {
            const algo::edge e                                     = pairs.ends[i];
            hit[group[w.bodies[e.a].inverse_mass > 0 ? e.a : e.b]] = 1;
            any                                                    = true;
          }
        }
        if( !any ) {
          return nullptr;
        }
        // a group is named by its first body, so its mark is read before it is a body's own
        for( usize nth = touched.count; nth-- > 0; ) {
          const uint32 i = touched.data[nth];
          hit[i]         = w.bodies[i].inverse_mass > 0 ? hit[group[i]] : 0;
        }
        return hit;
      }

      // Sets each body's target, where it would go by itself, and moves it to a first guess: there
      // too, but with as much of gravity as it felt last step (VBD's adaptive guess), so one at
      // rest starts where it stands. `held` are the bodies that something touches or joins.
      inline void guess_poses(
        world &w, avbd_state &state, const uint8 *held, const step_rows &s, const avbd_start &st,
        fp64 h, uint32 from, uint32 to
      ) {
        const fp64 g2 = dot( w.gravity, w.gravity );
        for( uint32 nth = from; nth < to; ++nth ) {
          const uint32      i = w.active.slots[nth];
          body             &b = w.bodies[i];
          avbd_body_memory &m = state.bodies[i];
          m.taken             = 0;
          if( b.inverse_mass == 0 ) {
            continue;
          }
          s.inertial[i]   = b.position + b.velocity * h + w.gravity * ( h * h );
          const vec3 spin = b.gyroscopic ? gyroscopic_step( b, h ) : b.angular_velocity;
          s.turn[i]       = rotation_step( b.rotation, spin, h );
          if( s.smooth != nullptr && s.smooth[i] ) {
            // x + dx_last / 3 + (2h/3) (4 v - v_last) / 3 + (2h/3)^2 g, and the turn alike, with
            // the gyroscopic step's change over h as an acceleration
            const fp64 hm   = smooth_step( h );
            s.inertial[i]   = b.position + m.last_moved / 3 +
                              ( b.velocity * 4 - m.previous_velocity ) * ( hm / 3 ) +
                              w.gravity * ( hm * hm );
            const vec3 turn = m.last_turned / 3 +
                              ( b.angular_velocity * 4 - m.previous_angular ) * ( hm / 3 ) +
                              ( spin - b.angular_velocity ) * ( hm * hm / h );
            s.turn[i]       = rotation_step( b.rotation, turn, 1 );
          }
          m.previous_angular = b.angular_velocity;
          const vec3 acc     = ( b.velocity - m.previous_velocity ) / h;
          fp64       felt    = g2 > 0 ? dot( acc, w.gravity ) / g2 : 0;
          felt               = std::isfinite( felt ) ? std::fmin( std::fmax( felt, 0.0 ), 1.0 ) : 0;
          m.previous_velocity = b.velocity;
          b.rotation          = s.turn[i];
          s.free_turn[i]      = rotation_delta( b.rotation, st.rotation[i] );
          if( held[i] ) {
            s.inertia[i] = turned_inertia( b.inertia_local, st.rotation[i] );
            b.position   = b.position + b.velocity * h + w.gravity * ( felt * h * h );
          } else {
            b.position = s.inertial[i]; // nothing holds it, so it is there already
          }
          st.move[i].moved  = b.position - st.position[i];
          st.move[i].turned = s.free_turn[i];
        }
      }

      // Takes a solved step for a body, and marks its group when it went far. alone: turns_alone.
      inline void move_body(
        world &w, uint32 i, const vec6 &dx, const avbd_start &st, const wide_stop &stop, bool alone
      ) {
        body      &b  = w.bodies[i];
        const fp64 at = stop.is_free != nullptr && stop.is_free[i] ? stop.free_at : stop.at;
        if( stop.enabled && reach_of( dx, b ) >= at ) {
          stir( stop, i );
        }
        const vec3 turn( dx.v[3], dx.v[4], dx.v[5] );
        b.position       = b.position - vec3( dx.v[0], dx.v[1], dx.v[2] );
        st.move[i].moved = b.position - st.position[i];
        if( alone ) {
          st.move[i].turned = st.move[i].turned - turn;
          b.rotation        = rotation_step( st.rotation[i], st.move[i].turned, 1 );
        } else {
          b.rotation        = rotation_step( b.rotation, -turn, 1 );
          st.move[i].turned = rotation_delta( b.rotation, st.rotation[i] );
        }
      }

      // The velocities that the moves give, and the moves for the next step's BDF2. A step with an
      // impact is no past to go on from.
      inline void set_velocities(
        world &w, avbd_state &state, const avbd_start &st, const joint_step *joints, fp64 h,
        uint32 from, uint32 to
      ) {
        for( uint32 nth = from; nth < to; ++nth ) {
          const uint32      i = w.active.slots[nth];
          body             &b = w.bodies[i];
          avbd_body_memory &m = state.bodies[i];
          if( b.inverse_mass == 0 ) {
            continue;
          }
          if( joints != nullptr && joints->smooth[i] ) {
            b.velocity         = ( st.move[i].moved * 3 - m.last_moved ) / ( 2 * h );
            b.angular_velocity = ( st.move[i].turned * 3 - m.last_turned ) / ( 2 * h );
          } else {
            b.velocity         = st.move[i].moved / h;
            b.angular_velocity = st.move[i].turned / h;
          }
          m.last_moved  = st.move[i].moved;
          m.last_turned = st.move[i].turned;
          m.has_last    = joints != nullptr && is_joined( joints->rows, i );
        }
      }

      // What the step solved for is each body's turn from its start, and its spin goes with that.
      // Turned as the body has, it keeps the energy that it was given there: a spin about the axis
      // that the body turned about stays as it is, but what the contacts changed afterwards may be
      // about another. Without it a hit gave a plank that turns fast several times its energy.
      inline void turn_spins(
        world &w, const step_rows &s, const avbd_start &st, uint32 from, uint32 to
      ) {
        for( uint32 nth = from; nth < to; ++nth ) {
          const uint32 i = w.active.slots[nth];
          body        &b = w.bodies[i];
          if( b.inverse_mass > 0 && turns_alone( s, i ) ) {
            b.angular_velocity = rotate( b.angular_velocity, b.rotation * conj( st.rotation[i] ) );
          }
        }
      }

      // A body's velocity and turning speed as the solve began.
      struct start_speed {
        vec3 velocity, angular;
      };

      inline start_speed speed_at_start( const world &w, const avbd_state &state, uint32 i ) {
        const body             &b = w.bodies[i];
        const avbd_body_memory &m = state.bodies[i];
        return b.inverse_mass > 0 ? start_speed{ m.previous_velocity, m.previous_angular } :
                                    start_speed{ b.velocity, b.angular_velocity };
      }

      // Restitution: each point that approached faster than the threshold and pushed gets its
      // normal velocity set to -e times its approach, by impulses on top of the step's own, the
      // total held to push only. After the pairs are stored, whose blows get what is added.
      struct bounce_row {
        bounce_point point;
        fp64         before, pushed; // the point's whole impulse, N s
        fp64        *given;          // its contact_blow's
      };

      inline void bounce_points(
        world &w, const avbd_state &state, const row_source &from, mem::arena_ref scratch
      ) {
        const step_pairs  &pairs  = from.rows->pairs;
        const contact_set &cs     = w.contacts;
        const avbd_start  &st     = *from.start;
        uint32             points = 0;
        for( uint32 i = 0; i < pairs.count; ++i ) {
          const bool bounces = ( from.marks[i] & mark_bounces ) != 0;
          points += bounces ? cs.keys[pairs.contact[i]].count : 0;
        }
        if( points == 0 ) {
          return;
        }
        bounce_row *rows = scratch.push_array<bounce_row>( points );
        uint32      kept = 0;
        for( uint32 i = 0; i < pairs.count; ++i ) {
          if( ( from.marks[i] & mark_bounces ) == 0 ) {
            continue;
          }
          const uint32                     at = pairs.contact[i];
          const contact_key               &c  = cs.keys[at];
          const geometric::manifold_point *p  = points_of( cs, from.points, at );
          const vec3                       n  = cs.manifolds[at].normal;
          const start_speed                a  = speed_at_start( w, state, c.a ),
                                           b  = speed_at_start( w, state, c.b );
          for( uint32 k = 0; k < c.count; ++k ) {
            const fp64 lambda   = from.memory[at].point[k].lambda_n;
            const vec3 arm_a    = p[k].point_a - st.position[c.a];
            const vec3 arm_b    = p[k].point_b - st.position[c.b];
            const fp64 approach = dot( n, a.velocity - b.velocity ) +
                                  dot( cross( arm_a, n ), a.angular ) -
                                  dot( cross( arm_b, n ), b.angular );
            if( approach <= -w.restitution_threshold && lambda < 0 ) {
              const fp64  give = std::fmax( w.bodies[c.a].restitution, w.bodies[c.b].restitution );
              bounce_row &r    = rows[kept++];
              r.point          = bounce_point{ c.a, c.b, n, arm_a, arm_b, approach, give };
              r.before         = -lambda * from.h;
              r.pushed         = r.before;
              r.given          = &w.contacts.blows[at].given[k];
            }
          }
        }
        for( uint32 pass = 0; pass < from.o->tuning.restitution_passes; ++pass ) {
          for( uint32 i = 0; i < kept; ++i ) {
            rows[i].pushed = bounce( w, rows[i].point, rows[i].pushed );
          }
        }
        for( uint32 i = 0; i < kept; ++i ) {
          *rows[i].given += rows[i].pushed - rows[i].before;
        }
      }

      // The trees in rounds: no two of a round touch, and each comes after those before it that it
      // touches. So threads can share a round, and the result is that of the trees in their order.
      struct tree_rounds {
        const uint32 *tree;
        const uint32 *from; // each round's first place in tree, and the end of the last one
        uint32        count;
      };

      inline tree_rounds find_tree_rounds(
        const tree_set &t, const step_pairs &pairs, mem::arena_ref scratch
      ) {
        const algo::key_groups &by_pair = pairs.by_body;
        uint32                 *round   = scratch.push_array_zeroed<uint32>( t.count );
        uint32                  count   = 0;
        for( uint32 n = 0; n < t.count; ++n ) {
          for( uint32 q = t.from[n]; q < t.from[n + 1]; ++q ) {
            const uint32 i = t.body[q];
            for( uint32 k = by_pair.first[i]; k < by_pair.first[i + 1]; ++k ) {
              const algo::edge e     = pairs.ends[by_pair.index[k]];
              const uint32     other = t.tree[e.a == i ? e.b : e.a];
              if( other != no_tree && other < n && round[other] >= round[n] ) {
                round[n] = round[other] + 1;
              }
            }
          }
          count = round[n] + 1 > count ? round[n] + 1 : count;
        }
        const algo::key_groups all = algo::group_by_key( { round, t.count }, count, scratch );
        return tree_rounds{ all.index.data, all.first.data, count };
      }

      // ---- The step ----

      // A step as its passes see it, filled in as it goes on.
      template <class F> struct avbd_work {
        world              *w;
        avbd_state         *state;
        const avbd_options *o;
        thr::worker        *threads;
        fp64                h;

        const carried_contacts *carried;
        fp64                   *depth;  // per contact
        row_source              source; // what the pairs' rows are built from
        const joint_step       *joints; // null in a world without any
        body_order              order;
        step_rows               rows;
        avbd_start              start;
        wide_sweep<F>           wide;
        tree_rounds             rounds;
        const uint32           *alone; // the pairs with a record, in its order
        uint32                  alone_count;
        const fp64             *hits; // what joined bodies were hit with before the solve, or null
        // where the sweeps are
        wide_stop   stop;
        force_notes notes;
        uint32      iteration, pass; // pass: from 1
      };

      // One joint tree as one block, unless it is done.
      template <class F> inline void sweep_tree( const avbd_work<F> &s, uint32 n ) {
        const tree_set &trees = s.joints->trees;
        const uint32    root  = trees.body[trees.from[n]];
        if(
          s.stop.done[root] ||
          ( s.joints->groups.is_free[root] && s.iteration >= s.joints->free_iterations )
        ) {
          return;
        }
        solve_tree( *s.w, trees, n, s.rows, s.joints->rows, s.start, s.o->tuning, s.pass );
        for( uint32 q = trees.from[n]; q < trees.from[n + 1]; ++q ) {
          move_body( *s.w, trees.body[q], trees.move[q], s.start, s.stop, false );
          s.state->bodies[trees.body[q]].taken = s.iteration + 1;
        }
        for( uint32 q = trees.from[n]; q < trees.from[n + 1] && s.notes != note_none; ++q ) {
          if( is_noted( s.notes, s.rows, s.stop, trees.body[q] ) ) {
            note_forces( trees.body[q], s.rows, s.start, s.o->tuning );
          }
        }
      }

      // The dual pass on a joint, unless both its bodies are done. A free tree that is done keeps
      // its joints' forces.
      template <class F> inline void update_joint( const avbd_work<F> &s, avbd_joint &j ) {
        const uint8 *is_free = s.joints->groups.is_free;
        const uint8 *done    = s.stop.done;
        const bool   over =
          ( done[j.a] && done[j.b] ) ||
          ( ( is_free[j.a] || is_free[j.b] ) && s.iteration >= s.joints->free_iterations );
        if( !over ) {
          update_joint( *s.w, j, s.start, s.o->tuning, s.pass + 1 );
        }
      }

      // What the world gets of a pair of this contact, from its memory.
      template <class F> inline void store_given( const avbd_work<F> &s, uint32 at ) {
        contact_set  &cs    = s.w->contacts;
        contact_blow &blow  = cs.blows[at];
        const uint32  count = cs.keys[at].count;
        store_impulse( count, s.source.memory[at], cs.impulses[at], blow, s.h );
        for( uint32 k = 0; k < count && s.hits != nullptr; ++k ) {
          blow.given[k] += s.hits[usize( at ) * geometric::manifold_point_room + k];
        }
      }

      // A group's poses and pairs back, after the last sweep.
      template <class F> inline void store_group( const avbd_work<F> &s, const wide_body<F> &b ) {
        store_poses( b, *s.w, s.start );
        for( uint32 n = 0; n < b.count; ++n ) {
          const wide_pair<F>  &p = b.pairs[n];
          avbd_contact_memory *to[F::width];
          uint32               count[F::width];
          for( uint32 i = 0; i < F::width; ++i ) {
            const bool   stored = ( p.stored >> i & 1 ) != 0;
            const uint32 at     = stored ? s.rows.pairs.contact[p.index[i]] : 0;
            to[i]               = stored ? &s.state->contacts.items[at] : nullptr;
            count[i]            = stored ? s.w->contacts.keys[at].count : 0;
          }
          if( p.stored == 0 ) {
            continue;
          }
          store_rows( b, p, to, count );
          for( uint32 i = 0; i < F::width; ++i ) {
            if( ( p.stored >> i & 1 ) != 0 ) {
              store_given( s, s.rows.pairs.contact[p.index[i]] );
            }
          }
        }
      }

      // ---- The passes, whose things have nothing to do with each other ----

      // The bodies: what each remembers of the last step.
      template <class F> inline void do_past( const avbd_work<F> &s, uint32 from, uint32 to ) {
        world &w = *s.w;
        carry_bodies( w, *s.state, from, to );
        bring_past( w, *s.state, s.h, from, to );
      }

      // The contacts: what each remembers of the last step, and how deep it is.
      template <class F> inline void do_carry( const avbd_work<F> &s, uint32 from, uint32 to ) {
        world              &w      = *s.w;
        const avbd_options &o      = *s.o;
        const bool          brings = s.carried->count > 0;
        if( brings ) {
          carry_contacts( w, *s.state, *s.carried, o, s.h, from, to );
        }
        const avbd_contact_memory *memory = brings ? s.carried->to.items : s.state->contacts.items;
        for( uint32 i = from; i < to; ++i ) {
          s.source.points.copied[i] = 0;
          s.depth[i]                = depth_of(
            w.contacts.manifolds[i].points, w.contacts.keys[i].count, memory[i], held_overlap( o )
          );
        }
      }

      template <class F> inline void do_inertia( const avbd_work<F> &s, uint32 from, uint32 to ) {
        update_inertia( *s.w, from, to );
      }

      // The bodies: the poses they start from.
      template <class F> inline void do_start( const avbd_work<F> &s, uint32 from, uint32 to ) {
        world &w = *s.w;
        for( uint32 nth = from; nth < to; ++nth ) {
          const uint32 i         = w.active.slots[nth];
          s.start.position[i]    = w.bodies[i].position;
          s.start.rotation[i]    = w.bodies[i].rotation;
          s.start.move[i].moved  = vec3( 0, 0, 0 );
          s.start.move[i].turned = vec3( 0, 0, 0 );
        }
      }

      // The records, of the pairs with a body outside the lanes.
      template <class F> inline void do_rows( const avbd_work<F> &s, uint32 from, uint32 to ) {
        world &w = *s.w;
        for( uint32 q = from; q < to; ++q ) {
          const uint32  at = s.rows.pairs.contact[s.alone[q]];
          avbd_contact &c  = s.rows.records[q];
          set_contact(
            c, w, points_of( w.contacts, s.source.points, at ), s.start, s.source.memory[at], at,
            *s.o
          );
          share_stiffness( c, s.source, s.alone[q] );
        }
      }

      // The bodies: where they would go, and the first guess.
      template <class F> inline void do_guess( const avbd_work<F> &s, uint32 from, uint32 to ) {
        guess_poses( *s.w, *s.state, s.order.held, s.rows, s.start, s.h, from, to );
      }

      // The groups: the bodies and their pairs into lanes.
      template <class F> inline void do_fill( const avbd_work<F> &s, uint32 from, uint32 to ) {
        fill_groups( s.wide, from, to, s.source );
      }

      // The joint trees of one round.
      template <class F> inline void do_trees( const avbd_work<F> &s, uint32 from, uint32 to ) {
        for( uint32 q = from; q < to; ++q ) {
          sweep_tree( s, s.rounds.tree[q] );
        }
      }

      // The groups of one colour.
      template <class F> inline void do_groups( const avbd_work<F> &s, uint32 from, uint32 to ) {
        sweep_groups( s.wide, from, to, s.rows, s.stop, s.notes );
      }

      // The groups: their pairs' forces and stiffnesses.
      template <class F> inline void do_dual( const avbd_work<F> &s, uint32 from, uint32 to ) {
        update_groups( s.wide, from, to, s.stop.done, s.o->tuning );
      }

      // The pairs that a body outside the lanes reads.
      template <class F>
      inline void do_dual_alone( const avbd_work<F> &s, uint32 from, uint32 to ) {
        for( uint32 q = from; q < to; ++q ) {
          const algo::edge e = s.rows.pairs.ends[s.alone[q]];
          if( !s.stop.done[e.a] || !s.stop.done[e.b] ) {
            update_contact( s.rows.records[q], s.start, *s.o );
          }
        }
      }

      template <class F>
      inline void do_dual_joints( const avbd_work<F> &s, uint32 from, uint32 to ) {
        for( uint32 i = from; i < to; ++i ) {
          update_joint( s, s.joints->rows.items[i] );
        }
      }

      // The groups: the poses back, and what the world and the next step get.
      template <class F> inline void do_unpack( const avbd_work<F> &s, uint32 from, uint32 to ) {
        for( uint32 g = from; g < to; ++g ) {
          store_group( s, s.wide.groups[g] );
        }
      }

      // The records of pairs with no body in lanes: what the world and the next step get.
      template <class F> inline void do_store( const avbd_work<F> &s, uint32 from, uint32 to ) {
        for( uint32 q = from; q < to; ++q ) {
          const avbd_contact &c = s.rows.records[q];
          if( !s.wide.in_lanes[c.a] && !s.wide.in_lanes[c.b] ) {
            store_contact( c, s.state->contacts.items[c.pair], s.start, *s.o );
            store_given( s, c.pair );
          }
        }
      }

      template <class F>
      inline void do_velocities( const avbd_work<F> &s, uint32 from, uint32 to ) {
        set_velocities( *s.w, *s.state, s.start, s.joints, s.h, from, to );
      }

      // The bodies: their spin turned as they have.
      template <class F> inline void do_spins( const avbd_work<F> &s, uint32 from, uint32 to ) {
        turn_spins( *s.w, s.rows, s.start, from, to );
      }

      // The bodies: what the next step starts from.
      template <class F> inline void do_leave( const avbd_work<F> &s, uint32 from, uint32 to ) {
        leave_velocities( *s.w, *s.state, from, to );
      }

      // What a thread should have at least: some tenths of a microsecond of work, as in the soft
      // step, but most of these loops do more for each. Updating a joint is short.
      constexpr uint32 least_contacts = 32, least_pairs = 8, least_wide = 1, least_updates = 16,
                       least_tree_bodies = 4;

      template <class F>
      inline void each_body( pass_fn<avbd_work<F>> pass, const avbd_work<F> &s ) {
        run_pass( pass, s, 0, s.w->active.count, least_bodies );
      }
      template <class F>
      inline void each_record( pass_fn<avbd_work<F>> pass, const avbd_work<F> &s ) {
        run_pass( pass, s, 0, s.alone_count, least_pairs );
      }
      template <class F>
      inline void each_group( pass_fn<avbd_work<F>> pass, const avbd_work<F> &s ) {
        run_pass( pass, s, 0, s.wide.group_count, least_wide );
      }

      // The joint trees, one round after another. A tree is work enough for a thread of its own,
      // but the smallest.
      template <class F> inline void each_tree( const avbd_work<F> &s ) {
        for( uint32 r = 0; r < s.rounds.count; ++r ) {
          const uint32 from = s.rounds.from[r], to = s.rounds.from[r + 1];
          uint32       bodies = 0;
          for( uint32 q = from; q < to && s.threads != nullptr; ++q ) {
            const uint32 n = s.rounds.tree[q];
            bodies += s.joints->trees.from[n + 1] - s.joints->trees.from[n];
          }
          const uint32 most = threads_for( s.threads, bodies, least_tree_bodies );
          run_on( most < to - from ? most : to - from, do_trees, s, from, to );
        }
      }

      // One pass over the bodies that aren't done: the joint trees, then the others colour by
      // colour.
      template <class F> inline void sweep_bodies( const avbd_work<F> &s ) {
        world &w = *s.w;
        if( s.joints != nullptr ) {
          each_tree( s );
        }
        for( uint32 r = 0; r < s.wide.run_count; ++r ) {
          const wide_run &run = s.wide.runs[r];
          run_pass( do_groups, s, run.group, run.group_end, least_wide );
          for( uint32 q = run.single; q < run.single_end; ++q ) {
            const uint32 i = s.wide.single[q];
            if( s.stop.done[i] ) {
              continue;
            }
            const body_sum sum =
              s.joints != nullptr ?
                joined_sum( w, i, s.rows, s.joints->rows, s.start, s.o->tuning, s.pass ) :
                touched_sum( w.bodies[i], i, s.rows, s.start, s.o->tuning );
            move_body(
              w, i, solve6( factor6_of( matrix_of( sum ) ), side_of( sum ) ), s.start, s.stop,
              turns_alone( s.rows, i )
            );
            if( is_noted( s.notes, s.rows, s.stop, i ) ) {
              note_forces( i, s.rows, s.start, s.o->tuning );
            }
          }
        }
      }

      // The iterations: each goes through the joint trees, then the other bodies colour by colour,
      // then updates the pairs and the joints.
      template <class F>
      inline void solve_bodies(
        avbd_work<F> &s, col::slice<const uint32> touched, mem::arena_ref scratch
      ) {
        const uint32       *group   = s.order.group;
        const world        &w       = *s.w;
        const avbd_options &o       = *s.o;
        const joint_step   *joints  = s.joints;
        const uint8        *hit     = s.rows.hit;
        uint8              *done    = scratch.push_array<uint8>( w.body_count );
        std::atomic<uint8> *stirred = scratch.push_array<std::atomic<uint8>>( w.body_count );
        constexpr std::memory_order relaxed = std::memory_order_relaxed;
        for( const uint32 i : touched ) {
          done[i] = 1;
          stirred[i].store( 0, relaxed );
        }
        for( const uint32 i : s.order.solved ) {
          done[i] = 0;
        }
        const uint8    *is_free = joints != nullptr ? joints->groups.is_free : nullptr;
        const bool      stops   = o.stop_at > 0 || ( joints != nullptr && o.free_stop_at > 0 );
        const wide_stop stop = { stops, o.stop_at, o.free_stop_at, group, is_free, done, stirred };
        // the passes that only the groups with a hit take, and that no group stops by
        const bool passes_on  = hit != nullptr && o.hit_passes > 1;
        uint8     *resting    = passes_on ? scratch.push_array<uint8>( w.body_count ) : nullptr;
        wide_stop  hit_stop   = stop;
        hit_stop.enabled      = false;
        hit_stop.done         = resting;
        s.pass                = 0;
        const bool calm_notes = s.rows.noted != nullptr && o.tuning.uneven_calm > 0;
        bool       notes      = s.rows.noted != nullptr && hit != nullptr;
        for( s.iteration = 0; s.iteration < o.iterations; ++s.iteration ) {
          // A group that isn't calm after its first pass here takes the others, and moves again in
          // the next iteration if there is one. None is calm in the first iteration. The groups
          // without a hit don't take those passes, so the last iteration is their last move.
          const bool last = s.iteration + 1 == o.iterations;
          s.stop          = stop;
          s.notes         = note_none;
          if( notes && last ) {
            s.notes = passes_on ? note_unhit : note_all;
          } else if( notes && stops && s.iteration > 0 ) {
            s.notes = note_calm;
          }
          ++s.pass;
          sweep_bodies( s );
          if( passes_on ) {
            bool left = false;
            for( const uint32 i : s.order.solved ) {
              const bool calm = stops && s.iteration > 0 && !stirred[group[i]].load( relaxed );
              resting[i]      = done[i] || !hit[i] || calm ? 1 : 0;
              left            = left || !resting[i];
            }
            s.stop = hit_stop;
            for( uint32 more = 1; left && more < o.hit_passes; ++more ) {
              s.notes = notes && last && more + 1 == o.hit_passes ? note_all : note_none;
              ++s.pass;
              sweep_bodies( s );
            }
            s.stop = stop;
          }
          if( calm_notes && s.iteration == 0 ) {
            notes =
              note_calm_groups( w, s.order, s.rows, s.start, o.tuning.uneven_calm, s.h, scratch );
          }
          if( notes && s.rows.forces == nullptr ) {
            s.rows.forces = scratch.push_array_zeroed<pair_force>( s.rows.pairs.count );
          }
          each_group( do_dual, s );
          each_record( do_dual_alone, s );
          if( joints != nullptr ) {
            run_pass( do_dual_joints, s, 0, joints->rows.count, least_updates );
          }
          if( !stops ) {
            continue;
          }
          // never after the first iteration, which starts from a guess
          bool any = s.iteration == 0;
          for( const uint32 i : s.order.solved ) {
            const bool over =
              is_free != nullptr && is_free[i] && s.iteration + 1 >= joints->free_iterations;
            if( s.iteration > 0 && ( over || !stirred[group[i]].load( relaxed ) ) ) {
              done[i] = 1;
            }
            any = any || !done[i];
          }
          if( !any ) {
            break;
          }
          for( const uint32 i : s.order.solved ) {
            stirred[i].store( 0, relaxed );
          }
        }
        each_group( do_unpack, s );
        each_record( do_store, s );
      }

      // ---- What a step is set up from ----

      // What each contact remembers of the last step, and how deep it is.
      template <class F> inline void bring_contacts( avbd_work<F> &s, mem::arena_ref scratch ) {
        world                 &w       = *s.w;
        const uint32           count   = w.contacts.count;
        const carried_contacts carried = begin_carrying( w, *s.state, *s.o, s.h );
        s.carried                      = &carried; // for this pass only
        s.source.points.copies         = scratch.push_array<contact_points>( count );
        s.source.points.copied         = scratch.push_array<uint8>( count );
        s.depth                        = scratch.push_array<fp64>( count );
        run_pass( do_carry, s, 0, count, least_contacts );
        end_carrying( w, *s.state, carried );
        s.carried = nullptr;
      }

      inline step_pairs list_pairs( const world &w, mem::arena_ref scratch ) {
        const contact_set &cs      = w.contacts;
        algo::edge        *ends    = scratch.push_array<algo::edge>( cs.count );
        uint32            *contact = scratch.push_array<uint32>( cs.count );
        uint8             *points  = scratch.push_array<uint8>( cs.count );
        uint32             count   = 0;
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_key &c = cs.keys[i];
          const bool moves     = w.bodies[c.a].inverse_mass > 0 || w.bodies[c.b].inverse_mass > 0;
          if( c.count > 0 && moves ) {
            ends[count]    = algo::edge{ c.a, c.b };
            points[count]  = uint8( c.count );
            contact[count] = i;
            ++count;
          }
        }
        return step_pairs{ count, ends, contact, points, touching_of( w, ends, count, scratch ) };
      }

      // Bodies on a static one come last, as the ground should have the last word, then it goes by
      // colour, then by index.
      inline body_order order_bodies(
        const world &w, col::slice<const uint32> touched, const step_pairs &pairs,
        const joint_step *joints, mem::arena_ref scratch
      ) {
        const body_colours colours     = colour_bodies( w, touched, pairs, joints, scratch );
        uint8             *on_static   = clear_marks( w, scratch );
        uint8             *held        = clear_marks( w, scratch );
        const uint32       joint_count = joints != nullptr ? joints->rows.count : 0;
        for( uint32 i = 0; i < pairs.count + joint_count; ++i ) {
          const algo::edge e = i < pairs.count ? pairs.ends[i] : joints->rows.ends[i - pairs.count];
          held[e.a] = held[e.b] = 1;
          on_static[e.a] |= w.bodies[e.b].inverse_mass == 0 ? 1 : 0;
          on_static[e.b] |= w.bodies[e.a].inverse_mass == 0 ? 1 : 0;
        }
        uint32 *key          = scratch.push_array<uint32>( w.body_count );
        uint32 *place_key    = scratch.push_array<uint32>( touched.count );
        uint32 *solved       = scratch.push_array<uint32>( touched.count );
        uint32  solved_count = 0;
        for( uint32 nth = 0; nth < touched.count; ++nth ) {
          const uint32 i     = touched.data[nth];
          const bool   moves = held[i] && w.bodies[i].inverse_mass > 0;
          const bool   swept = moves && ( joints == nullptr || joints->trees.tree[i] == no_tree );
          if( moves ) {
            solved[solved_count++] = i;
          }
          key[i] = swept ? on_static[i] * colours.count + colours.colour[i] : algo::no_group;
          place_key[nth] = key[i];
        }
        const algo::key_groups sorted =
          algo::group_by_key( { place_key, touched.count }, 2 * colours.count, scratch );
        uint32 *swept = scratch.push_array<uint32>( sorted.index.count );
        for( uint32 q = 0; q < sorted.index.count; ++q ) {
          swept[q] = touched.data[sorted.index[q]];
        }
        const uint32 *group =
          joints != nullptr ? joints->groups.group : touching_groups( w, pairs, scratch );
        return body_order{
          held,
          on_static,
          group,
          colours.colour,
          key,
          { solved, solved_count },
          { swept, sorted.index.count }
        };
      }

      // The rows before any are built.
      inline step_rows empty_rows(
        const world &w, const step_pairs &pairs, const joint_step *joints, fp64 h,
        mem::arena_ref scratch
      ) {
        step_rows rows     = {};
        rows.pairs         = pairs;
        rows.inertial      = scratch.push_array<vec3>( w.body_count );
        rows.turn          = scratch.push_array<quat>( w.body_count );
        rows.free_turn     = scratch.push_array<vec3>( w.body_count );
        rows.inertia       = scratch.push_array<mat3>( w.body_count );
        rows.weight        = 1 / ( h * h );
        rows.smooth_weight = 1 / ( smooth_step( h ) * smooth_step( h ) );
        if( joints != nullptr ) {
          rows.first_joint = joints->rows.by_body.first.data;
          rows.smooth      = joints->smooth;
          rows.tree        = joints->trees.tree;
        }
        return rows;
      }

      // Every pair's rows, and where each body starts from: in lanes for the bodies solved there.
      // The pairs that another body reads have a record, which is updated one at a time.
      template <class F> inline void build_rows( avbd_work<F> &s, mem::arena_ref scratch ) {
        const world      &w     = *s.w;
        const step_pairs &pairs = s.rows.pairs;
        s.wide                  = make_wide_sweep<F>( w, s.rows, s.order, scratch );
        uint32 *alone           = scratch.push_array<uint32>( pairs.count );
        uint32 *record          = scratch.push_array<uint32>( pairs.count );
        s.alone                 = alone;
        s.alone_count           = 0;
        for( uint32 i = 0; i < pairs.count; ++i ) {
          const uint32 a = pairs.ends[i].a, b = pairs.ends[i].b;
          record[i] = no_record;
          if(
            ( w.bodies[a].inverse_mass > 0 && !s.wide.in_lanes[a] ) ||
            ( w.bodies[b].inverse_mass > 0 && !s.wide.in_lanes[b] )
          ) {
            record[i]              = s.alone_count;
            alone[s.alone_count++] = i;
          }
        }
        s.rows.record  = record;
        s.rows.records = scratch.push_array<avbd_contact>( s.alone_count );
        each_record( do_rows, s );
        each_body( do_guess, s );
        each_group( do_fill, s );
      }

      // Finds the groups with a hit, and whose forces are to be noted.
      template <class F>
      inline void begin_notes(
        avbd_work<F> &s, col::slice<const uint32> touched, mem::arena_ref scratch
      ) {
        const world       &w    = *s.w;
        const avbd_tuning &t    = s.o->tuning;
        step_rows         &rows = s.rows;
        rows.hit = mark_hits( w, touched, rows.pairs, s.source.marks, s.order.group, scratch );
        if( t.uneven_passes > 0 && ( rows.hit != nullptr || t.uneven_calm > 0 ) ) {
          rows.noted = clear_marks( w, scratch );
          for( const uint32 i : s.order.solved ) {
            rows.noted[i] = rows.hit != nullptr ? rows.hit[i] : 0;
          }
        }
        // with one iteration only, a hit's are noted before the calm ones are known
        if( rows.hit != nullptr ) {
          rows.forces = scratch.push_array_zeroed<pair_force>( rows.pairs.count );
        }
      }

      // The velocities from how far the bodies went, without what the iterations left wrong, and
      // then the bounces.
      template <class F>
      inline void finish_velocities(
        avbd_work<F> &s, col::slice<const uint32> touched, mem::arena_ref scratch
      ) {
        world             &w      = *s.w;
        const avbd_tuning &t      = s.o->tuning;
        const joint_step  *joints = s.joints;
        each_body( do_velocities, s );
        const free_groups floating = find_free_groups( w, s.rows, s.start, s.order, scratch );
        if( floating.any ) {
          keep_momentum( w, floating, s.rows, s.start, s.h, true );
        }
        if( s.rows.noted != nullptr && s.rows.forces != nullptr ) {
          const bool evened = even_velocities(
            w, touched, s.rows, s.start, s.source.points, s.source.memory,
            joints != nullptr ? &joints->rows.by_body : nullptr, t, s.h, scratch
          );
          if( evened && floating.any ) {
            keep_momentum( w, floating, s.rows, s.start, s.h, false );
          }
        }
        if( joints != nullptr ) {
          give_energy_back(
            w, touched, t.energy_back, joints->groups, joints->smooth, s.state->bodies, scratch
          );
        }
        bounce_points( w, *s.state, s.source, scratch );
        each_body( do_spins, s );
      }

      template <class F>
      inline void avbd_step_in_lanes(
        world &w, avbd_state &state, fp64 h, const avbd_options &o, mem::arena_ref scratch,
        thr::worker *threads
      ) {
        const usize mark = scratch.pos();
        list_touched( w, scratch );
        avbd_work<F> s;
        s.w       = &w;
        s.state   = &state;
        s.o       = &o;
        s.threads = threads;
        s.h       = h;
        each_body( do_past, s );
        bring_contacts( s, scratch );
        if( !any_moves( w ) ) {
          leave_velocities( w, state, 0, w.active.count );
          state.step = h;
          scratch.pop( scratch.pos() - mark );
          return;
        }
        const col::slice<const uint32> touched = touched_slots( w, scratch );
        const moved_points             points  = s.source.points;
        const avbd_contact_memory     *memory  = state.contacts.items;
        push_overlaps_apart( w, touched, points, s.depth, memory, o, h, scratch );
#if STYX_PHYSICS_ENERGY_CAP || STYX_PHYSICS_ENERGY_TOLD
        // from here, as that moves bodies without a speed
        const energy_start *energy = note_energy( w, h, scratch );
#endif
        each_body( do_inertia, s );
        joint_step with_joints;
        with_joints.rows   = take_joints( w, state, o, scratch );
        joint_step *joints = with_joints.rows.count > 0 ? &with_joints : nullptr;
        s.joints           = joints;
        s.hits             = nullptr;
        if( joints != nullptr ) {
          s.hits = take_impacts( w, touched, state, joints->rows, points, o.tuning, h, scratch );
        }
        s.start.position = scratch.push_array<vec3>( w.body_count );
        s.start.rotation = scratch.push_array<quat>( w.body_count );
        s.start.move     = scratch.push_array<body_move>( w.body_count );
        each_body( do_start, s );
        const step_pairs pairs = list_pairs( w, scratch );
        s.rounds               = tree_rounds{ nullptr, nullptr, 0 };
        if( joints != nullptr ) {
          begin_joints( *joints, w, touched, state, pairs, o, scratch );
          s.rounds = find_tree_rounds( joints->trees, pairs, scratch );
        }
        s.source.w      = &w;
        s.source.o      = &o;
        s.source.h      = h;
        s.source.start  = &s.start;
        s.source.rows   = &s.rows;
        s.source.memory = memory;
        s.source.loads  = add_loads( w, touched, pairs, joints, memory, o.tuning, scratch );
        s.source.part   = parts_of( pairs, scratch );
        s.source.spares = make_spares( scratch );
        s.source.marks  = scratch.push_array<uint8>( pairs.count );
        if( joints != nullptr ) {
          set_joint_stiffnesses( w, *joints, s.source.loads.weights, state.bodies, o, h );
        }
        s.order = order_bodies( w, touched, pairs, joints, scratch );
        s.rows  = empty_rows( w, pairs, joints, h, scratch );
        build_rows( s, scratch );
        begin_notes( s, touched, scratch );
        solve_bodies( s, touched, scratch );
        finish_velocities( s, touched, scratch );
#if STYX_PHYSICS_ENERGY_CAP || STYX_PHYSICS_ENERGY_TOLD
        check_energy( w, energy, s.order.group, h, STYX_PHYSICS_ENERGY_CAP != 0, &state, scratch );
#endif
        fill_hits( w, threads );
        for( uint32 i = 0; i < with_joints.rows.count; ++i ) {
          avbd_joint &j = with_joints.rows.items[i];
          store_joint( w, j, s.start, state.joints[j.index], h );
        }
        each_body( do_leave, s );
        state.step = h;
        scratch.pop( scratch.pos() - mark );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
