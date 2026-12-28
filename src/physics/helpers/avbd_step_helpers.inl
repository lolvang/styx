#pragma once

#include "avbd_energy_helpers.inl"
#include "avbd_hit_helpers.inl"
#include "avbd_impact_helpers.inl"
#include "avbd_memory_helpers.inl"
#include "avbd_overlap_helpers.inl"
#include "avbd_wide_helpers.inl"

// The AVBD step: one implicit Euler step, minimised one body at a time. Each body takes a Newton
// step on its 6 x 6 system, where its mass pulls it to where it would go by itself, and every row
// touching it pushes with its stiffness and the force found so far. After each sweep over the
// bodies the rows' forces and stiffnesses are updated. Bodies are coloured so that no two of one
// colour touch, and swept colour by colour. Those that joints hold together go before the others,
// each tree of them solved as one.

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
        return algo::edges_by_node( { moving, count }, w.body_count, scratch );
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
        joint_step &j, const world &w, const avbd_state &state, const avbd_contact *pairs,
        const algo::edge *pair_ends, uint32 pair_count, const avbd_options &o,
        mem::arena_ref scratch
      ) {
        const joint_rows &js = j.rows;
        j.groups             = group_joined( w, pairs, pair_count, js, scratch );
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
        j.smooth = scratch.push_array<uint8>( w.body_count );
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          j.smooth[i]    = is_joined( js, i ) && state.bodies[i].has_last ? 1 : 0;
        }
        j.trees = make_trees( w, js, is_free, pair_ends, pair_count, scratch );
      }

      // Gives a velocity that the caller changed since the last step to the past that BDF2 goes on
      // from too, as if the body had always had it. Else the change would grow to 1.5 times itself
      // over the next steps. A past step of another length is brought to this one's.
      //
      // Before overlaps are pushed apart: what that takes off a velocity is left to grow, as folded
      // hinge chains gain a little more energy without.
      inline void bring_past( const world &w, avbd_state &state, fp64 h ) {
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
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

      // The mass term's step under BDF2.
      inline fp64 smooth_step( fp64 h ) { return h * 2 / 3; }

      // Brings the two sides of a hit's normals towards their harmonic mean, the stiffness of the
      // two in a row doubled, more the more uneven they are (avbd_tuning).
      inline void even_out( avbd_contact &c, const avbd_tuning &t ) {
        for( uint32 k = 0; k < c.count; ++k ) {
          avbd_line &l = c.push[k];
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

      // The start, ramps and caps of every pair's and joint's stiffnesses, the carried ones held
      // between start and cap. A body's stiffness is shared out over those it touches or is joined
      // to, by their weights. One on a joint counts whole: a heavy link on a light one would else
      // give their joint too little to pass a hit on.
      inline void set_stiffnesses(
        const world &w, avbd_contact *pairs, const algo::edge *ends, uint32 count,
        const algo::key_groups &by_pair, joint_step *joints, const avbd_body_memory *memory,
        const avbd_options &o, fp64 h, mem::arena_ref scratch
      ) {
        fp64   *weights  = scratch.push_array<fp64>( w.body_count );
        uint32 *touching = scratch.push_array<uint32>( w.body_count );
        uint32 *seen     = scratch.push_array<uint32>( w.body_count ); // the last to count it
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          weights[i]     = 0;
          touching[i]    = 0;
          seen[i]        = no_body;
        }
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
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
            const algo::edge e     = ends[by_pair.index[k]];
            const uint32     other = e.a == i ? e.b : e.a;
            if( seen[other] != i ) {
              seen[other] = i;
              touching[i] += 1;
              weights[i] += neighbour_weight( w.bodies[i], w.bodies[other] );
            }
          }
        }
        for( uint32 i = 0; i < count; ++i ) {
          avbd_contact &c     = pairs[i];
          const uint32  at[2] = { c.a, c.b };
          const body   &ba = w.bodies[c.a], &bb = w.bodies[c.b];
          const bool    hit  = hits( c, o.tuning.impact_speed, h );
          const bool by_bdf2 = joints != nullptr &&
                               ( is_joined( joints->rows, c.a ) || is_joined( joints->rows, c.b ) );
          fp64       share[2] = { 1, 1 }; // a body that can't move takes the other's stiffness
          for( int side = 0; side < 2; ++side ) {
            if( touching[at[side]] > 0 ) {
              share[side] = hit ? 1 / fp64( touching[at[side]] ) :
                                  neighbour_weight( side == 0 ? ba : bb, side == 0 ? bb : ba ) /
                                    weights[at[side]];
            }
          }
          set_pair_stiffness( c, ba, bb, o, by_bdf2 ? smooth_step( h ) : h, share );
          if( hit ) {
            even_out( c, o.tuning );
          }
        }
        for( uint32 i = 0; joints != nullptr && i < joints->rows.count; ++i ) {
          avbd_joint  &j       = joints->rows.items[i];
          const uint8 *is_free = joints->groups.is_free;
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
        const world &w, const algo::edge *ends, const algo::key_groups &by_pair,
        const joint_rows *joints, mem::arena_ref scratch
      ) {
        body_colours out;
        out.colour = scratch.push_array<uint32>( w.body_count );
        out.count  = 0;
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          out.colour[i]  = last_colour + 1;
          if( w.bodies[i].inverse_mass == 0 ) {
            continue;
          }
          uint64 used = 0;
          for( int list = 0; list < ( joints != nullptr ? 2 : 1 ); ++list ) {
            const algo::key_groups &by_body = list == 0 ? by_pair : joints->by_body;
            const algo::edge       *of      = list == 0 ? ends : joints->ends;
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
        const world &w, const algo::edge *ends, uint32 count, mem::arena_ref scratch
      ) {
        algo::disjoint_sets groups = algo::make_disjoint_sets( w.body_count, scratch );
        for( uint32 i = 0; i < count; ++i ) {
          if( w.bodies[ends[i].a].inverse_mass > 0 && w.bodies[ends[i].b].inverse_mass > 0 ) {
            algo::join( groups, ends[i].a, ends[i].b );
          }
        }
        algo::flatten( groups );
        return groups.root.data;
      }

      // Per body, whether it can move and its group has a pair that hits; null when none does.
      // 1 byte per body from scratch.
      inline const uint8 *mark_hits(
        const world &w, const avbd_contact *pairs, uint32 count, const uint32 *group,
        const avbd_options &o, fp64 h, mem::arena_ref scratch
      ) {
        uint8 *hit = scratch.push_array_zeroed<uint8>( w.body_count );
        bool   any = false;
        for( uint32 i = 0; i < count; ++i ) {
          const avbd_contact &c = pairs[i];
          if( hits( c, o.tuning.impact_speed, h ) ) {
            hit[group[w.bodies[c.a].inverse_mass > 0 ? c.a : c.b]] = 1;
            any                                                    = true;
          }
        }
        if( !any ) {
          return nullptr;
        }
        // a group is named by its first body, so its mark is read before it is a body's own
        for( uint32 nth = w.active.count; nth-- > 0; ) {
          const uint32 i = w.active.slots[nth];
          hit[i]         = w.bodies[i].inverse_mass > 0 ? hit[group[i]] : 0;
        }
        return hit;
      }

      // Sets each body's target, where it would go by itself, and moves it to a first guess: there
      // too, but with as much of gravity as it felt last step (VBD's adaptive guess), so one at
      // rest starts where it stands. `held` are the bodies that something touches or joins.
      inline void guess_poses(
        world &w, avbd_state &state, const uint8 *held, const step_rows &s, avbd_start &st, fp64 h
      ) {
        const fp64 g2 = dot( w.gravity, w.gravity );
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32      i = w.active.slots[nth];
          body             &b = w.bodies[i];
          avbd_body_memory &m = state.bodies[i];
          m.taken             = 0;
          if( b.inverse_mass == 0 ) {
            continue;
          }
          const mat3 r    = mat3( b.rotation );
          s.inertia[i]    = r * b.inertia_local * transpose( r );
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
          if( held[i] ) {
            b.position = b.position + b.velocity * h + w.gravity * ( felt * h * h );
          } else {
            b.position = s.inertial[i]; // nothing holds it, so it is there already
          }
          st.moved[i]  = b.position - st.position[i];
          st.turned[i] = rotation_delta( b.rotation, st.rotation[i] );
        }
      }

      // Takes a solved step for a body, and marks its group when it went far.
      inline void move_body(
        world &w, uint32 i, const vec6 &dx, avbd_start &st, const wide_stop &stop
      ) {
        body      &b  = w.bodies[i];
        const fp64 at = stop.is_free != nullptr && stop.is_free[i] ? stop.free_at : stop.at;
        if( stop.enabled && reach_of( dx, b ) >= at ) {
          stop.stirred[stop.group[i]] = 1;
        }
        b.position   = b.position - vec3( dx.v[0], dx.v[1], dx.v[2] );
        b.rotation   = rotation_step( b.rotation, -vec3( dx.v[3], dx.v[4], dx.v[5] ), 1 );
        st.moved[i]  = b.position - st.position[i];
        st.turned[i] = rotation_delta( b.rotation, st.rotation[i] );
      }

      // The joint trees of an iteration, each as one block, but for those that are done.
      inline void sweep_trees(
        world &w, const step_rows &s, const joint_step &joints, avbd_state &state, avbd_start &st,
        const wide_stop &stop, const avbd_tuning &t, uint32 iteration, uint32 pass
      ) {
        const tree_set &trees = joints.trees;
        for( uint32 n = 0; n < trees.count; ++n ) {
          const uint32 root = trees.body[trees.from[n]];
          if(
            stop.done[root] ||
            ( joints.groups.is_free[root] && iteration >= joints.free_iterations )
          ) {
            continue;
          }
          solve_tree( w, trees, n, s, joints.rows, st, t, pass );
          for( uint32 q = trees.from[n]; q < trees.from[n + 1]; ++q ) {
            move_body( w, trees.body[q], trees.move[q], st, stop );
            state.bodies[trees.body[q]].taken = iteration + 1;
          }
          for( uint32 q = trees.from[n]; q < trees.from[n + 1] && s.hit != nullptr; ++q ) {
            if( s.hit[trees.body[q]] ) {
              note_forces( trees.body[q], s, st, t );
            }
          }
        }
      }

      // One pass over the bodies that aren't done, the step's `pass`th from 1: the joint trees,
      // then the others colour by colour.
      template <class F>
      inline void sweep_bodies(
        world &w, avbd_state &state, const step_rows &s, avbd_start &st, wide_sweep<F> &wide,
        const joint_step *joints, const wide_stop &stop, const avbd_tuning &t, uint32 iteration,
        uint32 pass
      ) {
        if( joints != nullptr ) {
          sweep_trees( w, s, *joints, state, st, stop, t, iteration, pass );
        }
        for( uint32 r = 0; r < wide.run_count; ++r ) {
          const wide_run &run = wide.runs[r];
          sweep_groups( wide, run.group, run.group_end, s, stop );
          for( uint32 q = run.single; q < run.single_end; ++q ) {
            const uint32 i = wide.single[q];
            if( stop.done[i] ) {
              continue;
            }
            const body_sum sum = joints != nullptr ?
                                   joined_sum( w, i, s, joints->rows, st, t, pass ) :
                                   touched_sum( w.bodies[i], i, s, st, t );
            move_body( w, i, solve6( factor6_of( matrix_of( sum ) ), side_of( sum ) ), st, stop );
            if( s.hit != nullptr && s.hit[i] ) {
              note_forces( i, s, st, t );
            }
          }
        }
      }

      // The iterations: each goes through the joint trees, then the other bodies colour by colour,
      // then updates the pairs and the joints. joints is null in a world without any. group names
      // each body's group.
      template <class F>
      inline void solve_bodies(
        world &w, avbd_state &state, const step_rows &s, avbd_start &st, wide_sweep<F> &wide,
        const algo::edge *ends, uint32 pair_count, const joint_step *joints, const uint32 *group,
        const avbd_options &o, mem::arena_ref scratch
      ) {
        uint8 *done    = scratch.push_array<uint8>( w.body_count );
        uint8 *stirred = scratch.push_array_zeroed<uint8>( w.body_count );
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          done[i]        = w.bodies[i].inverse_mass == 0 ? 1 : 0;
        }
        const uint8    *is_free = joints != nullptr ? joints->groups.is_free : nullptr;
        const bool      stops   = o.stop_at > 0 || ( joints != nullptr && o.free_stop_at > 0 );
        const wide_stop stop = { stops, o.stop_at, o.free_stop_at, group, is_free, done, stirred };
        // the pairs that a body outside the lanes reads, updated one at a time
        uint32 *alone       = scratch.push_array<uint32>( pair_count );
        uint32  alone_count = 0;
        for( uint32 i = 0; i < pair_count; ++i ) {
          const uint32 a = ends[i].a, b = ends[i].b;
          if(
            ( w.bodies[a].inverse_mass > 0 && !wide.in_lanes[a] ) ||
            ( w.bodies[b].inverse_mass > 0 && !wide.in_lanes[b] )
          ) {
            alone[alone_count++] = i;
          }
        }
        // the passes that only the groups with a hit take, and that no group stops by
        const bool passes_on = s.hit != nullptr && o.hit_passes > 1;
        uint8     *resting   = passes_on ? scratch.push_array<uint8>( w.body_count ) : nullptr;
        wide_stop  hit_stop  = stop;
        hit_stop.enabled     = false;
        hit_stop.done        = resting;
        uint32 pass          = 0;
        for( uint32 it = 0; it < o.iterations; ++it ) {
          sweep_bodies( w, state, s, st, wide, joints, stop, o.tuning, it, ++pass );
          if( passes_on ) {
            bool left = false;
            for( uint32 nth = 0; nth < w.active.count; ++nth ) {
              const uint32 i    = w.active.slots[nth];
              const bool   calm = stops && it > 0 && !stirred[group[i]];
              resting[i]        = done[i] || !s.hit[i] || calm ? 1 : 0;
              left              = left || !resting[i];
            }
            for( uint32 more = 1; left && more < o.hit_passes; ++more ) {
              sweep_bodies( w, state, s, st, wide, joints, hit_stop, o.tuning, it, ++pass );
            }
          }
          update_groups( wide, done );
          for( uint32 q = 0; q < alone_count; ++q ) {
            if( !done[ends[alone[q]].a] || !done[ends[alone[q]].b] ) {
              update_contact( s.pairs[alone[q]], st, o );
            }
          }
          for( uint32 q = 0; joints != nullptr && q < joints->rows.count; ++q ) {
            avbd_joint &j = joints->rows.items[q];
            // a free tree that is done keeps its joints' forces
            const bool over = ( done[j.a] && done[j.b] ) ||
                              ( ( is_free[j.a] || is_free[j.b] ) && it >= joints->free_iterations );
            if( !over ) {
              update_joint( w, j, st, o.tuning, pass + 1 );
            }
          }
          if( !stops ) {
            continue;
          }
          // never after the first iteration, which starts from a guess
          bool any = it == 0;
          for( uint32 nth = 0; nth < w.active.count; ++nth ) {
            const uint32 i  = w.active.slots[nth];
            const bool over = is_free != nullptr && is_free[i] && it + 1 >= joints->free_iterations;
            if( it > 0 && ( over || !stirred[stop.group[i]] ) ) {
              done[i] = 1;
            }
            any = any || !done[i];
          }
          if( !any ) {
            break;
          }
          for( uint32 nth = 0; nth < w.active.count; ++nth ) {
            const uint32 i = w.active.slots[nth];
            stirred[i]     = 0;
          }
        }
        store_groups( wide, w, st );
      }

      // The velocities that the moves give, and the moves for the next step's BDF2. A step with an
      // impact is no past to go on from.
      inline void set_velocities(
        world &w, avbd_state &state, const avbd_start &st, const joint_step *joints, fp64 h
      ) {
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32      i = w.active.slots[nth];
          body             &b = w.bodies[i];
          avbd_body_memory &m = state.bodies[i];
          if( b.inverse_mass == 0 ) {
            continue;
          }
          if( joints != nullptr && joints->smooth[i] ) {
            b.velocity         = ( st.moved[i] * 3 - m.last_moved ) / ( 2 * h );
            b.angular_velocity = ( st.turned[i] * 3 - m.last_turned ) / ( 2 * h );
          } else {
            b.velocity         = st.moved[i] / h;
            b.angular_velocity = st.turned[i] / h;
          }
          m.last_moved  = st.moved[i];
          m.last_turned = st.turned[i];
          m.has_last    = joints != nullptr && is_joined( joints->rows, i );
        }
      }

      // Restitution: each point that approached faster than the threshold and pushed gets its
      // normal velocity set to -e times its approach, by impulses on top of the step's own, the
      // total held to push only. Returns the points' whole impulses, by pair, or nullptr when
      // nothing bounces.
      inline const fp64 *bounce_points(
        world &w, const avbd_start &st, const avbd_contact *pairs, uint32 count,
        const avbd_options &o, fp64 h, mem::arena_ref scratch
      ) {
        constexpr uint32 room    = geometric::manifold_point_room;
        bool             bounces = false;
        for( uint32 i = 0; i < count && !bounces; ++i ) {
          bounces = pairs[i].restitution > 0;
        }
        if( !bounces ) {
          return nullptr;
        }
        fp64 *pushed = scratch.push_array<fp64>( usize( count ) * room );
        for( uint32 i = 0; i < count; ++i ) {
          for( uint32 k = 0; k < pairs[i].count; ++k ) {
            pushed[usize( i ) * room + k] = -pairs[i].push[k].lambda * h;
          }
        }
        for( uint32 pass = 0; pass < o.tuning.restitution_passes; ++pass ) {
          for( uint32 i = 0; i < count; ++i ) {
            const avbd_contact &c = pairs[i];
            for( uint32 k = 0; k < c.count && c.restitution > 0; ++k ) {
              if( c.approach[k] <= -w.restitution_threshold && c.push[k].lambda < 0 ) {
                const bounce_point p   = { c.a,        c.b,           c.normal,     c.arm_a[k],
                                           c.arm_b[k], c.approach[k], c.restitution };
                fp64              &all = pushed[usize( i ) * room + k];
                all                    = bounce( w, st, p, all );
              }
            }
          }
        }
        return pushed;
      }

      template <class F>
      inline void avbd_step_in_lanes(
        world &w, avbd_state &state, fp64 h, const avbd_options &o, mem::arena_ref scratch
      ) {
        const usize  mark = scratch.pos();
        contact_set &cs   = w.contacts;
        list_touched( w, scratch );
        carry_memory( w, state, o, h );
        bring_past( w, state, h );
        if( !any_moves( w ) ) {
          leave_velocities( w, state, h );
          scratch.pop( scratch.pos() - mark );
          return;
        }
        contact_points *points = scratch.push_array<contact_points>( cs.count );
        for( uint32 i = 0; i < cs.count; ++i ) {
          for( uint32 k = 0; k < cs.keys[i].count; ++k ) {
            points[i].p[k] = cs.manifolds[i].points[k];
          }
        }
        push_overlaps_apart( w, points, state.contacts.items, o, h, scratch );
        update_inertia( w );
        joint_step with_joints;
        with_joints.rows = take_joints( w, state, o, scratch );
        const fp64 *hits =
          with_joints.rows.count > 0 ?
            take_impacts( w, state, with_joints.rows, points, o.tuning, h, scratch ) :
            nullptr;
        avbd_start st;
        st.position = scratch.push_array<vec3>( w.body_count );
        st.rotation = scratch.push_array<quat>( w.body_count );
        st.moved    = scratch.push_array<vec3>( w.body_count );
        st.turned   = scratch.push_array<vec3>( w.body_count );
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          st.position[i] = w.bodies[i].position;
          st.rotation[i] = w.bodies[i].rotation;
          st.moved[i]    = vec3( 0, 0, 0 );
          st.turned[i]   = vec3( 0, 0, 0 );
        }
        // the pairs with a body to move
        avbd_contact *pairs      = scratch.push_array<avbd_contact>( cs.count );
        algo::edge   *ends       = scratch.push_array<algo::edge>( cs.count );
        uint32        pair_count = 0;
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_key &c = cs.keys[i];
          const bool moves     = w.bodies[c.a].inverse_mass > 0 || w.bodies[c.b].inverse_mass > 0;
          if( c.count > 0 && moves ) {
            ends[pair_count] = algo::edge{ c.a, c.b };
            set_contact( pairs[pair_count++], w, points[i], state.contacts.items[i], i, o );
          }
        }
        const algo::key_groups by_pair = touching_of( w, ends, pair_count, scratch );
        joint_step            *joints  = with_joints.rows.count > 0 ? &with_joints : nullptr;
        if( joints != nullptr ) {
          begin_joints( *joints, w, state, pairs, ends, pair_count, o, scratch );
        }
        set_stiffnesses( w, pairs, ends, pair_count, by_pair, joints, state.bodies, o, h, scratch );
        // The order: bodies on a static one last, as the ground should have the last word, then by
        // colour, then by index. Those in joint trees are left out, and those nothing holds.
        const body_colours colours =
          colour_bodies( w, ends, by_pair, joints != nullptr ? &joints->rows : nullptr, scratch );
        uint8 *on_static = scratch.push_array_zeroed<uint8>( w.body_count );
        uint8 *is_held   = scratch.push_array_zeroed<uint8>( w.body_count );
        for( uint32 i = 0; i < pair_count + with_joints.rows.count; ++i ) {
          const algo::edge e = i < pair_count ? ends[i] : with_joints.rows.ends[i - pair_count];
          is_held[e.a] = is_held[e.b] = 1;
          on_static[e.a] |= w.bodies[e.b].inverse_mass == 0 ? 1 : 0;
          on_static[e.b] |= w.bodies[e.a].inverse_mass == 0 ? 1 : 0;
        }
        uint32 *key       = scratch.push_array<uint32>( w.body_count );
        uint32 *place_key = scratch.push_array<uint32>( w.active.count );
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i     = w.active.slots[nth];
          const bool   swept = is_held[i] && w.bodies[i].inverse_mass > 0 &&
                               ( joints == nullptr || joints->trees.tree[i] == no_tree );
          key[i] = swept ? on_static[i] * colours.count + colours.colour[i] : algo::no_group;
          place_key[nth] = key[i];
        }
        const algo::key_groups order =
          algo::group_by_key( { place_key, w.active.count }, 2 * colours.count, scratch );
        uint32 *swept_slots = scratch.push_array<uint32>( order.index.count );
        for( uint32 q = 0; q < order.index.count; ++q ) {
          swept_slots[q] = w.active.slots[order.index[q]];
        }
        step_rows s;
        s.pairs             = pairs;
        s.first_pair        = by_pair.first.data;
        s.pair_index        = by_pair.index.data;
        s.inertial          = scratch.push_array<vec3>( w.body_count );
        s.turn              = scratch.push_array<quat>( w.body_count );
        s.inertia           = scratch.push_array<mat3>( w.body_count );
        s.weight            = 1 / ( h * h );
        s.smooth_weight     = 1 / ( smooth_step( h ) * smooth_step( h ) );
        s.smooth            = joints != nullptr ? joints->smooth : nullptr;
        s.tree              = joints != nullptr ? joints->trees.tree : nullptr;
        const uint32 *group = joints != nullptr ? joints->groups.group :
                                                  touching_groups( w, ends, pair_count, scratch );
        s.hit               = mark_hits( w, pairs, pair_count, group, o, h, scratch );
        s.forces = s.hit != nullptr ? scratch.push_array_zeroed<pair_force>( pair_count ) : nullptr;
        guess_poses( w, state, is_held, s, st, h );
        wide_sweep<F> wide = make_wide_sweep<F>(
          w, st, s, { swept_slots, order.index.count }, key, colours.colour,
          joints != nullptr ? joints->rows.by_body.first.data : nullptr, o.tuning, scratch
        );
        solve_bodies( w, state, s, st, wide, ends, pair_count, joints, group, o, scratch );
        set_velocities( w, state, st, joints, h );
        if( s.hit != nullptr && o.tuning.uneven_passes > 0 ) {
          even_velocities(
            w, s, st, pair_count, joints != nullptr ? &joints->rows.by_body : nullptr, o.tuning, h,
            scratch
          );
        }
        if( joints != nullptr ) {
          give_energy_back(
            w, o.tuning.energy_back, joints->groups, joints->smooth, state.bodies, scratch
          );
        }
        const fp64 *pushed = bounce_points( w, st, pairs, pair_count, o, h, scratch );
        for( uint32 i = 0; i < pair_count; ++i ) {
          const avbd_contact  &c      = pairs[i];
          avbd_contact_memory &memory = state.contacts.items[c.pair];
          contact_impulse     &gave   = cs.impulses[c.pair];
          contact_blow        &blow   = cs.blows[c.pair];
          store_contact( c, memory, st, o );
          store_impulse( c, memory, gave, blow, h );
          const usize room = geometric::manifold_point_room;
          for( uint32 k = 0; k < c.count; ++k ) {
            blow.given[k] +=
              pushed != nullptr ? pushed[usize( i ) * room + k] + c.push[k].lambda * h : 0;
            blow.given[k] += hits != nullptr ? hits[usize( c.pair ) * room + k] : 0;
          }
        }
        for( uint32 i = 0; i < with_joints.rows.count; ++i ) {
          avbd_joint &j = with_joints.rows.items[i];
          store_joint( w, j, st, state.joints[j.index], h );
        }
        leave_velocities( w, state, h );
        scratch.pop( scratch.pos() - mark );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
