#pragma once

#include "avbd_memory_helpers.inl"
#include "avbd_overlap_helpers.inl"
#include "avbd_wide_helpers.inl"

// The AVBD step: one implicit Euler step, minimised one body at a time. Each body takes a Newton
// step on its 6 x 6 system, where its mass pulls it to where it would go by itself, and every row
// touching it pushes with its stiffness and the force found so far. After each sweep over the
// bodies the rows' forces and stiffnesses are updated. Bodies are coloured so that no two of one
// colour touch, and swept colour by colour.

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

      // The start, ramps and caps of every pair's stiffnesses, the carried ones held between start
      // and cap. A body's stiffness is shared out over those it touches, by their weights.
      inline void set_stiffnesses(
        const world &w, avbd_contact *pairs, const algo::edge *ends, uint32 count,
        const algo::key_groups &by_body, const avbd_options &o, fp64 h, mem::arena_ref scratch
      ) {
        fp64 *weights = scratch.push_array<fp64>( w.body_count );
        for( uint32 i = 0; i < w.body_count; ++i ) {
          weights[i] = 0;
          for( uint32 k = by_body.first[i]; k < by_body.first[i + 1]; ++k ) {
            const algo::edge e = ends[by_body.index[k]];
            weights[i] += neighbour_weight( w.bodies[i], w.bodies[e.a == i ? e.b : e.a] );
          }
        }
        for( uint32 i = 0; i < count; ++i ) {
          avbd_contact &c     = pairs[i];
          const uint32  at[2] = { c.a, c.b };
          const body   &ba = w.bodies[c.a], &bb = w.bodies[c.b];
          const bool    hit      = hits( c, o.tuning.impact_speed, h );
          fp64          share[2] = { 1, 1 }; // a body that can't move takes the other's stiffness
          for( int side = 0; side < 2; ++side ) {
            const uint32 touching = by_body.first[at[side] + 1] - by_body.first[at[side]];
            if( touching > 0 ) {
              share[side] = hit ? 1 / fp64( touching ) :
                                  neighbour_weight( side == 0 ? ba : bb, side == 0 ? bb : ba ) /
                                    weights[at[side]];
            }
          }
          set_pair_stiffness( c, ba, bb, o, h, share );
        }
      }

      // Greedy colours in index order, so that no two bodies of one colour below last_colour touch.
      struct body_colours {
        uint32 *colour; // per body; above last_colour for one that can't move
        uint32  count;
      };

      inline body_colours colour_bodies(
        const world &w, const algo::edge *ends, const algo::key_groups &by_body,
        mem::arena_ref scratch
      ) {
        body_colours out;
        out.colour = scratch.push_array<uint32>( w.body_count );
        out.count  = 0;
        for( uint32 i = 0; i < w.body_count; ++i ) {
          out.colour[i] = last_colour + 1;
          if( w.bodies[i].inverse_mass == 0 ) {
            continue;
          }
          uint64 used = 0;
          for( uint32 k = by_body.first[i]; k < by_body.first[i + 1]; ++k ) {
            const algo::edge e     = ends[by_body.index[k]];
            const uint32     other = e.a == i ? e.b : e.a;
            if( other < i && out.colour[other] <= last_colour ) {
              used |= uint64( 1 ) << out.colour[other];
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

      // Sets each body's target, where it would go by itself, and moves it to a first guess: there
      // too, but with as much of gravity as it felt last step (VBD's adaptive guess), so one at
      // rest starts where it stands.
      inline void guess_poses(
        world &w, avbd_state &state, const algo::key_groups &by_body, const step_rows &s,
        avbd_start &st, fp64 h
      ) {
        const fp64 g2 = dot( w.gravity, w.gravity );
        for( uint32 i = 0; i < w.body_count; ++i ) {
          body &b = w.bodies[i];
          if( b.inverse_mass == 0 ) {
            continue;
          }
          const mat3 r    = mat3( b.rotation );
          s.inertia[i]    = r * b.inertia_local * transpose( r );
          s.inertial[i]   = b.position + b.velocity * h + w.gravity * ( h * h );
          const vec3 spin = b.gyroscopic ? gyroscopic_step( b, h ) : b.angular_velocity;
          s.turn[i]       = rotation_step( b.rotation, spin, h );
          const vec3 acc  = ( b.velocity - state.bodies[i].previous_velocity ) / h;
          fp64       felt = g2 > 0 ? dot( acc, w.gravity ) / g2 : 0;
          felt            = std::isfinite( felt ) ? std::fmin( std::fmax( felt, 0.0 ), 1.0 ) : 0;
          state.bodies[i].previous_velocity = b.velocity;
          b.rotation                        = s.turn[i];
          if( by_body.first[i + 1] > by_body.first[i] ) {
            b.position = b.position + b.velocity * h + w.gravity * ( felt * h * h );
          } else {
            b.position = s.inertial[i]; // touches nothing, so it is there already
          }
          st.moved[i]  = b.position - st.position[i];
          st.turned[i] = rotation_delta( b.rotation, st.rotation[i] );
        }
      }

      // One Newton step for a body on its own.
      inline void sweep_single(
        world &w, uint32 i, const step_rows &s, avbd_start &st, const wide_stop &stop,
        const avbd_tuning &t
      ) {
        body          &b   = w.bodies[i];
        const body_sum sum = touched_sum( b, i, s, st, t );
        const vec6     dx  = solve6( factor6_of( matrix_of( sum ) ), side_of( sum ) );
        if( stop.enabled && reach_of( dx, b ) >= stop.at ) {
          stop.stirred[stop.group[i]] = 1;
        }
        b.position   = b.position - vec3( dx.v[0], dx.v[1], dx.v[2] );
        b.rotation   = rotation_step( b.rotation, -vec3( dx.v[3], dx.v[4], dx.v[5] ), 1 );
        st.moved[i]  = b.position - st.position[i];
        st.turned[i] = rotation_delta( b.rotation, st.rotation[i] );
      }

      // The iterations: each goes through the bodies colour by colour, then updates the pairs.
      template <class F>
      inline void solve_bodies(
        world &w, const step_rows &s, avbd_start &st, wide_sweep<F> &wide, const algo::edge *ends,
        uint32 pair_count, const avbd_options &o, mem::arena_ref scratch
      ) {
        uint8 *done    = scratch.push_array<uint8>( w.body_count );
        uint8 *stirred = scratch.push_array_zeroed<uint8>( w.body_count );
        for( uint32 i = 0; i < w.body_count; ++i ) {
          done[i] = w.bodies[i].inverse_mass == 0 ? 1 : 0;
        }
        const bool      stops = o.stop_at > 0;
        const wide_stop stop =
          { stops, o.stop_at, stops ? touching_groups( w, ends, pair_count, scratch ) : nullptr,
            done, stirred };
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
        for( uint32 it = 0; it < o.iterations; ++it ) {
          for( uint32 r = 0; r < wide.run_count; ++r ) {
            const wide_run &run = wide.runs[r];
            sweep_groups( wide, run.group, run.group_end, stop );
            for( uint32 q = run.single; q < run.single_end; ++q ) {
              if( !done[wide.single[q]] ) {
                sweep_single( w, wide.single[q], s, st, stop, o.tuning );
              }
            }
          }
          update_groups( wide, done, o );
          for( uint32 q = 0; q < alone_count; ++q ) {
            if( !done[ends[alone[q]].a] || !done[ends[alone[q]].b] ) {
              update_contact( s.pairs[alone[q]], st, o );
            }
          }
          if( !stops ) {
            continue;
          }
          // never after the first iteration, which starts from a guess
          bool any = it == 0;
          for( uint32 i = 0; i < w.body_count; ++i ) {
            if( it > 0 && !stirred[stop.group[i]] ) {
              done[i] = 1;
            }
            any = any || !done[i];
          }
          if( !any ) {
            break;
          }
          for( uint32 i = 0; i < w.body_count; ++i ) {
            stirred[i] = 0;
          }
        }
        store_groups( wide, w, st );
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
              if( c.approach[k] <= -o.restitution_threshold && c.push[k].lambda < 0 ) {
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
        carry_memory( w, state, o, h );
        contact_points *points = scratch.push_array<contact_points>( cs.count );
        for( uint32 i = 0; i < cs.count; ++i ) {
          for( uint32 k = 0; k < cs.items[i].m.count; ++k ) {
            points[i].p[k] = cs.items[i].m.points[k];
          }
        }
        push_overlaps_apart( w, points, state.contacts.items, o, h, scratch );
        update_inertia( w );
        avbd_start st;
        st.position = scratch.push_array<vec3>( w.body_count );
        st.rotation = scratch.push_array<quat>( w.body_count );
        st.moved    = scratch.push_array<vec3>( w.body_count );
        st.turned   = scratch.push_array<vec3>( w.body_count );
        for( uint32 i = 0; i < w.body_count; ++i ) {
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
          const contact_pair &c = cs.items[i];
          if(
            c.m.count > 0 && ( w.bodies[c.a].inverse_mass > 0 || w.bodies[c.b].inverse_mass > 0 )
          ) {
            ends[pair_count] = algo::edge{ c.a, c.b };
            set_contact( pairs[pair_count++], w, c, points[i], state.contacts.items[i], i, o );
          }
        }
        const algo::key_groups by_body = touching_of( w, ends, pair_count, scratch );
        set_stiffnesses( w, pairs, ends, pair_count, by_body, o, h, scratch );
        // The order: bodies on a static one last, as the ground should have the last word, then by
        // colour, then by index. One that touches nothing is left out.
        const body_colours colours   = colour_bodies( w, ends, by_body, scratch );
        uint8             *on_static = scratch.push_array_zeroed<uint8>( w.body_count );
        for( uint32 i = 0; i < pair_count; ++i ) {
          on_static[ends[i].a] |= w.bodies[ends[i].b].inverse_mass == 0 ? 1 : 0;
          on_static[ends[i].b] |= w.bodies[ends[i].a].inverse_mass == 0 ? 1 : 0;
        }
        uint32 *key = scratch.push_array<uint32>( w.body_count );
        for( uint32 i = 0; i < w.body_count; ++i ) {
          key[i] = by_body.first[i + 1] > by_body.first[i] ?
                     on_static[i] * colours.count + colours.colour[i] :
                     algo::no_group;
        }
        const algo::key_groups order =
          algo::group_by_key( { key, w.body_count }, 2 * colours.count, scratch );
        step_rows s;
        s.pairs      = pairs;
        s.first_pair = by_body.first.data;
        s.pair_index = by_body.index.data;
        s.inertial   = scratch.push_array<vec3>( w.body_count );
        s.turn       = scratch.push_array<quat>( w.body_count );
        s.inertia    = scratch.push_array<mat3>( w.body_count );
        s.weight     = 1 / ( h * h );
        guess_poses( w, state, by_body, s, st, h );
        wide_sweep<F> wide = make_wide_sweep<F>(
          w, st, s, { order.index.data, order.index.count }, key, colours.colour, o.tuning, scratch
        );
        solve_bodies( w, s, st, wide, ends, pair_count, o, scratch );
        for( uint32 i = 0; i < w.body_count; ++i ) {
          body &b = w.bodies[i];
          if( b.inverse_mass > 0 ) {
            b.velocity         = st.moved[i] / h;
            b.angular_velocity = st.turned[i] / h;
          }
        }
        const fp64 *pushed = bounce_points( w, st, pairs, pair_count, o, h, scratch );
        for( uint32 i = 0; i < pair_count; ++i ) {
          const avbd_contact  &c      = pairs[i];
          avbd_contact_memory &memory = state.contacts.items[c.pair];
          contact_impulse     &gave   = cs.items[c.pair].impulse;
          store_contact( c, memory, st, o );
          store_impulse( c, memory, gave, h );
          for( uint32 k = 0; k < c.count && pushed != nullptr; ++k ) {
            gave.given[k] +=
              pushed[usize( i ) * geometric::manifold_point_room + k] + c.push[k].lambda * h;
          }
        }
        scratch.pop( scratch.pos() - mark );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
