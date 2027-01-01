#pragma once

#include "../../algo/disjoint_sets.h"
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

      // The groups without a hit that even_velocities takes are of at most so many bodies: a few
      // passes can't find the forces in a larger pile, which would then never come to rest. And in
      // them only what moves at least this fast, in m/s, so that what settles is left alone.
      constexpr uint32 calm_group = 16;
      constexpr fp64   calm_speed = 0.2;

      // How much a body speeds up or slows down in the step, with at most what its spin adds at its
      // bound: m/s^2. 0 for one slower than calm_speed.
      inline fp64 speed_change(
        const world &w, uint32 i, const step_rows &s, const avbd_start &st, fp64 h
      ) {
        const fp64 bound = w.bodies[i].bound;
        if( len( st.move[i].moved ) + len( st.move[i].turned ) * bound < calm_speed * h ) {
          return 0;
        }
        const vec3 moved  = st.move[i].moved - ( s.inertial[i] - st.position[i] );
        const vec3 turned = st.move[i].turned - s.free_turn[i];
        return ( len( moved + w.gravity * ( h * h ) ) + len( turned ) * bound ) / ( h * h );
      }

      // Has the forces noted in the groups without a hit too, those of up to calm_group bodies
      // where one changes its speed by about uneven_calm or more. Returns whether any are noted. 5
      // bytes per body from scratch.
      inline bool note_calm_groups(
        const world &w, const uint32 *solved, uint32 count, const uint32 *group, const step_rows &s,
        const avbd_start &st, fp64 uneven_calm, fp64 h, mem::arena_ref scratch
      ) {
        uint8  *moves = clear_marks( w, scratch );
        uint32 *size  = scratch.push_array<uint32>( w.body_count );
        for( uint32 q = 0; q < count; ++q ) {
          size[group[solved[q]]] = 0;
        }
        for( uint32 q = 0; q < count; ++q ) {
          ++size[group[solved[q]]];
        }
        bool any = s.hit != nullptr;
        for( uint32 q = 0; q < count; ++q ) {
          const uint32 i = solved[q];
          // half of it, as the body isn't done moving yet
          if( size[group[i]] <= calm_group && speed_change( w, i, s, st, h ) > 0.5 * uneven_calm ) {
            moves[group[i]] = 1;
            any             = true;
          }
        }
        for( uint32 q = 0; q < count; ++q ) {
          const uint32 i = solved[q];
          s.noted[i]     = s.noted[i] || moves[group[i]] ? 1 : 0;
        }
        return any;
      }

      // How far what body i's pairs pushed it with is from what moved it, in a second: m/s^2, a
      // turn counted at its bound. 0 once the iterations are done. Until then each turn of the body
      // changes the forces that the ones before went by.
      inline fp64 unexplained_push(
        const world &w, uint32 i, const step_rows &s, const avbd_start &st, fp64 h
      ) {
        const body &b = w.bodies[i];
        vec3        push( 0, 0, 0 ), twist( 0, 0, 0 );
        for( uint32 k = s.first_pair[i]; k < s.first_pair[i + 1]; ++k ) {
          const uint32 at   = s.pair_index[k];
          const int    side = s.ends[at].a == i ? 0 : 1;
          push              = push + s.forces[at].push[side];
          twist             = twist + s.forces[at].twist[side];
        }
        const vec3 moved  = st.move[i].moved - ( s.inertial[i] - st.position[i] );
        const vec3 turned = st.move[i].turned - s.free_turn[i];
        return len( moved / ( h * h ) + push * b.inverse_mass ) +
               len( turned / ( h * h ) + b.inverse_inertia * twist ) * b.bound;
      }

      // How far a body goes in the step, m, a turn counted at its bound: by itself, and as it did.
      struct body_travel {
        fp64 free, took;
      };
      inline body_travel travel_of(
        const world &w, uint32 i, const step_rows &s, const avbd_start &st
      ) {
        const fp64 bound = w.bodies[i].bound;
        return body_travel{
          len( s.inertial[i] - st.position[i] ) + len( s.free_turn[i] ) * bound,
          len( st.move[i].moved ) + len( st.move[i].turned ) * bound
        };
      }

      // Whether a body goes further than its own size in the step, and what its pairs pushed it
      // with is off by more than uneven_push from what moved it. The iterations can't follow it
      // then, as its contacts are taken as they were when the step began. One that carries others
      // never goes so far. In a long step its forces are off too, but a few passes can't find those
      // of a large pile, which would fall apart.
      inline bool is_lost(
        const world &w, uint32 i, const step_rows &s, const avbd_start &st, fp64 uneven_push, fp64 h
      ) {
        const body_travel d = travel_of( w, i, s, st );
        return std::fmax( d.free, d.took ) > w.bodies[i].bound &&
               unexplained_push( w, i, s, st, h ) > uneven_push;
      }

      // How many times lighter bodies are that a few passes can't make carry another: what rests on
      // such, without a hit, is left as its own stiffness held it.
      constexpr fp64 light_ratio = 4;

      // Per body, whether it is on a contact of two moving bodies whose sides were pushed so
      // unequally that the heavier one's speed is off by more than uneven_push over a second, or
      // uneven_calm in a group without a hit; null when none is. Without a hit it also has to
      // change its speed by at least as much as it is off, as the sides under a heavy body at rest
      // are uneven too, and far lighter ones mustn't carry it. In a hit also whether it is_lost: a
      // force that didn't move it would else be taken back out of its velocity, as for the others,
      // and leave one that it never had. 9 bytes per body from scratch.
      inline const uint8 *mark_uneven(
        const world &w, col::slice<const uint32> touched, const step_rows &s, const avbd_start &st,
        uint32 count, const avbd_tuning &t, fp64 h, mem::arena_ref scratch
      ) {
        uint8 *uneven = clear_marks( w, scratch );
        bool   any    = false;
        if( s.hit != nullptr ) {
          for( const uint32 i : touched ) {
            const bool moves = w.bodies[i].inverse_mass > 0 && s.hit[i];
            if( moves && is_lost( w, i, s, st, t.uneven_push, h ) ) {
              uneven[i] = 1;
              any       = true;
            }
          }
        }
        fp64 *carried = scratch.push_array<fp64>( w.body_count ); // by light ones, m/s^2
        for( const uint32 i : touched ) {
          carried[i] = 0;
        }
        for( uint32 i = 0; i < count; ++i ) {
          const algo::edge c  = s.ends[i];
          const fp64       ia = w.bodies[c.a].inverse_mass, ib = w.bodies[c.b].inverse_mass;
          if( ia == 0 || ib == 0 || !s.noted[c.a] ) {
            continue;
          }
          if( ia > light_ratio * ib ) {
            carried[c.b] += len( s.forces[i].push[0] ) * ib;
          } else if( ib > light_ratio * ia ) {
            carried[c.a] += len( s.forces[i].push[1] ) * ia;
          }
        }
        const fp64 gravity = len( w.gravity ) > 0 ? len( w.gravity ) : 10;
        for( uint32 i = 0; i < count; ++i ) {
          const algo::edge c  = s.ends[i];
          const fp64       ia = w.bodies[c.a].inverse_mass, ib = w.bodies[c.b].inverse_mass;
          if( ia == 0 || ib == 0 || !s.noted[c.a] ) {
            continue;
          }
          const uint32 heavy = ia < ib ? c.a : c.b;
          const fp64   off =
            len( s.forces[i].push[0] + s.forces[i].push[1] ) * w.bodies[heavy].inverse_mass;
          const bool is_hit = s.hit != nullptr && s.hit[c.a];
          const bool takes  = is_hit ?
                                off > t.uneven_push :
                                off > t.uneven_calm && carried[heavy] < t.carried_from * gravity &&
                                  speed_change( w, heavy, s, st, h ) > off;
          if( takes ) {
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

      // The impulses of a contact that still change: its points', their sum, the friction's, and
      // the couples that resist twisting about the normal and rolling about the tangents.
      struct held_contact {
        uint32 record; // where its shape is
        fp64   push[geometric::manifold_point_room];
        fp64   all, drag[2], turn[3];
      };

      // The axis of a contact's couple k, and the most of it per impulse along the normal, in m.
      inline const vec3 &couple_axis( const avbd_contact &c, int k ) {
        return k == 0 ? c.normal : c.tangent[k - 1];
      }
      inline fp64 couple_arm( const avbd_contact &c, int k ) {
        fp64 lever = 0;
        for( uint32 i = 0; i < c.count; ++i ) {
          lever +=
            k == 0 ? c.point[i].lever : c.rolling * std::fmin( c.point[i].lever, rolling_reach );
        }
        return c.friction * lever / c.count;
      }

      inline void turn_pair( body &a, body &b, const vec3 &axis, fp64 l ) {
        a.angular_velocity = a.angular_velocity + a.inverse_inertia * ( axis * l );
        b.angular_velocity = b.angular_velocity - b.inverse_inertia * ( axis * l );
      }

      // Makes a contact's forces equal and opposite and takes them to the velocities: a body that
      // starts afresh gets the whole of it, any other the difference to what it moved by. Between
      // two moving bodies the lighter one's force counts for more, by their masses, else only the
      // moving one's. Only what hold_contact can take back again is given, each part within its
      // bound. The iterations may leave a force that is far too large, and what of its turning
      // no row holds would stay in the body and fling it away.
      inline held_contact share_force(
        world &w, const avbd_contact &c, const pair_force &f, const uint8 *afresh, fp64 h
      ) {
        body      &a = w.bodies[c.a], &b = w.bodies[c.b];
        const fp64 to_a = a.inverse_mass / ( a.inverse_mass + b.inverse_mass );
        const bool both = a.inverse_mass > 0 && b.inverse_mass > 0;
        // on A, and the opposite on B; the sums hold the forces' negatives
        const vec3 push = both               ? f.push[0] * to_a - f.push[1] * ( 1 - to_a ) :
                          a.inverse_mass > 0 ? f.push[0] :
                                               -f.push[1];
        for( int side = 0; side < 2; ++side ) {
          if( !afresh[side == 0 ? c.a : c.b] ) {
            body &to            = side == 0 ? a : b;
            to.velocity         = to.velocity + f.push[side] * ( h * to.inverse_mass );
            to.angular_velocity = to.angular_velocity + to.inverse_inertia * ( f.twist[side] * h );
          }
        }
        held_contact out;
        out.all           = std::fmax( -dot( push, c.normal ) * h, 0.0 );
        const fp64 most   = c.friction * out.all;
        const fp64 along0 = -dot( push, c.tangent[0] ) * h, along1 = -dot( push, c.tangent[1] ) * h;
        out.drag[0] = std::fmin( std::fmax( along0, -most ), most );
        out.drag[1] = std::fmin( std::fmax( along1, -most ), most );
        fp64 lambda = 0;
        for( uint32 k = 0; k < c.count; ++k ) {
          lambda += c.point[k].push.lambda;
        }
        for( uint32 k = 0; k < c.count; ++k ) {
          out.push[k] = out.all * ( lambda < 0 ? c.point[k].push.lambda / lambda : 1.0 / c.count );
          push_pair( a, b, c.normal, c.point[k].turn[0], c.point[k].turn[1], out.push[k] );
        }
        for( int k = 0; k < 2; ++k ) {
          push_pair( a, b, c.tangent[k], c.slide[k][0], c.slide[k][1], out.drag[k] );
        }
        out.turn[0] = out.turn[1] = out.turn[2] = 0; // the passes find those
        return out;
      }

      // What a contact's impulses add up to: the push and the turning on A, and the turning on B,
      // whose push is the opposite; and how fast its gaps would let them close, by impulse.
      struct impulse_sum {
        vec3 push, on_a, on_b;
        fp64 gaps;
      };
      inline impulse_sum sum_of( const avbd_contact &c, const held_contact &g, fp64 h ) {
        impulse_sum out = { vec3( 0, 0, 0 ), vec3( 0, 0, 0 ), vec3( 0, 0, 0 ), 0 };
        for( uint32 k = 0; k < c.count; ++k ) {
          out.push = out.push + c.normal * g.push[k];
          out.on_a = out.on_a + c.point[k].turn[0] * g.push[k];
          out.on_b = out.on_b + c.point[k].turn[1] * g.push[k];
          out.gaps += g.push[k] * std::fmax( c.point[k].push.c0, 0.0 ) / h;
        }
        for( int k = 0; k < 2; ++k ) {
          out.push = out.push + c.tangent[k] * g.drag[k];
          out.on_a = out.on_a + c.slide[k][0] * g.drag[k];
          out.on_b = out.on_b + c.slide[k][1] * g.drag[k];
        }
        for( int k = 0; k < 3; ++k ) {
          out.on_a = out.on_a + couple_axis( c, k ) * g.turn[k];
          out.on_b = out.on_b - couple_axis( c, k ) * g.turn[k];
        }
        return out;
      }

      inline void scale_impulses( held_contact &g, uint32 points, fp64 by ) {
        for( uint32 k = 0; k < points; ++k ) {
          g.push[k] *= by;
        }
        g.all *= by;
        g.drag[0] *= by;
        g.drag[1] *= by;
        for( int k = 0; k < 3; ++k ) {
          g.turn[k] *= by;
        }
      }

      // Takes the impulses of bodies that touch, straight or through others, down together, to
      // where they leave the bodies the least energy. The iterations can leave forces that are many
      // times too large, two of them each against the other as well, and the passes over the
      // contacts would be far too few to take them back. Those that are right, or too small, stay.
      // 4 bytes per body and 144 per contact from scratch.
      inline void lower_groups(
        world &w, const avbd_contact *shape, held_contact *held, uint32 count, fp64 h,
        mem::arena_ref scratch
      ) {
        struct body_impulse {
          vec3   push, turn;
          fp64   work, give; // of the group whose first body this is
          uint32 body;
        };
        // the moving bodies on these contacts, in the order they are met
        body_impulse *on    = scratch.push_array<body_impulse>( 2 * count );
        uint32       *place = scratch.push_array<uint32>( w.body_count );
        uint32        met   = 0;
        for( uint32 i = 0; i < count; ++i ) {
          place[shape[i].a] = place[shape[i].b] = no_body;
        }
        for( uint32 i = 0; i < count; ++i ) {
          for( const uint32 of : { shape[i].a, shape[i].b } ) {
            if( place[of] == no_body && w.bodies[of].inverse_mass > 0 ) {
              place[of] = met;
              on[met++] = body_impulse{ vec3( 0, 0, 0 ), vec3( 0, 0, 0 ), 0, 0, of };
            }
          }
        }
        algo::disjoint_sets sets = algo::make_disjoint_sets( met, scratch );
        for( uint32 i = 0; i < count; ++i ) {
          const uint32 a = place[shape[i].a], b = place[shape[i].b];
          if( a != no_body && b != no_body ) {
            algo::join( sets, a, b );
          }
        }
        algo::flatten( sets );
        const uint32 *group = sets.root.data;
        for( uint32 i = 0; i < count; ++i ) {
          const uint32      a = place[shape[i].a], b = place[shape[i].b];
          const body       &ba = w.bodies[shape[i].a], &bb = w.bodies[shape[i].b];
          const impulse_sum p   = sum_of( shape[i], held[i], h );
          fp64             &all = on[group[a != no_body ? a : b]].work;
          all += p.gaps + dot( p.push, ba.velocity - bb.velocity ) +
                 dot( p.on_a, ba.angular_velocity ) + dot( p.on_b, bb.angular_velocity );
          if( a != no_body ) {
            on[a].push = on[a].push + p.push;
            on[a].turn = on[a].turn + p.on_a;
          }
          if( b != no_body ) {
            on[b].push = on[b].push - p.push;
            on[b].turn = on[b].turn + p.on_b;
          }
        }
        for( uint32 i = 0; i < met; ++i ) {
          const body &b = w.bodies[on[i].body];
          on[group[i]].give += dot( on[i].push, on[i].push ) * b.inverse_mass +
                               dot( on[i].turn, b.inverse_inertia * on[i].turn );
        }
        for( uint32 i = 0; i < met; ++i ) { // from here on, work is the share to take away
          body_impulse &o = on[i];
          if( group[i] == i ) {
            o.work = o.work > 0 && o.give > 0 ? std::fmin( o.work / o.give, 1.0 ) : 0;
          }
          body      &b       = w.bodies[o.body];
          const fp64 less    = on[group[i]].work;
          b.velocity         = b.velocity - o.push * ( less * b.inverse_mass );
          b.angular_velocity = b.angular_velocity - b.inverse_inertia * ( o.turn * less );
        }
        for( uint32 i = 0; i < count; ++i ) {
          const uint32 a = place[shape[i].a], b = place[shape[i].b];
          scale_impulses( held[i], shape[i].count, 1 - on[group[a != no_body ? a : b]].work );
        }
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
        for( int k = 0; k < 3; ++k ) {
          const fp64 bound = couple_arm( c, k ) * g.all;
          if( bound > 0 || g.turn[k] != 0 ) {
            const vec3 &axis = couple_axis( c, k );
            const fp64  give = dot( axis, ( a.inverse_inertia + b.inverse_inertia ) * axis );
            const fp64  spin = dot( axis, a.angular_velocity - b.angular_velocity );
            const fp64  held = std::fmin( std::fmax( g.turn[k] - spin / give, -bound ), bound );
            turn_pair( a, b, axis, held - g.turn[k] );
            g.turn[k] = held;
          }
        }
        for( uint32 k = 0; k < c.count; ++k ) {
          const vec3 &ja = c.point[k].turn[0], &jb = c.point[k].turn[1];
          const fp64  gap    = std::fmax( c.point[k].push.c0, 0.0 );
          const fp64  speed  = row_speed( a, b, c.normal, ja, jb ) + gap / h;
          const fp64  pushed = std::fmax( g.push[k] - effective_mass( a, b, ja, jb ) * speed, 0.0 );
          push_pair( a, b, c.normal, ja, jb, pushed - g.push[k] );
          g.all += pushed - g.push[k];
          g.push[k] = pushed;
        }
      }

      // A body's velocity and turning speed as the iterations left them.
      struct solved_speed {
        vec3 velocity, angular;
      };

      // Gives a body the velocity that the iterations gave it back where the passes left it more
      // than twice as fast as its move, and as it would go by itself. A few of them don't find the
      // forces on a stone or a limb that is pressed between a heavy body and the ground, say, and
      // would shoot it out.
      inline void hold_back(
        world &w, uint32 i, const solved_speed &solved, const step_rows &s, const avbd_start &st,
        fp64 h
      ) {
        constexpr fp64    slack = 2; // m/s
        body             &b     = w.bodies[i];
        const body_travel d     = travel_of( w, i, s, st );
        const fp64        now   = len( b.velocity ) + len( b.angular_velocity ) * b.bound;
        if( now > 2 * std::fmax( d.free, d.took ) / h + slack ) {
          b.velocity         = solved.velocity;
          b.angular_velocity = solved.angular;
        }
      }

      // Gives the bodies that mark_uneven finds their velocities anew: from where they would go by
      // themselves and each contact's shared force, then in uneven_passes passes over those
      // contacts. Joined bodies keep theirs and get the difference. by_joint is null in a world
      // without joints. contact: per pair, the world's contact. Returns whether any were. Takes 78
      // bytes per body, and 2.4 KB per such contact, from scratch.
      inline bool even_velocities(
        world &w, col::slice<const uint32> touched, const step_rows &s, const avbd_start &st,
        const moved_points &points, const avbd_contact_memory *memory, const uint32 *contact,
        uint32 count, const algo::key_groups *by_joint, const avbd_tuning &t, fp64 h,
        mem::arena_ref scratch
      ) {
        const uint8 *uneven = mark_uneven( w, touched, s, st, count, t, h, scratch );
        if( uneven == nullptr ) {
          return false;
        }
        uint8        *afresh = clear_marks( w, scratch );
        solved_speed *solved = scratch.push_array<solved_speed>( w.body_count );
        for( const uint32 i : touched ) {
          solved[i]         = solved_speed{ w.bodies[i].velocity, w.bodies[i].angular_velocity };
          const bool joined = by_joint != nullptr && by_joint->first[i] < by_joint->first[i + 1];
          if( uneven[i] && !joined ) {
            body &b            = w.bodies[i];
            b.velocity         = ( s.inertial[i] - st.position[i] ) / h;
            b.angular_velocity = s.free_turn[i] / h;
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
            c.point[k].push.lambda = memory[at].point[k].lambda_n;
          }
          held[q]        = share_force( w, c, s.forces[pair[q]], afresh, h );
          held[q].record = q;
        }
        lower_groups( w, shape, held, kept, h, scratch );
        // back and forth, so that a push gets through a row of bodies either way
        for( uint32 pass = 0; pass < t.uneven_passes; ++pass ) {
          for( uint32 i = 0; i < kept; ++i ) {
            held_contact &g = held[pass % 2 == 0 ? i : kept - 1 - i];
            hold_contact( w, shape[g.record], g, h );
          }
        }
        for( uint32 q = 0; q < kept; ++q ) {
          for( const uint32 i : { shape[q].a, shape[q].b } ) {
            if( w.bodies[i].inverse_mass > 0 ) {
              hold_back( w, i, solved[i], s, st, h );
            }
          }
        }
        return true;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
