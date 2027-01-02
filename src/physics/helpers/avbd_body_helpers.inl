#pragma once

#include "../../algo/algo.h"
#include "avbd_contact_helpers.inl"
#include "avbd_matrix_helpers.inl"

// AVBD's primal pass for one body: the 6 x 6 system of its mass and the rows touching it, whose
// solution is the body's next move and turn. Most bodies go several at a time instead
// (avbd_wide_helpers.inl).

namespace styx {
  namespace physics {
    namespace helpers {
      // What two forces across each other are scaled by to stay within a bound together.
      inline fp64 held_share( fp64 f0, fp64 f1, fp64 bound ) {
        const fp64 l2 = f0 * f0 + f1 * f1;
        return l2 > bound * bound ? bound / std::sqrt( l2 ) : 1;
      }

      // What the body on `side` of a line takes as its stiffness: its own, or within a joint tree
      // one for both bodies, so that the tree's forces are one energy's gradient.
      inline fp64 stiffness_at( const avbd_line &l, int side, bool within ) {
        return within ? std::sqrt( l.penalty[0] * l.penalty[1] ) : l.penalty[side];
      }

      // A body's matrix and right-hand side being summed: the lower triangle in 3 x 3 blocks by
      // rows (moves, turns by moves, turns), then the two halves of the right-hand side.
      struct body_sum {
        vec3 ll[3], al[3], aa[3];
        vec3 push, twist;

        // a row's angular part, with Jacobian ja, stiffness k and force f
        void add_turn( const vec3 &ja, fp64 k, fp64 f ) {
          const vec3 kja = ja * k;
          twist          = twist + ja * f;
          aa[0]          = aa[0] + kja * ja.x;
          aa[1]          = aa[1] + kja * ja.y;
          aa[2]          = aa[2] + kja * ja.z;
        }
        // A pair's points on one side of it: they share the normal, so the linear parts are added
        // once. `within` when both bodies are in one joint tree.
        void add_points(
          const avbd_contact &c, int side, bool within, const pair_move &m, const avbd_tuning &t
        ) {
          const fp64 along = dot( c.normal, m.moved );
          fp64       k_all = 0, f_all = 0;
          vec3       lever( 0, 0, 0 ); // the sum of k ja
          for( uint32 i = 0; i < c.count; ++i ) {
            const avbd_line &l  = c.point[i].push;
            const vec3       ja = c.point[i].turn[side];
            const fp64       k  = stiffness_at( l, side, within );
            const fp64       f =
              std::fmin( k * gap_of( c, i, m, along, t.overlap_left ) + l.lambda, 0.0 );
            add_turn( ja, k, f );
            lever = lever + ja * k;
            k_all += k;
            f_all += f;
          }
          add_shared( side == 0 ? c.normal : -c.normal, lever, k_all, f_all );
        }
        // The linear part of rows with one linear Jacobian jl: their summed k, force and k ja.
        void add_shared( const vec3 &jl, const vec3 &kja, fp64 k, fp64 f ) {
          const vec3 kjl = jl * k;
          push           = push + jl * f;
          ll[0]          = ll[0] + kjl * jl.x;
          ll[1]          = ll[1] + kjl * jl.y;
          ll[2]          = ll[2] + kjl * jl.z;
          al[0]          = al[0] + jl * kja.x;
          al[1]          = al[1] + jl * kja.y;
          al[2]          = al[2] + jl * kja.z;
        }
        // A pair's friction and rolling resistance.
        void add_slide(
          const avbd_contact &c, int side, bool within, const pair_move &m, const avbd_tuning &t
        ) {
          const slide_values v    = slide_of( c, m, 1 - t.slip_left );
          const fp64         sign = side == 0 ? 1 : -1;
          const avbd_line   *l[5] = { &c.drag[0], &c.drag[1], &c.twist, &c.roll[0], &c.roll[1] };
          const fp64         x[5] = { v.drag[0], v.drag[1], v.twist, v.roll[0], v.roll[1] };
          fp64               k[5], f[5];
          for( int i = 0; i < 5; ++i ) {
            k[i] = stiffness_at( *l[i], side, within );
            f[i] = k[i] * x[i] + l[i]->lambda;
          }
          const fp64 drag = held_share( f[0], f[1], c.bound_t );
          f[2]            = std::fmin( std::fmax( f[2], -c.bound_w ), c.bound_w );
          for( int i = 0; i < 2; ++i ) {
            const vec3 ja = c.slide[i][side];
            add_turn( ja, k[i], f[i] * drag );
            add_shared( c.tangent[i] * sign, ja * k[i], k[i], f[i] * drag );
          }
          add_turn( c.normal * sign, k[2], f[2] );
          if( c.bound_r > 0 ) {
            const fp64 roll = held_share( f[3], f[4], c.bound_r );
            add_turn( c.tangent[0] * sign, k[3], f[3] * roll );
            add_turn( c.tangent[1] * sign, k[4], f[4] * roll );
          }
        }
        // The three lines that hold a joint's anchors at once, for the arm r, stiffnesses k along
        // x, y and z, and the force f on this body: with Jacobians e_i and r x e_i both sums have
        // short closed forms. The last three terms stand in for the rows' second derivatives in the
        // rotation, on the diagonal alone (the paper's Eq. 17): the column norms of each row's
        // Hessian times its force.
        void add_pins( const vec3 &r, const vec3 &k, const vec3 &f ) {
          push          = push + f;
          twist         = twist + cross( r, f );
          const vec3 rr = r * r, q = rr * 0.25;
          const fp64 fx = std::fabs( f.x ), fy = std::fabs( f.y ), fz = std::fabs( f.z );
          const fp64 hx = std::sqrt( q.y + q.z ) * fx + std::sqrt( q.x + rr.y ) * fy +
                          std::sqrt( q.x + rr.z ) * fz;
          const fp64 hy = std::sqrt( q.y + rr.x ) * fx + std::sqrt( q.x + q.z ) * fy +
                          std::sqrt( q.y + rr.z ) * fz;
          const fp64 hz = std::sqrt( q.z + rr.x ) * fx + std::sqrt( q.z + rr.y ) * fy +
                          std::sqrt( q.x + q.y ) * fz;
          const vec3 kx = vec3( 0, r.z, -r.y ) * k.x; // k_x ( r x e_x ), and so on
          const vec3 ky = vec3( -r.z, 0, r.x ) * k.y;
          const vec3 kz = vec3( r.y, -r.x, 0 ) * k.z;
          ll[0]         = ll[0] + vec3( k.x, 0, 0 );
          ll[1]         = ll[1] + vec3( 0, k.y, 0 );
          ll[2]         = ll[2] + vec3( 0, 0, k.z );
          al[0]         = al[0] + vec3( 0, ky.x, kz.x );
          al[1]         = al[1] + vec3( kx.y, 0, kz.y );
          al[2]         = al[2] + vec3( kx.z, ky.z, 0 );
          aa[0]         = aa[0] + vec3( k.y * rr.z + k.z * rr.y + hx, 0, 0 );
          aa[1]         = aa[1] + vec3( -kz.x * r.x, k.x * rr.z + k.z * rr.x + hy, 0 );
          aa[2]         = aa[2] + vec3( ky.x * r.x, kx.z * r.z, k.x * rr.y + k.y * rr.x + hz );
        }
      };

      // What a pair pushed each of its bodies with at the body's last move, A first, and turned it
      // with about its centre. As in a body_sum both are the negatives of what the body felt.
      struct pair_force {
        vec3 push[2], twist[2];
      };

      // The step's pairs: the contacts with a body to move.
      struct step_pairs {
        uint32            count;
        const algo::edge *ends;    // per pair, its bodies
        const uint32     *contact; // the world's
        const uint8      *points;  // how many
        algo::key_groups  by_body; // those of each moving body
      };

      // The order that the bodies are solved in. Those in joint trees go before the others, tree by
      // tree.
      struct body_order {
        const uint8             *held;      // per body, whether something touches or joins it
        const uint8             *on_static; // and whether something static does
        const uint32            *group; // named by its first body: those that touch or are joined
        const uint32            *colour;
        const uint32            *key;    // what those outside the trees are sorted by
        col::slice<const uint32> solved; // the held ones that move: all that the sweeps go over
        col::slice<const uint32> swept;  // those of them outside the trees, sorted
      };

      // What the solve reads of the step: its pairs, and per body which of them touch it, its
      // predicted pose, its inertia in the world (only where something holds it), and the mass
      // term's 1 / step^2. With joints, also which bodies step by BDF2, whose step is shorter
      // there, and each one's joint tree.
      struct step_rows {
        step_pairs pairs;
        // the records, of the pairs with a body that isn't solved in lanes, and each pair's place
        // among them
        avbd_contact *records;
        const uint32 *record;
        vec3         *inertial;
        quat         *turn;
        vec3         *free_turn; // from the start to there, as body_move::turned
        mat3         *inertia;
        fp64          weight, smooth_weight;
        const uint8  *smooth;      // null without joints, and so is tree
        const uint32 *tree;        // no_tree for a body in none
        const uint32 *first_joint; // per body the first of its joints, null without any
        const uint8  *hit;         // the bodies of groups with a hit, null without any
        uint8        *noted;       // the bodies whose forces are noted; null when none are to be
        pair_force   *forces; // per pair, noted as those bodies move; null while there are none
      };

      // Whether a body's turn is solved for as the vector from the step's start that its contacts
      // read: when it has no joints, which read the poses. The mass term then goes by the inertia
      // at the start, and what the contacts take is taken from the energy that the body has.
      // Measured from the predicted pose instead, the two differ for a long body that turns far in
      // a step, and a hit gave a plank up to 100 times its energy.
      inline bool turns_alone( const step_rows &s, uint32 i ) {
        return s.first_joint == nullptr || s.first_joint[i] == s.first_joint[i + 1];
      }

      constexpr uint32 no_tree   = 0xFFFFFFFFu;
      constexpr uint32 no_record = 0xFFFFFFFFu;

      inline avbd_contact &record_of( const step_rows &s, uint32 pair ) {
        return s.records[s.record[pair]];
      }

      inline fp64 weight_of( const step_rows &s, uint32 i ) {
        return s.smooth != nullptr && s.smooth[i] ? s.smooth_weight : s.weight;
      }

      // Whether two bodies are in one joint tree.
      inline bool in_one_tree( const step_rows &s, uint32 a, uint32 b ) {
        return s.tree != nullptr && s.tree[a] != no_tree && s.tree[a] == s.tree[b];
      }

      // Adds what a pair puts on its body on `side`.
      inline void add_pair(
        body_sum &sum, const avbd_contact &c, int side, const step_rows &s, const avbd_start &st,
        const avbd_tuning &t
      ) {
        const bool      within = in_one_tree( s, c.a, c.b );
        const pair_move m      = move_of( st, c );
        sum.add_points( c, side, within, m, t );
        if( grips( c ) ) {
          sum.add_slide( c, side, within, m, t );
        }
      }

      inline body_sum empty_sum() {
        const vec3 none( 0, 0, 0 );
        body_sum   sum;
        for( uint32 q = 0; q < 3; ++q ) {
          sum.ll[q] = sum.al[q] = sum.aa[q] = none;
        }
        sum.push = sum.twist = none;
        return sum;
      }

      // A body's sum without its joints: its mass term and the pairs touching it.
      inline body_sum touched_sum(
        const body &b, uint32 i, const step_rows &s, const avbd_start &st, const avbd_tuning &t
      ) {
        const fp64  ih2 = weight_of( s, i ), mh = ih2 / b.inverse_mass;
        const mat3 &inertia = s.inertia[i];
        body_sum    sum;
        for( uint32 q = 0; q < 3; ++q ) {
          sum.ll[q] = vec3( q == 0 ? mh : 0, q == 1 ? mh : 0, q == 2 ? mh : 0 );
          sum.al[q] = vec3( 0, 0, 0 );
          sum.aa[q] = vec3( inertia( q, 0 ), inertia( q, 1 ), inertia( q, 2 ) ) * ih2;
        }
        sum.push       = ( b.position - s.inertial[i] ) * mh;
        const vec3 off = turns_alone( s, i ) ? st.move[i].turned - s.free_turn[i] :
                                               rotation_delta( b.rotation, s.turn[i] );
        sum.twist      = inertia * off * ih2;
        for( uint32 k = s.pairs.by_body.first[i]; k < s.pairs.by_body.first[i + 1]; ++k ) {
          const avbd_contact &c = record_of( s, s.pairs.by_body.index[k] );
          add_pair( sum, c, c.a == i ? 0 : 1, s, st, t );
        }
        return sum;
      }

      // The matrix of a sum, its lower triangle, and its right-hand side.
      inline mat6 matrix_of( const body_sum &sum ) {
        mat6 out;
        for( int q = 0; q < 3; ++q ) {
          const vec3 *blocks[2] = { sum.ll, sum.al };
          for( int half = 0; half < 2; ++half ) {
            out.m[3 * half + q][0] = blocks[half][q].x;
            out.m[3 * half + q][1] = blocks[half][q].y;
            out.m[3 * half + q][2] = blocks[half][q].z;
          }
          out.m[3 + q][3] = sum.aa[q].x;
          out.m[3 + q][4] = sum.aa[q].y;
          out.m[3 + q][5] = sum.aa[q].z;
        }
        return out;
      }

      inline vec6 side_of( const body_sum &sum ) {
        return vec6{
          { sum.push.x, sum.push.y, sum.push.z, sum.twist.x, sum.twist.y, sum.twist.z }
        };
      }

      // How far a solved system moves its body (6 numbers: the move and the turn), the turn counted
      // at the body's bound, m.
      inline fp64 reach_of( const vec6 &dx, const body &b ) {
        return len( vec3( dx.v[0], dx.v[1], dx.v[2] ) ) +
               len( vec3( dx.v[3], dx.v[4], dx.v[5] ) ) * b.bound;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
