#pragma once

#include "avbd_contact_helpers.inl"

// AVBD's primal pass for one body: the 6 x 6 system of its mass and the rows touching it, whose
// solution is the body's next move and turn. Most bodies go several at a time instead
// (avbd_wide_helpers.inl).

namespace styx {
  namespace physics {
    namespace helpers {
      struct vec6 {
        fp64 v[6];
      };

      struct mat6 {
        fp64 m[6][6];
      };

      // A symmetric positive definite a as L D L^T: L below its unit diagonal, and 1 / D.
      struct factor6 {
        fp64 l[6][6];
        fp64 inv[6];
      };

      inline factor6 factor6_of( const mat6 &a ) {
        factor6 f;
        fp64    ld[6][6]; // l d
        for( int i = 0; i < 6; ++i ) {
          for( int j = 0; j < i; ++j ) {
            fp64 s = a.m[i][j];
            for( int k = 0; k < j; ++k ) {
              s -= ld[i][k] * f.l[j][k];
            }
            ld[i][j]  = s;
            f.l[i][j] = s * f.inv[j];
          }
          fp64 s = a.m[i][i];
          for( int k = 0; k < i; ++k ) {
            s -= ld[i][k] * f.l[i][k];
          }
          f.inv[i] = 1 / s;
        }
        return f;
      }

      // a x = b with a factored.
      inline vec6 solve6( const factor6 &f, const vec6 &b ) {
        vec6 y;
        for( int i = 0; i < 6; ++i ) {
          fp64 s = b.v[i];
          for( int k = 0; k < i; ++k ) {
            s -= f.l[i][k] * y.v[k];
          }
          y.v[i] = s;
        }
        vec6 x;
        for( int i = 5; i >= 0; --i ) {
          fp64 s = y.v[i] * f.inv[i];
          for( int k = i + 1; k < 6; ++k ) {
            s -= f.l[k][i] * x.v[k];
          }
          x.v[i] = s;
        }
        return x;
      }

      // What two forces across each other are scaled by to stay within a bound together.
      inline fp64 held_share( fp64 f0, fp64 f1, fp64 bound ) {
        const fp64 l2 = f0 * f0 + f1 * f1;
        return l2 > bound * bound ? bound / std::sqrt( l2 ) : 1;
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
        // once.
        void add_points(
          const avbd_contact &c, int side, const pair_move &m, const avbd_tuning &t
        ) {
          const fp64 along = dot( c.normal, m.moved );
          fp64       k_all = 0, f_all = 0;
          vec3       lever( 0, 0, 0 ); // the sum of k ja
          for( uint32 i = 0; i < c.count; ++i ) {
            const avbd_line &l  = c.push[i];
            const vec3       ja = c.turn[i][side];
            const fp64       k  = l.penalty[side];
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
          const avbd_contact &c, int side, const pair_move &m, const avbd_tuning &t
        ) {
          const slide_values v    = slide_of( c, m, 1 - t.slip_left );
          const fp64         sign = side == 0 ? 1 : -1;
          const avbd_line   *l[5] = { &c.drag[0], &c.drag[1], &c.twist, &c.roll[0], &c.roll[1] };
          const fp64         x[5] = { v.drag[0], v.drag[1], v.twist, v.roll[0], v.roll[1] };
          fp64               k[5], f[5];
          for( int i = 0; i < 5; ++i ) {
            k[i] = l[i]->penalty[side];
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
      };

      // What the solve reads of the step: its pairs, and per body which of them touch it, its
      // predicted pose, its inertia in the world, and the mass term's 1 / step^2.
      struct step_rows {
        avbd_contact *pairs;
        const uint32 *first_pair, *pair_index;
        vec3         *inertial;
        quat         *turn;
        mat3         *inertia;
        fp64          weight;
      };

      // A body's whole sum: its mass term and the pairs touching it.
      inline body_sum touched_sum(
        const body &b, uint32 i, const step_rows &s, const avbd_start &st, const avbd_tuning &t
      ) {
        const fp64  mh = s.weight / b.inverse_mass, ih2 = s.weight;
        const mat3 &inertia = s.inertia[i];
        body_sum    sum;
        for( uint32 q = 0; q < 3; ++q ) {
          sum.ll[q] = vec3( q == 0 ? mh : 0, q == 1 ? mh : 0, q == 2 ? mh : 0 );
          sum.al[q] = vec3( 0, 0, 0 );
          sum.aa[q] = vec3( inertia( q, 0 ), inertia( q, 1 ), inertia( q, 2 ) ) * ih2;
        }
        sum.push  = ( b.position - s.inertial[i] ) * mh;
        sum.twist = inertia * rotation_delta( b.rotation, s.turn[i] ) * ih2;
        for( uint32 k = s.first_pair[i]; k < s.first_pair[i + 1]; ++k ) {
          const avbd_contact &c    = s.pairs[s.pair_index[k]];
          const int           side = c.a == i ? 0 : 1;
          const pair_move     m    = move_of( st, c );
          sum.add_points( c, side, m, t );
          if( grips( c ) ) {
            sum.add_slide( c, side, m, t );
          }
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
