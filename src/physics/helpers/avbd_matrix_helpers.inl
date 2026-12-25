#pragma once

#include "../world.h"

// The 6 x 6 systems of AVBD: a body's move and turn, by its position's x, y and z and its rotation
// vector's.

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

      // a x = b for each column of b (a symmetric positive definite, lower triangle read)
      inline mat6 solve6_columns( const factor6 &f, const mat6 &b ) {
        mat6 out;
        for( int c = 0; c < 6; ++c ) {
          vec6 col;
          for( int r = 0; r < 6; ++r ) {
            col.v[r] = b.m[r][c];
          }
          const vec6 x = solve6( f, col );
          for( int r = 0; r < 6; ++r ) {
            out.m[r][c] = x.v[r];
          }
        }
        return out;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
