#pragma once

// atan2: the angle of the point ( x, y ) from the positive x axis, -pi to pi.
//
// The same algorithm on every compiler and level, from + - * / alone, so it gives the same bits
// everywhere within an FMA family (the compiler may fuse a multiply and an add where the level
// has FMA), as libm's atan2 doesn't: MSVC's runtime switches to its own FMA code on CPUs that
// have it. Within 1-2 ulp of the C library.
//
// Method (Cephes, Stephen L. Moshier): atan of |t| = |y / x| is reduced to |t| <= 0.66 by
// atan( t ) = pi/2 - atan( 1 / t ) above tan( 3 pi / 8 ) and pi/4 + atan( ( t - 1 ) / ( t + 1 ) )
// above 0.66, then a rational function of t^2 gives it; pi/2 and pi/4 are added with the bits a
// double drops from them (more_bits) so the sum stays accurate. atan2 then adds pi or -pi for
// x < 0. Zeros, infinities and NaN go to std::atan2, for its signs and special cases.

namespace styx {
  namespace helpers {
    namespace atan2_helpers {
      const fp64 pi_2      = 1.57079632679489661923;      // pi / 2
      const fp64 pi_4      = 7.85398163397448309616e-1;   // pi / 4
      const fp64 tan_3pi_8 = 2.41421356237309504880;      // tan( 3 pi / 8 )
      const fp64 more_bits = 6.123233995736765886130e-17; // pi / 2 - double( pi / 2 )

      // atan( t ) for t >= 0 and finite.
      inline fp64 atan_positive( fp64 t ) {
        fp64 base  = 0;
        fp64 extra = 0;
        if( t > tan_3pi_8 ) {
          base  = pi_2;
          extra = more_bits;
          t     = -1 / t;
        } else if( t > 0.66 ) {
          base  = pi_4;
          extra = 0.5 * more_bits;
          t     = ( t - 1 ) / ( t + 1 );
        }
        const fp64 z = t * t;
        const fp64 p = ( ( ( -8.750608600031904122785e-1 * z - 1.615753718733365076637e1 ) * z -
                           7.500855792314704667340e1 ) *
                           z -
                         1.228866684490136173410e2 ) *
                         z -
                       6.485021904942025371773e1;
        const fp64 q =
          ( ( ( ( z + 2.485846490142306297962e1 ) * z + 1.650270098316988542046e2 ) * z +
              4.328810604912902668951e2 ) *
              z +
            4.853903996359136964868e2 ) *
            z +
          1.945506571482613964425e2;
        return base + ( t * ( z * p / q ) + t + extra );
      }
    } // namespace atan2_helpers
  } // namespace helpers

  inline fp64 atan2( fp64 y, fp64 x ) {
    if( !( std::fabs( x ) < HUGE_VAL && std::fabs( y ) < HUGE_VAL ) || x == 0 || y == 0 ) {
      return std::atan2( y, x ); // inf, NaN and zeros, with their signs
    }
    const fp64 a = helpers::atan2_helpers::atan_positive( std::fabs( y / x ) );
    // The first quadrant's angle a, turned into ( x, y )'s quadrant.
    const fp64 pi = 2 * helpers::atan2_helpers::pi_2;
    const fp64 mb = 2 * helpers::atan2_helpers::more_bits;
    fp64       r  = x > 0 ? a : ( pi - a ) + mb;
    return y < 0 ? -r : r;
  }
} // namespace styx
