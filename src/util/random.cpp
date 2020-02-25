
#include "../styx.h"

#include "random.h"

namespace styx {
  namespace util {
    static unsigned long srndy     = 87473032;
    const unsigned long  MAX_XRAND = 0xFFFFFFFE;
    void                 seed_xor_shift_rand( unsigned long seed ) { srndy = seed; }

    unsigned long xor_shift_rand() {
      srndy ^= srndy << 3;
      srndy ^= srndy >> 13;
      srndy ^= srndy << 7;
      return srndy - 1;
    }

    fp64 frand() {
      static const fp64 factor = fp64( 1 ) / ( MAX_XRAND + 1 );
      return factor * xor_shift_rand();
    }

    fp64 frand( fp64 lower, fp64 upper ) {
      fp64 range = upper - lower;
      return range * frand() + lower;
    }
  } // namespace util
} // namespace styx
