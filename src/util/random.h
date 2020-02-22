
#pragma once
#include "../math.h"
namespace styx {
  namespace util {
    void seed_xor_shift_rand( unsigned long seed );
    fp64 frand();
    fp64 frand( fp64 lover, fp64 upper );
  } // namespace util
} // namespace styx
