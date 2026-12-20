
#pragma once
#include "../types/types.h"

namespace styx {
  namespace xor_shift {
    struct Rng32 {
      static constexpr uint32 MAX_XRAND = 0xFFFFFFFF;
      static constexpr fp64   FACTOR    = fp64( 1 ) / fp64( MAX_XRAND );

      uint32 state;

      explicit Rng32( uint32 seed );
      void reseed( uint32 seed );
      fp32 frand();
      fp64 drand();
      fp32 frand( fp32 lower, fp32 upper );
      fp64 drand( fp64 lower, fp64 upper );
    };

    struct Rng64 {
      static constexpr uint64 MAX_XRAND = 0xFFFFFFFFFFFFFFFF;
      static constexpr fp64   FACTOR    = fp64( 1 ) / fp64( MAX_XRAND );

      uint64 state;

      explicit Rng64( uint64 seed );
      void reseed( uint64 seed );
      fp32 frand();
      fp64 drand();
      fp32 frand( fp32 lower, fp32 upper );
      fp64 drand( fp64 lower, fp64 upper );
    };

  } // namespace xor_shift
} // namespace styx

#include "random.inl"
