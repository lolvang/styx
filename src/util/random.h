
#pragma once

namespace styx {
  namespace xor_shift {
    struct Rng32 {
      static constexpr uint32 MAX_XRAND = 0xFFFFFFFF;
      static constexpr fp64   FACTOR    = fp64( 1 ) / ( MAX_XRAND );

      uint32 state;

      Rng32( uint32 seed );
      void reseed( uint32 seed );
      fp64 frand();
      fp64 frand( fp64 lower, fp64 upper );
    };

    struct Rng64 {
      static constexpr uint64 MAX_XRAND = 0xFFFFFFFFFFFFFFFF;
      static constexpr fp64   FACTOR    = fp64( 1 ) / ( MAX_XRAND );

      uint64 state;

      Rng64( uint64 seed );
      void reseed( uint64 seed );
      fp64 frand();
      fp64 frand( fp64 lower, fp64 upper );
    };

  } // namespace xor_shift
} // namespace styx

#include "random.inl"
