#pragma once
#include "../helpers/bits.inl"
#include "../types/types.h"

namespace styx {
  // Random number generators, made to be fast and good enough for tests, simulations and games;
  // not for cryptography. Two families with the same interface:
  //
  //   xor_shift::Rng32   4 bytes of state, period 2^32 - 1
  //   xor_shift::Rng64   8 bytes,          period 2^64 - 1
  //   split_mix::Rng32   8 bytes,          period 2^64
  //   split_mix::Rng64   8 bytes,          period 2^64
  //
  // The seed picks the start; any seed will do, 0 too, and seeds next to each other (1, 2, 3)
  // give unrelated numbers.
  //
  //   next()                 the next 32 or 64 random bits
  //   frand(), drand()       a number in [0, 1), in steps of 2^-24 (frand) and of 2^-53, or 2^-32
  //                          from an Rng32 (drand)
  //   frand( lower, upper )  the same between lower and upper; rounding may give upper itself
  //
  // Which one: split_mix is as fast or faster wherever the compiler can work on several numbers at
  // once, since its state only counts. xor_shift::Rng32 is the smallest, but never repeats a
  // number within its period, which 32 random bits would do now and then, and the lowest bits of
  // xor_shift's next() are weaker than the others (linear in the state; frand and drand are led by
  // the high ones).

  namespace split_mix {
    // The high half of Rng64's numbers.
    struct Rng32 {
      uint64 state;

      explicit Rng32( uint32 seed );
      void   reseed( uint32 seed );
      uint32 next();
      fp32   frand();
      fp64   drand();
      fp32   frand( fp32 lower, fp32 upper );
      fp64   drand( fp64 lower, fp64 upper );
    };

    // splitmix64: the state counts in steps of an odd constant, so it passes every value once, and
    // each number is the count scrambled.
    struct Rng64 {
      uint64 state;

      explicit Rng64( uint64 seed );
      void   reseed( uint64 seed );
      uint64 next();
      fp32   frand();
      fp64   drand();
      fp32   frand( fp32 lower, fp32 upper );
      fp64   drand( fp64 lower, fp64 upper );
    };
  } // namespace split_mix

  namespace xor_shift {
    // The state goes through three shifts, whose period is full (every value but 0), and each
    // number is the state times a constant. The product must not become the state: that splits
    // the period into many shorter ones.
    struct Rng32 {
      uint32 state; // never 0, where it would stay

      explicit Rng32( uint32 seed );
      void   reseed( uint32 seed );
      uint32 next();
      fp32   frand();
      fp64   drand();
      fp32   frand( fp32 lower, fp32 upper );
      fp64   drand( fp64 lower, fp64 upper );
    };

    struct Rng64 {
      uint64 state; // never 0

      explicit Rng64( uint64 seed );
      void   reseed( uint64 seed );
      uint64 next();
      fp32   frand();
      fp64   drand();
      fp32   frand( fp32 lower, fp32 upper );
      fp64   drand( fp64 lower, fp64 upper );
    };
  } // namespace xor_shift
} // namespace styx

#include "random.inl"
