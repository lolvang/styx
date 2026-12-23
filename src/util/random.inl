#pragma once

namespace styx {
  namespace split_mix {
    namespace helpers {
      constexpr uint64 step = 0x9E3779B97F4A7C15; // 2^64 over the golden ratio, odd

      // splitmix64's scrambling: one-to-one, and every bit of z reaches all bits of the result.
      inline uint64 scramble( uint64 z ) {
        z = ( z ^ ( z >> 30 ) ) * 0xBF58476D1CE4E5B9;
        z = ( z ^ ( z >> 27 ) ) * 0x94D049BB133111EB;
        return z ^ ( z >> 31 );
      }

      // The high bits of a number as a fraction in [0, 1). They go through signed integers, which
      // convert in one instruction at every CPU level, and are exact, so 1 never comes out.
      inline fp32 unit_fp32( uint32 bits ) { return fp32( int32( bits >> 8 ) ) * 0x1p-24f; }
      inline fp32 unit_fp32( uint64 bits ) { return fp32( int32( bits >> 40 ) ) * 0x1p-24f; }
      inline fp64 unit_fp64( uint32 bits ) { return fp64( int64( bits ) ) * 0x1p-32; }
      inline fp64 unit_fp64( uint64 bits ) { return fp64( int64( bits >> 11 ) ) * 0x1p-53; }
    } // namespace helpers

    inline uint32 Rng32::next() {
      state += helpers::step;
      return uint32( helpers::scramble( state ) >> 32 );
    }
    inline uint64 Rng64::next() {
      state += helpers::step;
      return helpers::scramble( state );
    }

    inline Rng32::Rng32( uint32 seed ) { reseed( seed ); }
    inline void Rng32::reseed( uint32 seed ) { state = seed; }
    inline fp32 Rng32::frand() { return helpers::unit_fp32( next() ); }
    inline fp64 Rng32::drand() { return helpers::unit_fp64( next() ); }
    inline fp32 Rng32::frand( fp32 lower, fp32 upper ) {
      const fp32 range  = upper - lower;
      const fp32 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
    inline fp64 Rng32::drand( fp64 lower, fp64 upper ) {
      const fp64 range  = upper - lower;
      const fp64 scaled = drand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }

    inline Rng64::Rng64( uint64 seed ) { reseed( seed ); }
    inline void Rng64::reseed( uint64 seed ) { state = seed; }
    inline fp32 Rng64::frand() { return helpers::unit_fp32( next() ); }
    inline fp64 Rng64::drand() { return helpers::unit_fp64( next() ); }
    inline fp32 Rng64::frand( fp32 lower, fp32 upper ) {
      const fp32 range  = upper - lower;
      const fp32 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
    inline fp64 Rng64::drand( fp64 lower, fp64 upper ) {
      const fp64 range  = upper - lower;
      const fp64 scaled = drand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
  } // namespace split_mix

  namespace xor_shift {
    namespace helpers {
      // One step of the state. The period of the shifts is full: test/random_test.h checks it.
      inline uint32 shift_step( uint32 state ) {
        state ^= state << 3;
        state ^= state >> 13;
        state ^= state << 7;
        return state;
      }
      inline uint64 shift_step( uint64 state ) {
        state ^= state >> 12;
        state ^= state << 25;
        state ^= state >> 27;
        return state;
      }

      // The state for a seed: scrambled, so that seeds next to each other start far apart, and
      // not 0.
      inline uint64 seed_state( uint64 seed ) {
        const uint64 s = split_mix::helpers::scramble( seed + split_mix::helpers::step );
        return s != 0 ? s : split_mix::helpers::step;
      }
      inline uint32 seed_state( uint32 seed ) {
        const uint32 s = uint32( seed_state( uint64( seed ) ) >> 32 );
        return s != 0 ? s : uint32( split_mix::helpers::step >> 32 );
      }
    } // namespace helpers

    inline uint32 Rng32::next() {
      state = helpers::shift_step( state );
      return state * uint32( 0x69069 );
    }
    inline uint64 Rng64::next() {
      state = helpers::shift_step( state );
      return state * uint64( 0x2545F4914F6CDD1D );
    }

    inline Rng32::Rng32( uint32 seed ) { reseed( seed ); }
    inline void Rng32::reseed( uint32 seed ) { state = helpers::seed_state( seed ); }
    inline fp32 Rng32::frand() { return split_mix::helpers::unit_fp32( next() ); }
    inline fp64 Rng32::drand() { return split_mix::helpers::unit_fp64( next() ); }
    inline fp32 Rng32::frand( fp32 lower, fp32 upper ) {
      const fp32 range  = upper - lower;
      const fp32 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
    inline fp64 Rng32::drand( fp64 lower, fp64 upper ) {
      const fp64 range  = upper - lower;
      const fp64 scaled = drand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }

    inline Rng64::Rng64( uint64 seed ) { reseed( seed ); }
    inline void Rng64::reseed( uint64 seed ) { state = helpers::seed_state( seed ); }
    inline fp32 Rng64::frand() { return split_mix::helpers::unit_fp32( next() ); }
    inline fp64 Rng64::drand() { return split_mix::helpers::unit_fp64( next() ); }
    inline fp32 Rng64::frand( fp32 lower, fp32 upper ) {
      const fp32 range  = upper - lower;
      const fp32 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
    inline fp64 Rng64::drand( fp64 lower, fp64 upper ) {
      const fp64 range  = upper - lower;
      const fp64 scaled = drand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
  } // namespace xor_shift
} // namespace styx
