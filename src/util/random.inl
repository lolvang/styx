
namespace styx {
  namespace xor_shift {
    inline uint32 xor_shift_rand_32( uint32 state ) {
      state ^= ( state << 3 );
      state ^= ( state >> 13 );
      state ^= ( state << 7 );
      return state * uint32( 0x69069 );
    }

    inline uint64 xor_shift_rand_64( uint64 state ) {
      state ^= state << 12;
      state ^= state << 25;
      state ^= state >> 27;
      return state * uint64( 0x2545F4914F6CDD1D );
    }

    Rng32::Rng32( uint32 seed ) { state = seed; }

    void Rng32::reseed( uint32 seed ) { state = seed; }

    fp64 Rng32::frand() {
      state = xor_shift_rand_32( state );
      return FACTOR * ( state - 1 );
    }

    fp64 Rng32::frand( fp64 lower, fp64 upper ) {
      fp64 range = upper - lower;
      return frand() * range + lower;
    }

    Rng64::Rng64( uint64 seed ) { state = seed; }

    void Rng64::reseed( uint64 seed ) { state = seed; }

    fp64 Rng64::frand() {
      state = xor_shift_rand_64( state );
      return FACTOR * ( state - 1 );
    }

    fp64 Rng64::frand( fp64 lower, fp64 upper ) {
      fp64 range = upper - lower;
      return frand() * range + lower;
    }

  } // namespace xor_shift
} // namespace styx
