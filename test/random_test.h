#pragma once

namespace styx {
  namespace random_test {
    // A step of a generator's state that is linear over its bits, as a matrix over 0 and 1: the
    // images of the single bits.
    template <class T> struct bit_matrix {
      static constexpr uint32 bits = sizeof( T ) * 8;
      T                       column[bits];
    };

    template <class T> inline T times( const bit_matrix<T> &m, T v ) {
      T r = 0;
      for( uint32 i = 0; i < m.bits; ++i ) {
        r ^= ( v >> i & 1 ) != 0 ? m.column[i] : T( 0 );
      }
      return r;
    }

    template <class T>
    inline bit_matrix<T> times( const bit_matrix<T> &a, const bit_matrix<T> &b ) {
      bit_matrix<T> r;
      for( uint32 i = 0; i < r.bits; ++i ) {
        r.column[i] = times( a, b.column[i] );
      }
      return r;
    }

    // Whether m to the power e changes nothing.
    template <class T> inline bool returns_after( bit_matrix<T> m, T e ) {
      bit_matrix<T> r;
      for( uint32 i = 0; i < r.bits; ++i ) {
        r.column[i] = T( 1 ) << i;
      }
      for( ; e != 0; e >>= 1 ) {
        if( ( e & 1 ) != 0 ) {
          r = times( r, m );
        }
        m = times( m, m );
      }
      for( uint32 i = 0; i < r.bits; ++i ) {
        if( r.column[i] != T( 1 ) << i ) {
          return false;
        }
      }
      return true;
    }

    // The step returns every state after 2^n - 1 steps, and none after a divisor of that: so all
    // states but 0 are on one cycle.
    template <class T> inline bool full_period( const uint32 *primes, uint32 prime_count ) {
      bit_matrix<T> m;
      for( uint32 i = 0; i < m.bits; ++i ) {
        m.column[i] = xor_shift::helpers::shift_step( T( T( 1 ) << i ) );
      }
      const T all = T( ~T( 0 ) );
      if( !returns_after( m, all ) ) {
        return false;
      }
      for( uint32 k = 0; k < prime_count; ++k ) {
        if( returns_after( m, T( all / primes[k] ) ) ) {
          return false;
        }
      }
      return true;
    }

    TEST_CASE( "random: xor_shift has the full period", "[random]" ) {
      const uint32 primes_32[5] = { 3, 5, 17, 257, 65537 };               // of 2^32 - 1
      const uint32 primes_64[7] = { 3, 5, 17, 257, 641, 65537, 6700417 }; // of 2^64 - 1
      CHECK( full_period<uint32>( primes_32, 5 ) );
      CHECK( full_period<uint64>( primes_64, 7 ) );
      // the state stays apart from the product, or the period above isn't the generator's
      xor_shift::Rng32 a( 5 );
      xor_shift::Rng64 b( 5 );
      const uint32     a1 = xor_shift::helpers::shift_step( a.state );
      const uint64     b1 = xor_shift::helpers::shift_step( b.state );
      a.next();
      b.next();
      CHECK( a.state == a1 );
      CHECK( b.state == b1 );
    }

    // Against the same steps written in Python; split_mix's are also splitmix64's published ones
    // for this seed.
    TEST_CASE( "random: the generators' first numbers", "[random]" ) {
      split_mix::Rng64 s64( 1234567 );
      CHECK( s64.next() == 6457827717110365317ull );
      CHECK( s64.next() == 3203168211198807973ull );
      CHECK( s64.next() == 9817491932198370423ull );
      split_mix::Rng32 s32( 1234567 );
      CHECK( s32.next() == uint32( 6457827717110365317ull >> 32 ) );
      CHECK( s32.next() == uint32( 3203168211198807973ull >> 32 ) );
      xor_shift::Rng32 x32( 1 );
      CHECK( x32.next() == 3042860614u );
      CHECK( x32.next() == 3889519147u );
      CHECK( x32.next() == 3286824617u );
      xor_shift::Rng64 x64( 1 );
      CHECK( x64.next() == 5424204624148110235ull );
      CHECK( x64.next() == 15555979849632202484ull );
      CHECK( x64.next() == 6851360858507811590ull );
    }

    struct unit_stats {
      fp64 lowest, highest, mean;
    };

    template <class Rng> inline unit_stats draw( uint32 seed, bool single ) {
      Rng        rng( seed );
      unit_stats s = { 2, -1, 0 };
      for( uint32 i = 0; i < 100000; ++i ) {
        const fp64 x = single ? fp64( rng.frand() ) : rng.drand();
        s.lowest     = x < s.lowest ? x : s.lowest;
        s.highest    = x > s.highest ? x : s.highest;
        s.mean += x / 100000;
      }
      return s;
    }

    // Seed 0 too. The mean of 100,000 numbers is within 0.005 of 0.5 at over 5 standard deviations.
    template <class Rng> inline void check_unit() {
      for( uint32 seed = 0; seed < 4; ++seed ) {
        for( uint32 single = 0; single < 2; ++single ) {
          const unit_stats s = draw<Rng>( seed, single != 0 );
          CHECK( s.lowest >= 0 );
          CHECK( s.lowest < 0.001 );
          CHECK( s.highest < 1 );
          CHECK( s.highest > 0.999 );
          CHECK( std::fabs( s.mean - 0.5 ) < 0.005 );
        }
      }
      Rng a( 7 ), b( 8 );
      b.reseed( 7 );
      CHECK( a.next() == b.next() );
      for( uint32 i = 0; i < 100; ++i ) {
        const fp64 d = a.drand( -3, 5 );
        const fp32 f = a.frand( 2, 3 );
        CHECK( ( d >= -3 && d <= 5 ) );
        CHECK( ( f >= 2 && f <= 3 ) );
      }
    }

    TEST_CASE( "random: numbers in [0, 1), from any seed", "[random]" ) {
      check_unit<xor_shift::Rng32>();
      check_unit<xor_shift::Rng64>();
      check_unit<split_mix::Rng32>();
      check_unit<split_mix::Rng64>();
      // the largest bits stay below 1
      CHECK( split_mix::helpers::unit_fp32( ~uint32( 0 ) ) < 1 );
      CHECK( split_mix::helpers::unit_fp32( ~uint64( 0 ) ) < 1 );
      CHECK( split_mix::helpers::unit_fp64( ~uint32( 0 ) ) < 1 );
      CHECK( split_mix::helpers::unit_fp64( ~uint64( 0 ) ) < 1 );
    }

    // The first numbers of seeds 1, 2, 3, ... as a sequence of their own: neighbours unrelated
    // (their correlation over 65,536 seeds is within 0.02, 5 standard deviations, of 0).
    template <class Rng> inline fp64 seed_correlation() {
      fp64 last = 0, product = 0, square = 0;
      for( uint32 seed = 1; seed <= 65536; ++seed ) {
        Rng        rng( seed );
        const fp64 x = rng.drand() - 0.5;
        product += x * last;
        square += x * x;
        last = x;
      }
      return product / square;
    }

    TEST_CASE( "random: seeds next to each other are unrelated", "[random]" ) {
      CHECK( std::fabs( seed_correlation<xor_shift::Rng32>() ) < 0.02 );
      CHECK( std::fabs( seed_correlation<xor_shift::Rng64>() ) < 0.02 );
      CHECK( std::fabs( seed_correlation<split_mix::Rng32>() ) < 0.02 );
      CHECK( std::fabs( seed_correlation<split_mix::Rng64>() ) < 0.02 );
    }
  } // namespace random_test
} // namespace styx
