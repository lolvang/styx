// Two additions to col::scan_array, tried on entries of 16 bytes that start with their key:
//
//   ranges  every entry with a key from a to b, with the smallest key of each block of 64 kept
//           beside the largest, so that a block which lies above the range isn't read either
//   levels  the largest key of each 2 to 64 blocks as well, in arrays above the first one, which
//           are searched from the top down
//   costs   what a level adds to making the array, and to searches that find anything from none to
//           many
//
// The entries lie in one piece here, so that only what is searched differs. All answers are
// compared with looking at every entry.
//
//   extend [ranges|levels|costs|small]
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
namespace hc = styx::col::helpers;

namespace {
  constexpr fp32  endless   = INFINITY;
  constexpr usize per_block = 64;

  struct entry {
    fp32   key, impulse;
    uint32 a, b;
  };

  uint64 rng_state = 0x9E3779B97F4A7C15ull;
  uint64 random_bits() {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return rng_state;
  }
  usize random_below( usize n ) { return usize( ( random_bits() >> 11 ) % n ); }
  fp32  uniform() { return fp32( random_bits() >> 40 ) / 16777216.0f; } // in [0, 1)

  usize found_in_all; // so that no search is left out

  // Seconds per call of what `work` does `times` times: the fastest of some samples of 0.3 ms or
  // more.
  template <class F> fp64 fastest( F work, uint32 samples = 11 ) {
    timer::Timer clock;
    usize        times = 1;
    for( ;; ) {
      clock.tick();
      work( times );
      if( clock.tick() > 0.0003 || times > ( usize( 1 ) << 30 ) ) {
        break;
      }
      times *= 2;
    }
    fp64 best = 1e9;
    for( uint32 i = 0; i < samples; ++i ) {
      clock.tick();
      work( times );
      const fp64 took = clock.tick();
      best            = took < best ? took : best;
    }
    return best / fp64( times );
  }

  // What col::scan_array was made of when it kept only the largest key of each block.

  // most when key is NaN.
  inline fp32 larger_key( fp32 most, fp32 key ) { return key > most ? key : most; }

  // A bit for each of 16 values that is at least x; none for NaN.
  inline uint32 at_least_16( const fp32 *p, fp32 x ) {
#if defined( VECMATH_HAS_AVX512 )
    return _mm512_cmp_ps_mask( _mm512_loadu_ps( p ), _mm512_set1_ps( x ), _CMP_GE_OQ );
#elif defined( VECMATH_HAS_AVX )
    const __m256 limit = _mm256_set1_ps( x );
    const __m256 low   = _mm256_cmp_ps( _mm256_loadu_ps( p ), limit, _CMP_GE_OQ );
    const __m256 high  = _mm256_cmp_ps( _mm256_loadu_ps( p + 8 ), limit, _CMP_GE_OQ );
    return uint32( _mm256_movemask_ps( low ) ) | uint32( _mm256_movemask_ps( high ) ) << 8;
#elif defined( VECMATH_HAS_SSE2 )
    const __m128 limit = _mm_set1_ps( x );
    uint32       found = 0;
    for( uint32 i = 0; i < 16; i += 4 ) {
      const __m128 is = _mm_cmpge_ps( _mm_loadu_ps( p + i ), limit );
      found |= uint32( _mm_movemask_ps( is ) ) << i;
    }
    return found;
#else
    uint32 found = 0;
    for( uint32 i = 0; i < 16; ++i ) {
      found |= uint32( p[i] >= x ) << i;
    }
    return found;
#endif
  }

  // A bit for each of 64 entries whose key is at least x.
  template <class T> inline uint64 keys_at_least( const T *entries, fp32 x ) {
    uint64 found = 0;
    if constexpr( sizeof( T ) == sizeof( fp32 ) ) { // the keys lie together
      const fp32 *keys = reinterpret_cast<const fp32 *>( entries );
      for( uint32 i = 0; i < 64; i += 16 ) {
        found |= uint64( at_least_16( keys + i, x ) ) << i;
      }
    } else {
#if defined( VECMATH_HAS_SSE2 )
      const __m128 limit = _mm_set1_ps( x );
      for( uint32 i = 0; i < 64; i += 4 ) {
        const __m128 a    = _mm_load_ss( reinterpret_cast<const fp32 *>( entries + i ) );
        const __m128 b    = _mm_load_ss( reinterpret_cast<const fp32 *>( entries + i + 1 ) );
        const __m128 c    = _mm_load_ss( reinterpret_cast<const fp32 *>( entries + i + 2 ) );
        const __m128 d    = _mm_load_ss( reinterpret_cast<const fp32 *>( entries + i + 3 ) );
        const __m128 keys = _mm_movelh_ps( _mm_unpacklo_ps( a, b ), _mm_unpacklo_ps( c, d ) );
        found |= uint64( _mm_movemask_ps( _mm_cmpge_ps( keys, limit ) ) ) << i;
      }
#else
      for( uint32 i = 0; i < 64; ++i ) {
        found |= uint64( hc::key_of( entries[i] ) >= x ) << i;
      }
#endif
    }
    return found;
  }

  // The largest key of n entries, passing by NaN; -endless for none. Four at a time, as one
  // running largest would make each key wait for the one before.
  template <class T> inline fp32 largest_key( const T *entries, usize n ) {
    fp32  a = -endless, b = -endless, c = -endless, d = -endless;
    usize i = 0;
    for( ; i + 4 <= n; i += 4 ) {
      a = larger_key( a, hc::key_of( entries[i] ) );
      b = larger_key( b, hc::key_of( entries[i + 1] ) );
      c = larger_key( c, hc::key_of( entries[i + 2] ) );
      d = larger_key( d, hc::key_of( entries[i + 3] ) );
    }
    for( ; i < n; ++i ) {
      a = larger_key( a, hc::key_of( entries[i] ) );
    }
    return larger_key( larger_key( a, b ), larger_key( c, d ) );
  }

  // ---- Entries in blocks, with levels above -----------------------------------------------------

  constexpr uint32 most_levels = 6;

  struct store {
    entry *e;
    usize  n, blocks;
    fp32  *low;               // per block, the smallest key
    fp32  *high[most_levels]; // the largest: per block, then of each `wide` of the level below
    usize  many[most_levels]; // how many each level has
    uint32 levels, wide;
  };

  // Room to the next 64 at every level, as whole groups are compared.
  fp32 *keys_of( usize n, mem::arena_ref memory ) {
    return static_cast<fp32 *>( memory.push_bytes( ( n + 127 ) / 64 * 64 * sizeof( fp32 ), 64 ) );
  }

  // `above`: levels beside the first, or as many as it takes to get down to 16 for 99.
  store make_store( usize n, uint32 above, uint32 wide, mem::arena_ref memory ) {
    store s;
    s.n      = n;
    s.blocks = ( n + per_block - 1 ) / per_block;
    s.wide   = wide;
    s.e   = static_cast<entry *>( memory.push_bytes( s.blocks * per_block * sizeof( entry ), 64 ) );
    s.low = keys_of( s.blocks, memory );
    s.many[0] = s.blocks;
    s.high[0] = keys_of( s.blocks, memory );
    s.levels  = 1;
    while( s.levels < most_levels &&
           ( above == 99 ? s.many[s.levels - 1] > 16 : s.levels < above + 1 ) ) {
      s.many[s.levels] = ( s.many[s.levels - 1] + wide - 1 ) / wide;
      s.high[s.levels] = keys_of( s.many[s.levels], memory );
      ++s.levels;
    }
    return s;
  }

  // The levels above the first, from it.
  NOINL void build_levels( store &s ) {
    for( uint32 l = 1; l < s.levels; ++l ) {
      const fp32 *from = s.high[l - 1];
      for( usize i = s.many[l - 1]; i < s.many[l] * s.wide; ++i ) {
        s.high[l - 1][i] = -endless;
      }
      for( usize i = 0; i < s.many[l]; ++i, from += s.wide ) {
        fp32 most[4] = { -endless, -endless, -endless, -endless };
        if( s.wide < 4 ) {
          most[0] = larger_key( from[0], from[1] );
        }
        for( uint32 k = 0; k + 4 <= s.wide; k += 4 ) {
          for( uint32 j = 0; j < 4; ++j ) {
            most[j] = from[k + j] > most[j] ? from[k + j] : most[j];
          }
        }
        s.high[l][i] = larger_key( larger_key( most[0], most[1] ), larger_key( most[2], most[3] ) );
      }
    }
  }

  inline fp32 smaller_key( fp32 least, fp32 key ) { return key < least ? key : least; }

  enum keep : uint32 { keep_nothing, keep_high, keep_both };

  struct key_range {
    fp32 low, high;
  };
  // As helpers::largest_key, with the smallest key in the same pass.
  inline key_range range_of_keys( const entry *e, usize n ) {
    fp32  h[4] = { -endless, -endless, -endless, -endless },
          l[4] = { endless, endless, endless, endless };
    usize i    = 0;
    for( ; i + 4 <= n; i += 4 ) {
      h[0] = larger_key( h[0], e[i].key );
      h[1] = larger_key( h[1], e[i + 1].key );
      h[2] = larger_key( h[2], e[i + 2].key );
      h[3] = larger_key( h[3], e[i + 3].key );
      l[0] = smaller_key( l[0], e[i].key );
      l[1] = smaller_key( l[1], e[i + 1].key );
      l[2] = smaller_key( l[2], e[i + 2].key );
      l[3] = smaller_key( l[3], e[i + 3].key );
    }
    for( ; i < n; ++i ) {
      h[0] = larger_key( h[0], e[i].key );
      l[0] = smaller_key( l[0], e[i].key );
    }
    return key_range{
      smaller_key( smaller_key( l[0], l[1] ), smaller_key( l[2], l[3] ) ),
      larger_key( larger_key( h[0], h[1] ), larger_key( h[2], h[3] ) )
    };
  }

  // Writes the entries block by block, and after each finds its largest and smallest key, as
  // scan_array's users do with update_block().
  template <keep K> NOINL void write_entries( store &s, const entry *from ) {
    for( usize k = 0; k < s.blocks; ++k ) {
      const usize at = k * per_block, end = at + per_block < s.n ? at + per_block : s.n;
      NO_VECTORIZE
      for( usize i = at; i < end; ++i ) {
        s.e[i] = from[i];
      }
      if( K == keep_high ) {
        s.high[0][k] = largest_key( s.e + at, end - at );
      }
      if( K == keep_both ) {
        const key_range r = range_of_keys( s.e + at, end - at );
        s.low[k]          = r.low;
        s.high[0][k]      = r.high;
      }
    }
  }

  // ---- Ranges -----------------------------------------------------------------------------------

  // A bit for each of 16 values that is at most x.
  inline uint32 at_most_16( const fp32 *p, fp32 x ) {
#if defined( VECMATH_HAS_AVX512 )
    return _mm512_cmp_ps_mask( _mm512_loadu_ps( p ), _mm512_set1_ps( x ), _CMP_LE_OQ );
#elif defined( VECMATH_HAS_AVX )
    const __m256 limit = _mm256_set1_ps( x );
    const __m256 a     = _mm256_cmp_ps( _mm256_loadu_ps( p ), limit, _CMP_LE_OQ );
    const __m256 b     = _mm256_cmp_ps( _mm256_loadu_ps( p + 8 ), limit, _CMP_LE_OQ );
    return uint32( _mm256_movemask_ps( a ) ) | uint32( _mm256_movemask_ps( b ) ) << 8;
#else
    uint32 found = 0;
    for( uint32 i = 0; i < 16; ++i ) {
      found |= uint32( p[i] <= x ) << i;
    }
    return found;
#endif
  }

  // A bit for each of 64 entries with a key from a to b.
  inline uint64 keys_within( const entry *e, fp32 a, fp32 b ) {
    uint64 found = 0;
#if defined( VECMATH_HAS_SSE2 )
    const __m128 least = _mm_set1_ps( a ), most = _mm_set1_ps( b );
    for( uint32 i = 0; i < 64; i += 4 ) {
      const __m128 p = _mm_load_ss( &e[i].key ), q = _mm_load_ss( &e[i + 1].key );
      const __m128 r = _mm_load_ss( &e[i + 2].key ), t = _mm_load_ss( &e[i + 3].key );
      const __m128 keys = _mm_movelh_ps( _mm_unpacklo_ps( p, q ), _mm_unpacklo_ps( r, t ) );
      const __m128 in   = _mm_and_ps( _mm_cmpge_ps( keys, least ), _mm_cmple_ps( keys, most ) );
      found |= uint64( _mm_movemask_ps( in ) ) << i;
    }
#else
    for( uint32 i = 0; i < 64; ++i ) {
      found |= uint64( e[i].key >= a && e[i].key <= b ) << i;
    }
#endif
    return found;
  }

  inline uint64 of_block( const store &s, usize k, uint64 bits ) {
    const usize left = s.n - k * per_block;
    return left < per_block ? bits & ( ( uint64( 1 ) << left ) - 1 ) : bits;
  }

  inline entry *copy_bits( const entry *e, uint64 bits, entry *to ) {
    while( bits != 0 ) {
      *to++ = e[styx::helpers::lowest_bit( bits )];
      bits &= bits - 1;
    }
    return to;
  }

  enum range_way : uint32 {
    all_blocks,   // compares every entry
    then_discard, // what scan_array gives today: from a up, and the caller leaves out those above b
    by_high,      // the same blocks, but both ends are compared at once
    by_both       // and only the blocks whose smallest key is at most b
  };

  // The entries from a to b, in order. opened: how many blocks were read.
  template <range_way W>
  NOINL usize find_range( const store &s, fp32 a, fp32 b, entry *out, usize *opened ) {
    entry *to   = out;
    usize  read = 0;
    for( usize g = 0; g < s.blocks; g += 16 ) {
      uint32 open = 0xffffu;
      if( W != all_blocks ) {
        open = at_least_16( s.high[0] + g, a );
      }
      if( W == by_both ) {
        open &= at_most_16( s.low + g, b );
      }
      if( s.blocks - g < 16 ) {
        open &= ( 1u << ( s.blocks - g ) ) - 1;
      }
      while( open != 0 ) {
        const usize k = g + styx::helpers::lowest_bit( open );
        open &= open - 1;
        const entry *e = s.e + k * per_block;
        ++read;
        if( W == then_discard ) {
          uint64 bits = of_block( s, k, keys_at_least( e, a ) );
          while( bits != 0 ) {
            const entry &x = e[styx::helpers::lowest_bit( bits )];
            bits &= bits - 1;
            if( x.key <= b ) {
              *to++ = x;
            }
          }
        } else {
          to = copy_bits( e, of_block( s, k, keys_within( e, a, b ) ), to );
        }
      }
    }
    *opened = read;
    return usize( to - out );
  }

  // How the keys lie.
  enum order : uint32 {
    order_random,  // even over 0 to 1
    order_hits,    // most close to 0, few large
    order_patches, // 300 neighbours at a time are much alike
    order_rising,  // rising, as times that are appended, with some unrest
    order_physics, // how fast the contacts of a heap closed, in their order
    orders
  };
  const char *const order_names[] = { "random", "hits", "patches", "rising", "heap" };

  // The closing speeds of a heap's contacts while it falls in, over and over up to n.
  void heap_keys( fp32 *key, usize n ) {
    mem::growing_arena memory( 1 << 20, 1 << 20, usize( 1 ) << 32 );
    mem::growing_arena scratch( 1 << 20, 1 << 20, usize( 1 ) << 32 );
    mem::growing_arena a( 1 << 20, 1 << 20, usize( 1 ) << 32 );
    mem::growing_arena b( 1 << 20, 1 << 20, usize( 1 ) << 32 );
    mem::growing_arena rest( 1 << 20, 1 << 20, usize( 1 ) << 32 );
    physics::world     w = physics::make_world( 3100, 0, memory, a, b, rest );
    const quat         q = quat::identity();
    physics::add_body( w, geometric::make_box( vec3( 0, -1, 0 ), q, vec3( 9, 1, 9 ) ), 0, scratch );
    for( uint32 k = 0; k < 4; ++k ) {
      const fp64 side = k % 2 == 0 ? 6 : -6;
      const vec3 at( k < 2 ? side : 0, 20, k < 2 ? 0 : side );
      const vec3 half( k < 2 ? 1 : 7, 20, k < 2 ? 7 : 1 );
      physics::add_body( w, geometric::make_box( at, q, half ), 0, scratch );
    }
    for( uint32 i = 0; i < 3000; ++i ) {
      const vec3 at( i % 9 - 4.0 + 0.1 * uniform(), 0.6 + 1.2 * ( i / 81 ), i / 9 % 9 - 4.0 );
      const geometric::shape s =
        i % 2 == 0 ? geometric::make_box( at, q, vec3( 0.4 ) ) : geometric::make_sphere( at, 0.4 );
      physics::add_body( w, s, 1000, scratch );
    }
    physics::step_options o;
    usize                 count = 0;
    for( uint32 i = 0; count < n; ++i ) {
      physics::step( w, nullptr, 1.0 / 60, o, scratch );
      if( i < 40 ) {
        continue;
      }
      for( uint32 c = 0; c < w.contacts.count && count < n; ++c ) {
        fp64 speed = 0;
        for( uint32 k = 0; k < w.contacts.keys[c].count; ++k ) {
          speed = std::fmax( speed, w.contacts.blows[c].closing[k] );
        }
        key[count++] = fp32( speed );
      }
    }
  }

  void set_keys( order how, fp32 *key, usize n ) {
    if( how == order_physics ) {
      heap_keys( key, n );
      return;
    }
    fp32 patch = 0;
    for( usize i = 0; i < n; ++i ) {
      if( i % 300 == 0 ) {
        patch = uniform();
      }
      const fp32 u = uniform();
      key[i]       = how == order_random  ? u :
                     how == order_hits    ? -std::log( 1 - u ) :
                     how == order_patches ? patch + 0.02f * u :
                                            fp32( i ) / fp32( n ) + 0.01f * u;
    }
  }

  struct range_times {
    fp64  us[4];
    usize opened[4], found;
    bool  right;
  };

  struct rising_keys {
    bool before( fp32 a, fp32 b ) const { return a < b; }
  };

  range_times time_range( const store &s, fp32 a, fp32 b, entry *out, entry *expected ) {
    range_times r;
    r.found = 0;
    for( usize i = 0; i < s.n; ++i ) {
      if( s.e[i].key >= a && s.e[i].key <= b ) {
        expected[r.found++] = s.e[i];
      }
    }
    using fn         = usize ( * )( const store &, fp32, fp32, entry *, usize * );
    const fn ways[4] = {
      find_range<all_blocks>, find_range<then_discard>, find_range<by_high>, find_range<by_both>
    };
    r.right = true;
    for( uint32 k = 0; k < 4; ++k ) {
      const usize got = ways[k]( s, a, b, out, &r.opened[k] );
      r.right =
        r.right && got == r.found && std::memcmp( out, expected, got * sizeof( entry ) ) == 0;
      r.us[k] = 1e6 * fastest( [&]( usize times ) {
                  for( usize t = 0; t < times; ++t ) {
                    usize opened;
                    found_in_all += ways[k]( s, a, b, out, &opened );
                    MEMORY_BARRIER();
                  }
                } );
    }
    return r;
  }

  bool ranges( usize n, mem::arena_ref memory ) {
    const usize mark     = memory.pos();
    store       s        = make_store( n, 0, 2, memory );
    entry      *source   = memory.push_array<entry>( n );
    entry      *out      = memory.push_array<entry>( n + 64 );
    entry      *expected = memory.push_array<entry>( n + 64 );
    fp32       *key      = memory.push_array<fp32>( n );
    bool        right    = true;
    std::printf( "Finding keys in a range, %zu entries of 16 bytes: us per search\n", n );
    std::printf(
      "%-8s %-14s %8s | %9s %9s %9s %9s | %8s %8s\n", "keys", "range", "found", "all", "discard",
      "largest", "both", "open %", "both %"
    );
    fp64 write[3] = {};
    for( uint32 how = 0; how < orders; ++how ) {
      set_keys( order( how ), key, n );
      for( usize i = 0; i < n; ++i ) {
        source[i] = entry{ key[i], 1, uint32( i ), 0 };
      }
      if( how == 0 ) {
        write[0] = fastest( [&]( usize t ) {
          for( usize i = 0; i < t; ++i ) {
            write_entries<keep_nothing>( s, source );
          }
        } );
        write[1] = fastest( [&]( usize t ) {
          for( usize i = 0; i < t; ++i ) {
            write_entries<keep_high>( s, source );
          }
        } );
        write[2] = fastest( [&]( usize t ) {
          for( usize i = 0; i < t; ++i ) {
            write_entries<keep_both>( s, source );
          }
        } );
      }
      write_entries<keep_both>( s, source );
      algo::quick_sort( key, uint32( n ), rising_keys() );
      const struct {
        const char *name;
        fp64        from, to;
      } parts[] = { { "top 1 %", 0.99, 1 },       { "90 to 91 %", 0.90, 0.91 },
                    { "50 to 51 %", 0.50, 0.51 }, { "50 to 50.02 %", 0.50, 0.5002 },
                    { "bottom 1 %", 0, 0.01 },    { "bottom 0.02 %", 0, 0.0002 } };
      for( const auto &p : parts ) {
        const usize       last = n - 1;
        const fp32        a    = key[usize( p.from * fp64( last ) )];
        const fp32        b    = key[usize( p.to * fp64( last ) )];
        const range_times r    = time_range( s, a, b, out, expected );
        right                  = right && r.right;
        std::printf(
          "%-8s %-14s %8zu | %9.2f %9.2f %9.2f %9.2f | %8.1f %8.1f%s\n", order_names[how], p.name,
          r.found, r.us[0], r.us[1], r.us[2], r.us[3], 100.0 * fp64( r.opened[2] ) / s.blocks,
          100.0 * fp64( r.opened[3] ) / s.blocks, r.right ? "" : "  WRONG"
        );
      }
    }
    std::printf(
      "Writing, ns per entry: alone %.3f, largest %.3f, both %.3f\n\n", 1e9 * write[0] / n,
      1e9 * write[1] / n, 1e9 * write[2] / n
    );
    memory.pop( memory.pos() - mark );
    return right;
  }

  // ---- Levels -----------------------------------------------------------------------------------

  // Bits for the `W` children of a node that hold something of at least x.
  template <uint32 W> inline uint64 children_at_least( const fp32 *p, fp32 x ) {
    uint64 bits = 0;
    if( W >= 16 ) {
      for( uint32 i = 0; i < W; i += 16 ) {
        bits |= uint64( at_least_16( p + i, x ) ) << ( i & 63 );
      }
      return bits;
    }
#if defined( VECMATH_HAS_SSE2 )
    if( W == 4 ) {
      return uint64( _mm_movemask_ps( _mm_cmpge_ps( _mm_loadu_ps( p ), _mm_set1_ps( x ) ) ) );
    }
#endif
#if defined( VECMATH_HAS_AVX )
    if( W == 8 ) {
      const __m256 is = _mm256_cmp_ps( _mm256_loadu_ps( p ), _mm256_set1_ps( x ), _CMP_GE_OQ );
      return uint64( uint32( _mm256_movemask_ps( is ) ) );
    }
#endif
    for( uint32 i = 0; i < W; ++i ) {
      bits |= uint64( p[i] >= x ) << i;
    }
    return bits;
  }

  template <uint32 W>
  inline entry *open_node( const store &s, uint32 level, usize i, fp32 x, entry *to ) {
    if( level == 0 ) {
      const entry *e = s.e + i * per_block;
      return copy_bits( e, of_block( s, i, keys_at_least( e, x ) ), to );
    }
    uint64 open = children_at_least<W>( s.high[level - 1] + i * W, x );
    while( open != 0 ) {
      to = open_node<W>( s, level - 1, i * W + styx::helpers::lowest_bit( open ), x, to );
      open &= open - 1;
    }
    return to;
  }

  // The entries of at least x, in order.
  template <uint32 W> NOINL usize find_down( const store &s, fp32 x, entry *out ) {
    entry       *to  = out;
    const uint32 top = s.levels - 1;
    for( usize g = 0; g < s.many[top]; g += 16 ) {
      uint32 open = at_least_16( s.high[top] + g, x );
      if( s.many[top] - g < 16 ) {
        open &= ( 1u << ( s.many[top] - g ) ) - 1;
      }
      while( open != 0 ) {
        to = open_node<W>( s, top, g + styx::helpers::lowest_bit( open ), x, to );
        open &= open - 1;
      }
    }
    return usize( to - out );
  }

  using find_fn = usize ( * )( const store &, fp32, entry * );
  find_fn finder( uint32 wide ) {
    return wide == 2  ? find_down<2> :
           wide == 4  ? find_down<4> :
           wide == 8  ? find_down<8> :
           wide == 16 ? find_down<16> :
           wide == 32 ? find_down<32> :
                        find_down<64>;
  }

  // The same with exactly one level above the blocks, as plain loops.
  template <uint32 W> NOINL usize find_two( const store &s, fp32 x, entry *out ) {
    entry *to = out;
    for( usize g = 0; g < s.many[1]; g += 16 ) {
      uint32 groups = at_least_16( s.high[1] + g, x );
      if( s.many[1] - g < 16 ) {
        groups &= ( 1u << ( s.many[1] - g ) ) - 1;
      }
      while( groups != 0 ) {
        const usize first = ( g + styx::helpers::lowest_bit( groups ) ) * W;
        groups &= groups - 1;
        uint64 open = children_at_least<W>( s.high[0] + first, x );
        while( open != 0 ) {
          const usize  k = first + styx::helpers::lowest_bit( open );
          const entry *e = s.e + k * per_block;
          open &= open - 1;
          to = copy_bits( e, of_block( s, k, keys_at_least( e, x ) ), to );
        }
      }
    }
    return usize( to - out );
  }

  // And with none.
  NOINL usize find_one( const store &s, fp32 x, entry *out ) {
    entry *to = out;
    for( usize g = 0; g < s.blocks; g += 16 ) {
      uint32 open = at_least_16( s.high[0] + g, x );
      if( s.blocks - g < 16 ) {
        open &= ( 1u << ( s.blocks - g ) ) - 1;
      }
      while( open != 0 ) {
        const usize  k = g + styx::helpers::lowest_bit( open );
        const entry *e = s.e + k * per_block;
        open &= open - 1;
        to = copy_bits( e, of_block( s, k, keys_at_least( e, x ) ), to );
      }
    }
    return usize( to - out );
  }

  find_fn flat_finder( const store &s ) {
    return s.levels == 1 ? find_one :
           s.wide == 4   ? find_two<4> :
           s.wide == 8   ? find_two<8> :
           s.wide == 16  ? find_two<16> :
           s.wide == 64  ? find_two<64> :
                           nullptr;
  }

  // Changes one key and what lies above it.
  inline void set_key( store &s, usize i, fp32 key ) {
    fp32 was = s.e[i].key, now = key;
    s.e[i].key = key;
    usize at   = i / per_block;
    for( uint32 l = 0; l < s.levels; ++l ) {
      const fp32 had = s.high[l][at];
      if( now >= had ) {
        s.high[l][at] = now;
      } else if( was == had ) { // it was the largest, and became smaller
        if( l == 0 ) {
          const usize left = s.n - at * per_block;
          now = largest_key( s.e + at * per_block, left < per_block ? left : per_block );
        } else {
          now = largest_key( s.high[l - 1] + at * s.wide, s.wide );
        }
        s.high[l][at] = now;
      } else {
        return;
      }
      if( s.high[l][at] == had ) {
        return;
      }
      was = had;
      now = s.high[l][at];
      at /= s.wide;
    }
  }

  struct shape_of_levels {
    const char *name;
    uint32      above, wide;
  };
  // Named by how many entries each key of the second level stands for.
  constexpr shape_of_levels shapes[]    = { { "64 only", 0, 2 }, { "+ 128", 1, 2 },
                                            { "+ 256", 1, 4 },   { "+ 512", 1, 8 },
                                            { "+ 1024", 1, 16 }, { "+ 2048", 1, 32 },
                                            { "+ 4096", 1, 64 }, { "all, x16", 99, 16 } };
  constexpr uint32          shape_count = 8;

  void fill_source( entry *source, usize n, usize hits ) {
    for( usize i = 0; i < n; ++i ) {
      source[i] = entry{ uniform(), 1, uint32( i ), 0 };
    }
    for( usize done = 0; done < hits; ) {
      const usize i = random_below( n );
      if( source[i].key < 2 ) {
        source[i].key = 2 + uniform();
        ++done;
      }
    }
  }

  uint32 level_faults( mem::arena_ref memory ) {
    uint32 bad = 0;
    for( usize n : { 1, 63, 64, 65, 1000, 1024, 1025, 4096, 4097, 66000, 300001 } ) {
      const usize mark   = memory.pos();
      entry      *source = memory.push_array<entry>( n );
      entry      *out    = memory.push_array<entry>( n + 64 );
      entry      *flat   = memory.push_array<entry>( n + 64 );
      for( const shape_of_levels &k : shapes ) {
        const usize inner = memory.pos();
        store       s     = make_store( n, k.above, k.wide, memory );
        for( usize hits : { usize( 0 ), n / 500, n / 3 } ) {
          fill_source( source, n, hits );
          write_entries<keep_high>( s, source );
          build_levels( s );
          for( uint32 round = 0; round < 40; ++round ) {
            const fp32  x    = round % 4 == 0 ? 0.5f : round % 4 == 1 ? 9.0f : 2.0f;
            usize       m    = 0;
            const usize got  = finder( k.wide )( s, x, out );
            bool        same = true;
            for( usize i = 0; i < n; ++i ) {
              if( s.e[i].key >= x ) {
                same = same && m < got && out[m].a == s.e[i].a;
                ++m;
              }
            }
            bad += same && m == got ? 0 : 1;
            if( s.levels <= 2 && flat_finder( s ) != nullptr ) {
              const usize again = flat_finder( s )( s, x, flat );
              bad += again == got && std::memcmp( flat, out, got * sizeof( entry ) ) == 0 ? 0 : 1;
            }
            for( uint32 c = 0; c < 20; ++c ) {
              set_key(
                s, random_below( n ), c % 3 == 0 ? fp32( random_below( 4 ) ) : 2.2f * uniform()
              );
            }
          }
        }
        memory.pop( memory.pos() - inner );
      }
      memory.pop( memory.pos() - mark );
    }
    return bad;
  }

  void levels( const usize *sizes, uint32 size_count, mem::arena_ref memory ) {
    const usize found[] = { 0, 1, 10, 100, 1000, 10000 };
    for( uint32 z = 0; z < size_count; ++z ) {
      const usize n      = sizes[z];
      const usize mark   = memory.pos();
      entry      *source = memory.push_array<entry>( n );
      entry      *out    = memory.push_array<entry>( n / 50 + 20000 );
      std::printf( "%zu entries, %zu blocks\n", n, ( n + 63 ) / 64 );
      std::printf( "%-26s", "" );
      for( const shape_of_levels &k : shapes ) {
        std::printf( " %9s", k.name );
      }
      std::printf( "\n" );
      fp64 write = 0, above[shape_count], search[6][shape_count], change[2][shape_count];
      for( uint32 j = 0; j < shape_count; ++j ) {
        const usize inner = memory.pos();
        store       s     = make_store( n, shapes[j].above, shapes[j].wide, memory );
        for( uint32 f = 0; f < 6; ++f ) {
          rng_state = 77 + f;
          if( found[f] * 50 > n ) {
            search[f][j] = 0;
            continue;
          }
          fill_source( source, n, found[f] );
          if( f == 0 && j == 0 ) {
            write = fastest(
              [&]( usize t ) {
                for( usize i = 0; i < t; ++i ) {
                  write_entries<keep_high>( s, source );
                }
              },
              7
            );
          }
          write_entries<keep_high>( s, source );
          build_levels( s );
          const find_fn find = finder( shapes[j].wide );
          search[f][j]       = fastest( [&]( usize t ) {
            for( usize i = 0; i < t; ++i ) {
              found_in_all += find( s, 2, out );
              MEMORY_BARRIER();
            }
          } );
          if( f == 0 ) {
            above[j] = fastest( [&]( usize t ) {
              for( usize i = 0; i < t; ++i ) {
                build_levels( s );
                MEMORY_BARRIER();
              }
            } );
          }
          if( f == 2 ) { // change some at random places, and search once
            for( uint32 c = 0; c < 2; ++c ) {
              const usize changed = c == 0 ? 10 : 1000;
              change[c][j]        = fastest( [&]( usize t ) {
                for( usize i = 0; i < t; ++i ) {
                  for( usize q = 0; q < changed; ++q ) {
                    usize at = random_below( n );
                    while( s.e[at].key >= 2 ) { // what is to be found stays
                      at = random_below( n );
                    }
                    set_key( s, at, uniform() );
                  }
                  found_in_all += find( s, 2, out );
                }
              } );
            }
          }
        }
        memory.pop( memory.pos() - inner );
      }
      std::printf( "write all, us: %.1f\n", 1e6 * write );
      std::printf( "%-26s", "make the levels above, us" );
      for( uint32 j = 0; j < shape_count; ++j ) {
        std::printf( " %9.3f", 1e6 * above[j] );
      }
      std::printf( "\n" );
      for( uint32 f = 0; f < 6; ++f ) {
        if( search[f][0] == 0 ) {
          continue;
        }
        std::printf( "find %-6zu us             ", found[f] );
        for( uint32 j = 0; j < shape_count; ++j ) {
          std::printf( " %9.3f", 1e6 * search[f][j] );
        }
        std::printf( "\n" );
      }
      for( uint32 c = 0; c < 2; ++c ) {
        std::printf( "change %-4d and find 10, us", c == 0 ? 10 : 1000 );
        for( uint32 j = 0; j < shape_count; ++j ) {
          std::printf( " %9.3f", 1e6 * change[c][j] );
        }
        std::printf( "\n" );
      }
      std::printf( "\n" );
      std::fflush( stdout );
      memory.pop( memory.pos() - mark );
    }
  }

  // What a level costs an array as a whole: writing it, with and without the level, and searches
  // of which each finds another number of entries. The ways take turns, so that all of them meet
  // the same unrest.
  void costs( order how, usize n, mem::arena_ref memory ) {
    constexpr uint32 ways        = 5;
    constexpr uint32 wides[ways] = { 0, 4, 8, 16, 64 };
    constexpr uint32 classes = 7, asked = 64, samples = 11;
    const usize      about[classes] = { 0, 1, 10, 100, 1000, 10000, 0 }; // the last: any of them
    const usize      mark           = memory.pos();
    entry           *source         = memory.push_array<entry>( n );
    entry           *out            = memory.push_array<entry>( n + 64 );
    fp32            *key            = memory.push_array<fp32>( n );
    set_keys( how, key, n );
    for( usize i = 0; i < n; ++i ) {
      source[i] = entry{ key[i], 1, uint32( i ), 0 };
    }
    algo::quick_sort( key, uint32( n ), rising_keys() );

    // All share the entries and the first level.
    store s[ways];
    s[0] = make_store( n, 0, 2, memory );
    for( uint32 w = 1; w < ways; ++w ) {
      s[w]         = s[0];
      s[w].levels  = 2;
      s[w].wide    = wides[w];
      s[w].many[1] = ( s[0].blocks + wides[w] - 1 ) / wides[w];
      s[w].high[1] = keys_of( s[w].many[1], memory );
    }
    // The level below is filled up to whole groups when one above is made: room for 64 more.
    std::printf( "%-8s %9zu %-12s", order_names[how], n, "make, us" );
    timer::Timer clock;
    fp64         best[ways];
    const usize  writes = n < 200000 ? 200000 / n : 1;
    for( uint32 k = 0; k < 41; ++k ) {
      if( n > 2000000 && k == 7 ) {
        break;
      }
      for( uint32 i = 0; i < ways; ++i ) {
        const uint32 w = ( i + k ) % ways;
        clock.tick();
        for( usize t = 0; t < writes; ++t ) {
          write_entries<keep_high>( s[w], source );
          build_levels( s[w] );
          MEMORY_BARRIER();
        }
        const fp64 took = clock.tick() / fp64( writes );
        best[w]         = k == 0 || took < best[w] ? took : best[w];
      }
    }
    for( uint32 w = 0; w < ways; ++w ) {
      std::printf( " %9.3f", 1e6 * best[w] );
    }
    std::printf( "\n%-8s %9s %-12s", "", "", "level alone" );
    for( uint32 w = 0; w < ways; ++w ) {
      const fp64 alone = fastest( [&]( usize times ) {
        for( usize t = 0; t < times; ++t ) {
          build_levels( s[w] );
          MEMORY_BARRIER();
        }
      } );
      std::printf( " %9.3f", w == 0 ? 0.0 : 1e6 * alone );
    }
    std::printf( "\n" );

    for( uint32 c = 0; c < classes; ++c ) {
      if( about[c] * 5 > n ) {
        continue;
      }
      fp32  x[asked];
      usize found = 0;
      for( uint32 q = 0; q < asked; ++q ) {
        usize m = about[c];
        if( c + 1 == classes ) {
          do {
            m = about[random_below( classes - 1 )];
          } while( m * 5 > n );
        }
        if( m > 1 ) { // from a half to one and a half of it
          m = m / 2 + random_below( m + 1 );
        }
        x[q] = m == 0 ? key[n - 1] + 1 : key[n - m];
      }
      for( uint32 w = 0; w < ways; ++w ) {
        usize all = 0;
        for( uint32 q = 0; q < asked; ++q ) {
          all += flat_finder( s[w] )( s[w], x[q], out );
        }
        if( w > 0 && all != found ) {
          std::printf( "WRONG " );
        }
        found = all;
      }
      usize times = 1;
      for( ;; ) {
        clock.tick();
        for( usize t = 0; t < times * asked; ++t ) {
          found_in_all += find_one( s[0], x[t % asked], out );
        }
        if( clock.tick() > 0.0003 ) {
          break;
        }
        times *= 2;
      }
      for( uint32 k = 0; k < samples; ++k ) {
        for( uint32 i = 0; i < ways; ++i ) {
          const uint32  w    = ( i + k ) % ways;
          const find_fn find = flat_finder( s[w] );
          clock.tick();
          for( usize t = 0; t < times * asked; ++t ) {
            found_in_all += find( s[w], x[t % asked], out );
          }
          const fp64 took = clock.tick() / fp64( times * asked );
          best[w]         = k == 0 || took < best[w] ? took : best[w];
        }
      }
      char name[32];
      std::snprintf( name, sizeof( name ), c + 1 == classes ? "find any" : "find %zu", about[c] );
      std::printf( "%-8s %9s %-12s", "", "", name );
      for( uint32 w = 0; w < ways; ++w ) {
        std::printf( " %9.4f", 1e6 * best[w] );
      }
      std::printf( "   (%.0f)\n", fp64( found ) / asked );
    }
    std::fflush( stdout );
    memory.pop( memory.pos() - mark );
  }

  void all_costs( bool small, mem::arena_ref memory ) {
    std::printf(
      "us, each search another number of entries; one level above, by how many entries a key\n"
      "of it stands for\n%-8s %9s %-12s %9s %9s %9s %9s %9s   (found)\n",
      "keys", "entries", "", "64 only", "+ 256", "+ 512", "+ 1024", "+ 4096"
    );
    for( usize n : { 1000, 5000, 10000, 50000, 200000, 1000000, 16000000 } ) {
      if( small && n > 5000 ) {
        break;
      }
      costs( order_random, n, memory );
      if( n == 5000 || n == 50000 ) {
        costs( order_physics, n, memory );
      }
    }
  }
} // namespace

int main( int argc, char **argv ) {
  const char        *what  = argc > 1 ? argv[1] : "";
  const bool         small = std::strcmp( what, "small" ) == 0;
  mem::growing_arena memory( 1 << 20, 1 << 20, usize( 1 ) << 34 );
  const uint32       bad = level_faults( memory );
  std::printf( "wrong answers with levels: %u\n\n", bad );
  bool       right      = bad == 0;
  const bool only_costs = std::strcmp( what, "costs" ) == 0;
  if( std::strcmp( what, "levels" ) != 0 && !only_costs ) {
    right = ranges( small ? 5000 : 50000, memory ) && right;
    if( !small ) {
      right = ranges( 1000000, memory ) && right;
    }
  }
  if( std::strcmp( what, "ranges" ) != 0 && !only_costs ) {
    const usize sizes[] = { 10000, 50000, 1000000, 16000000 };
    levels( sizes, small ? 1 : 4, memory );
  }
  if( small || std::strcmp( what, "costs" ) == 0 || what[0] == 0 ) {
    all_costs( small, memory );
  }
  if( found_in_all == 1 ) {
    std::printf( " " );
  }
  return right ? 0 : 1;
}
