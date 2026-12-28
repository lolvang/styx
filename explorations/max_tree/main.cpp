// Finding every value of at least x in an array, without looking at all of it: a tree of largest
// values in one block, against a plain sweep.
//
//   sweep     the values alone, 64 compared at a time
//   blocks    and the largest of each 64, in an array of its own that is swept first
//   tree 8    a tree: the largest of each 8 values, the largest of each 8 of those, and so on to
//             one node. The levels lie after each other in one array without pointers: the
//             children of value i are values 8 i to 8 i + 7 of the level below
//   tree 16   the same with 16, a cache line of floats
//   depth 16  the same tree, searched branch by branch instead of level by level
//
// All give the indices of the values found, rising. They are checked against each other first, then
// timed: filling, searching, and changing a few values between searches.
#include <cmath>
#include <cstdio>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;

namespace {
  constexpr fp32  no_value    = -3.402823466e+38f; // fills up the last node of a level
  constexpr usize most_values = 1000000;

  // ---- Comparing and reducing N values
  // -----------------------------------------------------------

  // A bit for each of N values that is at least x.
  template <uint32 N> uint32 at_least( const fp32 *p, fp32 x ) {
#if defined( VECMATH_HAS_AVX512 )
    if( N == 16 ) {
      return _mm512_cmp_ps_mask( _mm512_loadu_ps( p ), _mm512_set1_ps( x ), _CMP_GE_OQ );
    }
#endif
    uint32 mask = 0;
#if defined( VECMATH_HAS_AVX )
    const __m256 wide = _mm256_set1_ps( x );
    for( uint32 i = 0; i < N; i += 8 ) {
      const __m256 is = _mm256_cmp_ps( _mm256_loadu_ps( p + i ), wide, _CMP_GE_OQ );
      mask |= uint32( _mm256_movemask_ps( is ) ) << i;
    }
#elif defined( VECMATH_HAS_SSE2 )
    const __m128 wide = _mm_set1_ps( x );
    for( uint32 i = 0; i < N; i += 4 ) {
      mask |= uint32( _mm_movemask_ps( _mm_cmpge_ps( _mm_loadu_ps( p + i ), wide ) ) ) << i;
    }
#else
    for( uint32 i = 0; i < N; ++i ) {
      mask |= uint32( p[i] >= x ) << i;
    }
#endif
    return mask;
  }

  inline fp32 larger( fp32 a, fp32 b ) { return a > b ? a : b; }

  template <uint32 N> fp32 largest( const fp32 *p ) {
#if defined( VECMATH_HAS_SSE2 )
    __m128 m = _mm_loadu_ps( p );
#if defined( VECMATH_HAS_AVX )
    __m256 w = _mm256_loadu_ps( p );
    for( uint32 i = 8; i < N; i += 8 ) {
      w = _mm256_max_ps( w, _mm256_loadu_ps( p + i ) );
    }
    m = _mm_max_ps( _mm256_castps256_ps128( w ), _mm256_extractf128_ps( w, 1 ) );
#else
    for( uint32 i = 4; i < N; i += 4 ) {
      m = _mm_max_ps( m, _mm_loadu_ps( p + i ) );
    }
#endif
    m = _mm_max_ps( m, _mm_movehl_ps( m, m ) );
    return _mm_cvtss_f32( _mm_max_ss( m, _mm_shuffle_ps( m, m, 1 ) ) );
#else
    fp32 m = p[0];
    for( uint32 i = 1; i < N; ++i ) {
      m = larger( m, p[i] );
    }
    return m;
#endif
  }

  // Adds the indices of a mask's bits, from `base` on.
  inline uint32 *add_bits( uint32 *out, uint32 mask, uint32 base ) {
    while( mask != 0 ) {
      *out++ = base + uint32( CTZ( mask ) );
      mask &= mask - 1;
    }
    return out;
  }

  constexpr usize rounded_up( usize n, usize to ) { return ( n + to - 1 ) / to * to; }

  // Room for n values, from the start of a cache line.
  fp32 *lines_of( usize n, mem::arena_ref memory ) {
    return static_cast<fp32 *>( memory.push_bytes( n * sizeof( fp32 ), 64 ) );
  }

  void fill_up( fp32 *values, usize from, usize to ) {
    for( usize i = from; i < to; ++i ) {
      values[i] = no_value;
    }
  }

  // ---- The plain array
  // ---------------------------------------------------------------------------

  struct plain {
    fp32 *values;
    usize count;

    void make( usize n, mem::arena_ref memory ) {
      values = lines_of( rounded_up( n, 64 ), memory );
      count  = 0;
    }
    void start() { count = 0; }
    void append( fp32 v ) { values[count++] = v; }
    void finish() { fill_up( values, count, rounded_up( count, 64 ) ); }
    void build_above() {}
    void set( usize i, fp32 v ) { values[i] = v; }

    usize search( fp32 x, uint32 *out, uint32 *, uint32 * ) const {
      uint32 *to = out;
      for( usize i = 0; i < count; i += 64 ) {
        const uint32 a = at_least<16>( values + i, x ), b = at_least<16>( values + i + 16, x );
        const uint32 c = at_least<16>( values + i + 32, x ), d = at_least<16>( values + i + 48, x );
        if( ( a | b | c | d ) != 0 ) {
          to = add_bits( to, a, uint32( i ) );
          to = add_bits( to, b, uint32( i ) + 16 );
          to = add_bits( to, c, uint32( i ) + 32 );
          to = add_bits( to, d, uint32( i ) + 48 );
        }
      }
      return usize( to - out );
    }
  };

  // ---- Blocks of 64
  // ------------------------------------------------------------------------------

  struct blocks {
    plain values, most; // and the largest of each 64

    void make( usize n, mem::arena_ref memory ) {
      values.make( n, memory );
      most.make( rounded_up( n, 64 ) / 64, memory );
      start();
    }
    void start() {
      values.start();
      most.start();
    }
    void append( fp32 v ) {
      values.append( v );
      if( values.count % 64 == 0 ) {
        most.append( largest<64>( values.values + values.count - 64 ) );
      }
    }
    void finish() {
      values.finish();
      if( values.count % 64 != 0 ) {
        most.append( largest<64>( values.values + values.count / 64 * 64 ) );
      }
      most.finish();
    }
    void build_above() {
      for( usize i = 0; i < most.count; ++i ) {
        most.values[i] = largest<64>( values.values + i * 64 );
      }
    }
    void set( usize i, fp32 v ) {
      const fp32 old   = values.values[i];
      fp32      &above = most.values[i / 64];
      values.values[i] = v;
      if( v >= above ) {
        above = v;
      } else if( old == above ) {
        above = largest<64>( values.values + i / 64 * 64 );
      }
    }

    usize search( fp32 x, uint32 *out, uint32 *work, uint32 * ) const {
      const usize found = most.search( x, work, nullptr, nullptr );
      uint32     *to    = out;
      for( usize k = 0; k < found; ++k ) {
        const uint32 base = work[k] * 64;
        for( uint32 i = 0; i < 64; i += 16 ) {
          to = add_bits( to, at_least<16>( values.values + base + i, x ), base + i );
        }
      }
      return usize( to - out );
    }
  };

  // ---- The tree
  // ----------------------------------------------------------------------------------

  template <uint32 W> struct max_tree {
    fp32  *level[8];  // [0] the values, each next one the largest of W of those before it
    usize  filled[8]; // how many of each are in use; the rest of the last node is `no_value`
    uint32 levels;

    void make( usize n, mem::arena_ref memory ) {
      usize size[8], all = 0;
      levels = 0;
      do {
        n            = rounded_up( n > 0 ? n : 1, W );
        size[levels] = n;
        all += n;
        n /= W;
        ++levels;
      } while( n > 1 );
      fp32 *at = lines_of( all, memory );
      for( uint32 l = 0; l < levels; ++l ) {
        level[l] = at;
        at += size[l];
      }
      start();
    }
    void start() {
      for( uint32 l = 0; l < levels; ++l ) {
        filled[l] = 0;
      }
    }

    void append( fp32 v ) {
      level[0][filled[0]] = v;
      if( ++filled[0] % W == 0 ) {
        close( 0 );
      }
    }
    // Adds the largest of level l's last node, which is full, to the level above.
    void close( uint32 l ) {
      while( l + 1 < levels ) {
        const usize node            = ( filled[l] - 1 ) / W;
        level[l + 1][filled[l + 1]] = largest<W>( level[l] + node * W );
        ++l;
        if( ++filled[l] % W != 0 ) {
          return;
        }
      }
    }
    void finish() {
      for( uint32 l = 0; l < levels; ++l ) {
        if( filled[l] % W != 0 ) {
          fill_up( level[l], filled[l], rounded_up( filled[l], W ) );
          close( l );
        }
      }
    }
    // The levels above the values, after those were written in any order.
    void build_above() {
      for( uint32 l = 0; l + 1 < levels; ++l ) {
        for( usize i = 0; i < filled[l + 1]; ++i ) {
          level[l + 1][i] = largest<W>( level[l] + i * W );
        }
      }
    }
    // Stops as soon as a level doesn't change.
    void set( usize i, fp32 v ) {
      fp32 old    = level[0][i];
      level[0][i] = v;
      for( uint32 l = 0; l + 1 < levels; ++l ) {
        fp32 &above = level[l + 1][i / W];
        if( v < above ) {
          if( old != above ) {
            return;
          }
          v = largest<W>( level[l] + i / W * W );
        }
        if( v == above ) {
          return;
        }
        old   = above;
        above = v;
        i /= W;
      }
    }

    // Level by level: the nodes to look at in one are the values found in the one above.
    usize search( fp32 x, uint32 *out, uint32 *work_a, uint32 *work_b ) const {
      uint32 *from = work_a, *to = work_b;
      from[0]     = 0;
      usize found = 1;
      for( uint32 l = levels; l-- > 0; ) {
        uint32 *const into = l == 0 ? out : to;
        uint32       *end  = into;
        const fp32   *at   = level[l];
        for( usize k = 0; k < found; ++k ) {
          const uint32 base = from[k] * W;
          end               = add_bits( end, at_least<W>( at + base, x ), base );
        }
        found = usize( end - into );
        to    = from;
        from  = into;
      }
      return found;
    }

    usize search_depth( fp32 x, uint32 *out ) const {
      uint32  mask[8], base[8];
      uint32  l  = levels - 1;
      uint32 *to = out;
      mask[l]    = at_least<W>( level[l], x );
      base[l]    = 0;
      for( ;; ) {
        if( l == 0 || mask[l] == 0 ) {
          to = add_bits( to, mask[l], base[l] );
          do {
            if( ++l >= levels ) {
              return usize( to - out );
            }
          } while( mask[l] == 0 );
        }
        const uint32 at = base[l] + uint32( CTZ( mask[l] ) );
        mask[l] &= mask[l] - 1;
        --l;
        base[l] = at * W;
        mask[l] = at_least<W>( level[l] + base[l], x );
      }
    }
  };

  struct tree_depth : max_tree<16> {
    usize search( fp32 x, uint32 *out, uint32 *, uint32 * ) const { return search_depth( x, out ); }
  };

  // ---- Data
  // --------------------------------------------------------------------------------------

  uint64 rng_state = 0x9E3779B97F4A7C15ull;

  uint64 random_bits() {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return rng_state;
  }
  usize random_below( usize n ) { return usize( ( random_bits() >> 11 ) % n ); }
  fp32  uniform() { return fp32( random_bits() >> 40 ) / 16777216.0f; } // in [0, 1)

  // n values below 1, but for `hits` of 2 or more, in runs of `run`.
  void set_values( fp32 *v, usize n, usize hits, usize run ) {
    for( usize i = 0; i < n; ++i ) {
      v[i] = uniform();
    }
    for( usize done = 0; done < hits; ) {
      usize at = random_below( n );
      for( usize k = 0; k < run && done < hits && at < n; ++k, ++at ) {
        if( v[at] < 2 ) {
          v[at] = 2 + uniform();
          ++done;
        }
      }
    }
  }

  struct buffers {
    fp32   *source;
    uint32 *out, *work_a, *work_b, *expected;
  };

  template <class T> void fill( T &t, const fp32 *source, usize n ) {
    t.start();
    for( usize i = 0; i < n; ++i ) {
      t.append( source[i] );
    }
    t.finish();
  }

  // ---- Checks
  // ------------------------------------------------------------------------------------

  template <class T> bool agrees( const T &t, const fp32 *v, usize n, fp32 x, const buffers &b ) {
    usize expected = 0;
    for( usize i = 0; i < n; ++i ) {
      if( v[i] >= x ) {
        b.expected[expected++] = uint32( i );
      }
    }
    const usize found = t.search( x, b.out, b.work_a, b.work_b );
    return found == expected && std::memcmp( b.out, b.expected, found * sizeof( uint32 ) ) == 0;
  }

  // Filled in order, built after, and changed: after each, the same as looking at every value.
  template <class T> uint32 faults( const buffers &b, mem::arena_ref memory ) {
    const usize sizes[] = { 1,   2,   7,   8,   9,   15,  16,   17,   63,   64,   65,    127,
                            129, 255, 256, 257, 511, 512, 4095, 4096, 4097, 5000, 65537, 70001 };
    uint32      bad     = 0;
    for( usize n : sizes ) {
      for( uint32 round = 0; round < 6; ++round ) {
        const usize mark = memory.pos();
        T           t;
        t.make( n, memory );
        set_values( b.source, n, round * n / 40, 1 + round % 3 * 7 );
        fill( t, b.source, n );
        const fp32 x[] = { -1, 0.5f, 0.99f, 2, 2.5f, 9 };
        for( fp32 at : x ) {
          bad += agrees( t, b.source, n, at, b ) ? 0 : 1;
        }
        t.build_above();
        bad += agrees( t, b.source, n, 2, b ) ? 0 : 1;
        for( uint32 k = 0; k < 300; ++k ) {
          const usize i = random_below( n );
          // now and then one of equal values, or the largest
          const fp32 v = k % 3 == 0 ? fp32( random_below( 4 ) ) : 3 * uniform();
          b.source[i]  = v;
          t.set( i, v );
          if( k % 20 == 0 || n < 300 ) {
            bad += agrees( t, b.source, n, x[k % 6], b ) ? 0 : 1;
          }
        }
        memory.pop( memory.pos() - mark );
      }
    }
    return bad;
  }

  // ---- Timing
  // ------------------------------------------------------------------------------------

  usize found_in_all; // of what the searches found, so that they aren't left out

  // Seconds per call of what `work` does `times` times: the fastest of some samples of 0.5 ms or
  // more.
  template <class F> fp64 fastest( F work ) {
    timer::Timer clock;
    usize        times = 1;
    for( ;; ) {
      clock.tick();
      work( times );
      if( clock.tick() > 0.0005 || times > ( usize( 1 ) << 30 ) ) {
        break;
      }
      times *= 2;
    }
    fp64 best = 1e9;
    for( uint32 i = 0; i < 15; ++i ) {
      clock.tick();
      work( times );
      const fp64 took = clock.tick();
      best            = took < best ? took : best;
    }
    return best / fp64( times );
  }

  template <class T> NOINL void fill_one_by_one( T &t, const fp32 *source, usize n ) {
    t.start();
    NO_VECTORIZE
    for( usize i = 0; i < n; ++i ) {
      t.append( source[i] );
    }
    t.finish();
  }

  struct fill_times {
    fp64 append, above; // s for all values
  };

  template <class T> fill_times time_fill( const buffers &b, usize n, mem::arena_ref memory ) {
    const usize mark = memory.pos();
    T           t;
    t.make( n, memory );
    fill_times r;
    r.append = fastest( [&]( usize times ) {
      for( usize k = 0; k < times; ++k ) {
        fill_one_by_one( t, b.source, n );
        MEMORY_BARRIER();
      }
    } );
    r.above  = fastest( [&]( usize times ) {
      for( usize k = 0; k < times; ++k ) {
        t.build_above();
        MEMORY_BARRIER();
      }
    } );
    found_in_all += t.search( 2, b.out, b.work_a, b.work_b );
    memory.pop( memory.pos() - mark );
    return r;
  }

  // Ways to write n values, a multiple of 64, and the largest of each 64 as they come.
  enum way : uint32 {
    way_values,    // the values alone
    way_test,      // after each value, whether it was the block's last
    way_no_branch, // each value against its block's largest, in memory
    way_one,       // a loop over each block, with its largest so far in a register
    way_four,      // the same with four, each taking every fourth value
  };

  inline fp32 write( fp32 *values, const fp32 *source, usize i ) {
    const fp32 v = source[i];
    values[i]    = v;
    return v;
  }

  NOINL void write_both( way how, fp32 *values, fp32 *most, const fp32 *source, usize n ) {
    switch( how ) {
      case way_values: {
        NO_VECTORIZE
        for( usize i = 0; i < n; ++i ) {
          write( values, source, i );
        }
      } break;
      case way_test: {
        NO_VECTORIZE
        for( usize i = 0; i < n; ++i ) {
          write( values, source, i );
          if( i % 64 == 63 ) {
            most[i / 64] = largest<64>( values + i - 63 );
          }
        }
      } break;
      case way_no_branch: {
        fill_up( most, 0, n / 64 );
        NO_VECTORIZE
        for( usize i = 0; i < n; ++i ) {
          most[i / 64] = larger( most[i / 64], write( values, source, i ) );
        }
      } break;
      case way_one: {
        for( usize at = 0; at < n; at += 64 ) {
          fp32 a = no_value;
          NO_VECTORIZE
          for( usize i = at; i < at + 64; ++i ) {
            a = larger( a, write( values, source, i ) );
          }
          most[at / 64] = a;
        }
      } break;
      case way_four: {
        for( usize at = 0; at < n; at += 64 ) {
          fp32 a = no_value, b = no_value, c = no_value, d = no_value;
          NO_VECTORIZE
          for( usize i = at; i < at + 64; i += 4 ) {
            a = larger( a, write( values, source, i ) );
            b = larger( b, write( values, source, i + 1 ) );
            c = larger( c, write( values, source, i + 2 ) );
            d = larger( d, write( values, source, i + 3 ) );
          }
          most[at / 64] = larger( larger( a, b ), larger( c, d ) );
        }
      } break;
    }
  }

  // Seconds; below 0 when it wrote anything wrong.
  fp64 time_write( way how, const buffers &b, usize n, mem::arena_ref memory ) {
    const usize mark   = memory.pos();
    fp32       *values = lines_of( n, memory ), *most = lines_of( n / 64, memory );
    fp64        s     = fastest( [&]( usize times ) {
      for( usize k = 0; k < times; ++k ) {
        write_both( how, values, most, b.source, n );
        MEMORY_BARRIER();
      }
    } );
    bool        right = std::memcmp( values, b.source, n * sizeof( fp32 ) ) == 0;
    for( usize i = 0; i < n / 64 && how != way_values; ++i ) {
      right = right && most[i] == largest<64>( b.source + i * 64 );
    }
    memory.pop( memory.pos() - mark );
    return right ? s : -1;
  }

  template <class T> fp64 time_search( const buffers &b, usize n, mem::arena_ref memory ) {
    const usize mark = memory.pos();
    T           t;
    t.make( n, memory );
    fill( t, b.source, n );
    const fp64 s = fastest( [&]( usize times ) {
      for( usize k = 0; k < times; ++k ) {
        found_in_all += t.search( 2, b.out, b.work_a, b.work_b );
        MEMORY_BARRIER();
      }
    } );
    memory.pop( memory.pos() - mark );
    return s;
  }

  // Changes some values, about one in 1,000 to a hit, then searches.
  template <class T>
  fp64 time_changes( const buffers &b, usize n, usize changed, mem::arena_ref memory ) {
    const usize mark = memory.pos();
    T           t;
    t.make( n, memory );
    fill( t, b.source, n );
    constexpr usize room   = 1 << 16;
    uint32         *slots  = memory.push_array<uint32>( room );
    fp32           *values = memory.push_array<fp32>( room );
    for( usize i = 0; i < room; ++i ) {
      slots[i]  = uint32( random_below( n ) );
      values[i] = uniform() + ( random_below( 1000 ) == 0 ? 2.0f : 0.0f );
    }
    usize      next = 0;
    const fp64 s    = fastest( [&]( usize times ) {
      for( usize k = 0; k < times; ++k ) {
        for( usize i = 0; i < changed; ++i ) {
          t.set( slots[next], values[next] );
          next = ( next + 1 ) % room;
        }
        found_in_all += t.search( 2, b.out, b.work_a, b.work_b );
        MEMORY_BARRIER();
      }
    } );
    memory.pop( memory.pos() - mark );
    return s;
  }

  // ---- Entries that say what the value belongs to
  // ------------------------------------------------

  // What a list of hits needs of each contact.
  struct entry {
    fp32   speed, impulse;
    uint32 a, b; // the bodies
  };

  enum layout : uint32 {
    layout_together, // whole entries in one array
    layout_apart,    // the speeds in an array of their own, and the entries in another
  };

  // n entries, a multiple of 64, and the largest speed of each 64 where `most` isn't null.
  struct entries {
    entry *all;
    fp32  *speeds; // layout_apart
    fp32  *most;
    usize  count;
  };

  entries make_entries( layout l, bool with_most, usize n, mem::arena_ref memory ) {
    entries e;
    e.all    = static_cast<entry *>( memory.push_bytes( n * sizeof( entry ), 64 ) );
    e.speeds = l == layout_apart ? lines_of( n, memory ) : nullptr;
    e.most   = with_most ? lines_of( rounded_up( n / 64, 64 ), memory ) : nullptr;
    e.count  = n;
    if( with_most ) {
      fill_up( e.most, n / 64, rounded_up( n / 64, 64 ) );
    }
    return e;
  }

  template <bool Apart> inline fp32 write_entry( entries &e, const entry *source, usize i ) {
    const entry v = source[i];
    e.all[i]      = v;
    if( Apart ) {
      e.speeds[i] = v.speed;
    }
    return v.speed;
  }
  template <bool Apart> void write_entries( entries &e, const entry *source ) {
    if( e.most == nullptr ) {
      NO_VECTORIZE
      for( usize i = 0; i < e.count; ++i ) {
        write_entry<Apart>( e, source, i );
      }
      return;
    }
    for( usize at = 0; at < e.count; at += 64 ) {
      fp32 a = no_value, b = no_value, c = no_value, d = no_value;
      NO_VECTORIZE
      for( usize i = at; i < at + 64; i += 4 ) {
        a = larger( a, write_entry<Apart>( e, source, i ) );
        b = larger( b, write_entry<Apart>( e, source, i + 1 ) );
        c = larger( c, write_entry<Apart>( e, source, i + 2 ) );
        d = larger( d, write_entry<Apart>( e, source, i + 3 ) );
      }
      e.most[at / 64] = larger( larger( a, b ), larger( c, d ) );
    }
  }
  NOINL void write_all( entries &e, const entry *source ) {
    if( e.speeds != nullptr ) {
      write_entries<true>( e, source );
    } else {
      write_entries<false>( e, source );
    }
  }

  // Copies those of 64 entries that are at least x fast.
  inline entry *take_block( const entries &e, usize at, fp32 x, entry *out ) {
    if( e.speeds != nullptr ) {
      for( usize i = at; i < at + 64; i += 16 ) {
        for( uint32 mask = at_least<16>( e.speeds + i, x ); mask != 0; mask &= mask - 1 ) {
          *out++ = e.all[i + usize( CTZ( mask ) )];
        }
      }
    } else {
      for( usize i = at; i < at + 64; i += 4 ) { // the speed is each entry's first float
        const uint32 found = at_least<16>( &e.all[i].speed, x ) & 0x1111u;
        for( uint32 mask = found; mask != 0; mask &= mask - 1 ) {
          *out++ = e.all[i + usize( CTZ( mask ) ) / 4];
        }
      }
    }
    return out;
  }
  // Alternates: each block is read as soon as its largest is found.
  NOINL usize find_entries( const entries &e, fp32 x, entry *out ) {
    entry *to = out;
    if( e.most == nullptr ) {
      for( usize at = 0; at < e.count; at += 64 ) {
        to = take_block( e, at, x, to );
      }
    } else {
      for( usize k = 0; k < e.count / 64; k += 16 ) {
        for( uint32 mask = at_least<16>( e.most + k, x ); mask != 0; mask &= mask - 1 ) {
          to = take_block( e, ( k + usize( CTZ( mask ) ) ) * 64, x, to );
        }
      }
    }
    return usize( to - out );
  }

  struct entry_times {
    fp64 write, few, many; // s; below 0 when something was wrong
  };

  entry_times time_entries(
    layout l, bool with_most, const buffers &b, usize n, mem::arena_ref memory
  ) {
    const usize mark     = memory.pos();
    entry      *source   = memory.push_array<entry>( n );
    entry      *out      = memory.push_array<entry>( n );
    entry      *expected = memory.push_array<entry>( n );
    entries     e        = make_entries( l, with_most, n, memory );
    entry_times r{ 0, 0, 0 };
    for( uint32 many = 0; many < 2; ++many ) {
      set_values( b.source, n, many == 0 ? 10 : n / 100, 1 );
      usize count = 0;
      for( usize i = 0; i < n; ++i ) {
        source[i] = entry{ b.source[i], uniform(), uint32( i ), uint32( random_below( n ) ) };
        if( source[i].speed >= 2 ) {
          expected[count++] = source[i];
        }
      }
      r.write                        = fastest( [&]( usize times ) {
        for( usize k = 0; k < times; ++k ) {
          write_all( e, source );
          MEMORY_BARRIER();
        }
      } );
      const fp64 s                   = fastest( [&]( usize times ) {
        for( usize k = 0; k < times; ++k ) {
          found_in_all += find_entries( e, 2, out );
          MEMORY_BARRIER();
        }
      } );
      const bool right               = find_entries( e, 2, out ) == count &&
                                       std::memcmp( out, expected, count * sizeof( entry ) ) == 0;
      ( many == 0 ? r.few : r.many ) = right ? s : -1;
    }
    memory.pop( memory.pos() - mark );
    return r;
  }

  // ---- styx::col::scan_array, with the same entries ---------------------------------------------

  enum fill_way : uint32 {
    fill_push,     // one at a time
    fill_push_all, // copied from the source at once
    fill_blocks,   // written straight into the blocks, with update_block() after each
  };

  NOINL void fill_scan_array(
    fill_way how, col::scan_array<entry> &a, const entry *source, usize n
  ) {
    a.clear();
    if( how == fill_push ) {
      NO_VECTORIZE
      for( usize i = 0; i < n; ++i ) {
        a.push( source[i] );
      }
    } else if( how == fill_push_all ) {
      a.push_all( source, n );
    } else {
      a.resize( n );
      for( usize k = 0; k < a.blocks; ++k ) {
        const col::slice<entry> to = a.block( k );
        NO_VECTORIZE
        for( usize i = 0; i < to.count; ++i ) {
          to.data[i] = source[k * 64 + i];
        }
        a.update_block( k );
      }
    }
  }
  NOINL usize find_in_scan_array( const col::scan_array<entry> &a, fp32 x, entry *out ) {
    entry                  *to = out;
    col::scan_search<entry> s  = a.search( x );
    while( const entry *e = s.next() ) {
      *to++ = *e;
    }
    return usize( to - out );
  }

  entry_times time_scan_array( fill_way how, const buffers &b, usize n, mem::arena_ref memory ) {
    const usize            mark     = memory.pos();
    entry                 *source   = memory.push_array<entry>( n );
    entry                 *out      = memory.push_array<entry>( n );
    entry                 *expected = memory.push_array<entry>( n );
    col::scan_array<entry> a( memory );
    entry_times            r{ 0, 0, 0 };
    for( usize i = 0; i < n; i += 64 ) { // one block at a time, as pushes take them
      a.reserve( i + 64 );
    }
    for( uint32 many = 0; many < 2; ++many ) {
      set_values( b.source, n, many == 0 ? 10 : n / 100, 1 );
      usize count = 0;
      for( usize i = 0; i < n; ++i ) {
        source[i] = entry{ b.source[i], uniform(), uint32( i ), uint32( random_below( n ) ) };
        if( source[i].speed >= 2 ) {
          expected[count++] = source[i];
        }
      }
      r.write                        = fastest( [&]( usize times ) {
        for( usize k = 0; k < times; ++k ) {
          fill_scan_array( how, a, source, n );
          MEMORY_BARRIER();
        }
      } );
      const fp64 s                   = fastest( [&]( usize times ) {
        for( usize k = 0; k < times; ++k ) {
          found_in_all += find_in_scan_array( a, 2, out );
          MEMORY_BARRIER();
        }
      } );
      const bool right               = find_in_scan_array( a, 2, out ) == count &&
                                       std::memcmp( out, expected, count * sizeof( entry ) ) == 0;
      ( many == 0 ? r.few : r.many ) = right ? s : -1;
    }
    memory.pop( memory.pos() - mark );
    return r;
  }
} // namespace

int main() {
  mem::growing_arena memory( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
  buffers            b;
  b.source   = memory.push_array<fp32>( most_values );
  b.out      = memory.push_array<uint32>( most_values + 64 );
  b.work_a   = memory.push_array<uint32>( most_values + 64 );
  b.work_b   = memory.push_array<uint32>( most_values + 64 );
  b.expected = memory.push_array<uint32>( most_values + 64 );

  const uint32 bad[] =
    { faults<plain>( b, scratch ), faults<blocks>( b, scratch ), faults<max_tree<8>>( b, scratch ),
      faults<max_tree<16>>( b, scratch ), faults<tree_depth>( b, scratch ) };
  std::printf(
    "wrong answers: sweep %u, blocks %u, tree 8 %u, tree 16 %u, depth 16 %u\n\n", bad[0], bad[1],
    bad[2], bad[3], bad[4]
  );
  if( bad[0] + bad[1] + bad[2] + bad[3] + bad[4] != 0 ) {
    return 1;
  }

  const usize sizes[] = { 1000, 10000, 50000, most_values };

  std::printf(
    "Filling, ns per value (lower is better): appended one by one, and the levels above "
    "built after\n"
  );
  std::printf(
    "%9s %8s %8s %8s %8s   %8s %8s %8s\n", "values", "array", "blocks", "tree 8", "tree 16",
    "blocks", "tree 8", "tree 16"
  );
  for( usize n : sizes ) {
    set_values( b.source, n, n / 1000, 1 );
    const fill_times p = time_fill<plain>( b, n, scratch ), k = time_fill<blocks>( b, n, scratch );
    const fill_times t8  = time_fill<max_tree<8>>( b, n, scratch );
    const fill_times t16 = time_fill<max_tree<16>>( b, n, scratch );
    const fp64       ns  = 1e9 / fp64( n );
    std::printf(
      "%9zu %8.3f %8.3f %8.3f %8.3f   %8.3f %8.3f %8.3f\n", n, p.append * ns, k.append * ns,
      t8.append * ns, t16.append * ns, k.above * ns, t8.above * ns, t16.above * ns
    );
  }

  std::printf( "\nWriting values and the largest of each 64, ns per value (lower is better)\n" );
  std::printf( "%9s %9s %9s %9s %9s %9s\n", "values", "alone", "test", "no branch", "one", "four" );
  for( usize n : { usize( 9984 ), usize( 49984 ), usize( 999936 ) } ) {
    set_values( b.source, n, n / 1000, 1 );
    std::printf( "%9zu", n );
    for( uint32 how = way_values; how <= way_four; ++how ) {
      const fp64 s = time_write( way( how ), b, n, scratch );
      if( s < 0 ) {
        std::printf( " wrong\n" );
        return 1;
      }
      std::printf( " %9.3f", s * 1e9 / fp64( n ) );
    }
    std::printf( "\n" );
  }

  std::printf( "\nA search, us (lower is better)\n" );
  std::printf(
    "%9s %16s %9s %9s %9s %9s %9s\n", "values", "found", "sweep", "blocks", "tree 8", "tree 16",
    "depth 16"
  );
  for( usize n : sizes ) {
    const usize found[] = { 0, 10, n / 1000, n / 100, n / 100, n / 10 };
    for( uint32 i = 0; i < 6; ++i ) {
      if( i == 2 && n / 1000 <= 10 ) {
        continue;
      }
      const usize run = i == 4 ? 32 : 1;
      set_values( b.source, n, found[i], run );
      std::printf(
        "%9zu %7zu%s %9.3f %9.3f %9.3f %9.3f %9.3f\n", n, found[i],
        run > 1 ? " in runs " : "         ", time_search<plain>( b, n, scratch ) * 1e6,
        time_search<blocks>( b, n, scratch ) * 1e6, time_search<max_tree<8>>( b, n, scratch ) * 1e6,
        time_search<max_tree<16>>( b, n, scratch ) * 1e6,
        time_search<tree_depth>( b, n, scratch ) * 1e6
      );
    }
  }

  std::printf(
    "\nSome values changed one by one, then a search that finds 0.1 %% of all, us "
    "(lower is better)\n"
  );
  std::printf(
    "%9s %9s %9s %9s %9s %9s\n", "values", "changed", "sweep", "blocks", "tree 8", "tree 16"
  );
  for( usize n : sizes ) {
    const usize changed[] = { 1, 10, n / 100, n / 10 };
    for( uint32 i = 0; i < 4; ++i ) {
      if( i == 2 && n / 100 <= 10 ) {
        continue;
      }
      set_values( b.source, n, n / 1000, 1 );
      std::printf(
        "%9zu %9zu %9.3f %9.3f %9.3f %9.3f\n", n, changed[i],
        time_changes<plain>( b, n, changed[i], scratch ) * 1e6,
        time_changes<blocks>( b, n, changed[i], scratch ) * 1e6,
        time_changes<max_tree<8>>( b, n, changed[i], scratch ) * 1e6,
        time_changes<max_tree<16>>( b, n, changed[i], scratch ) * 1e6
      );
    }
  }
  std::printf( "\nEntries of 16 bytes, found ones copied out (lower is better)\n" );
  std::printf(
    "%9s %-22s %13s %12s %12s\n", "entries", "", "write, ns each", "10 found, us", "1 %, us"
  );
  for( usize n : { usize( 9984 ), usize( 49984 ), usize( 999936 ) } ) {
    const char *names[] =
      { "together",         "together, blocks",     "speeds apart",         "speeds apart, blocks",
        "scan_array, push", "scan_array, push_all", "scan_array, in blocks" };
    for( uint32 i = 0; i < 7; ++i ) {
      const entry_times t = i < 4 ? time_entries( layout( i / 2 ), i % 2 != 0, b, n, scratch ) :
                                    time_scan_array( fill_way( i - 4 ), b, n, scratch );
      if( t.few < 0 || t.many < 0 ) {
        std::printf( "wrong entries\n" );
        return 1;
      }
      std::printf(
        "%9zu %-22s %13.3f %12.3f %12.3f\n", n, names[i], t.write * 1e9 / fp64( n ), t.few * 1e6,
        t.many * 1e6
      );
    }
  }
  std::printf( "\n(%zu found in all)\n", found_in_all );
  return 0;
}
