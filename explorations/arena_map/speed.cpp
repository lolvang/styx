// Hash maps on a styx arena against std::unordered_map and std::map, timed in one executable:
// insert, find hit, find miss and iteration, for uint64 keys and short string keys, and erase
// by marking. ns per operation; bytes the arena used against the bytes of live data.
//
// Arena maps (open addressing, power-of-two slots, linear probing, no std containers inside):
//   index 3/4         slots hold a 32-bit entry index + a 32-bit hash tag; entries (key, value)
//                     in an append-only array; at most 3/4 of the slots used; no erase
//   index 7/8         the same, at most 7/8 of the slots used
//   inline 3/4        the slot is key + value + 32-bit hash tag, no entry array (what the index
//                     indirection costs); no erase
//   mark array        index 3/4 with erase by marking: a separate byte per entry, checked after
//                     the key matches; inserting an erased key revives its entry
//   mark entry        the mark is a byte inside the entry (in its padding), checked after the
//                     key matches; inserting an erased key revives its entry
//   mark tag          erase clears bit 0 of the slot's hash tag (live tags have it set), so the
//                     slot never matches again and find has no extra check; a byte per entry
//                     too, for iteration; inserting an erased key appends a new entry
//   block entries     index 3/4 with the entries in fixed blocks of 256 and a directory of
//                     block pointers: growing copies no entries, the slot table still doubles
//   block slots       block entries, and the slots in fixed 4 KiB blocks of 512 found through a
//                     directory on the hash's top bits (extendible hashing): a block that would
//                     pass 3/4 full splits in two, so growing moves one block's slots
// Growth doubles the slots and the entry array and leaves the old ones in the arena; the mark
// variants drop marked entries when they rebuild (and rebuild at the same size when at most
// half the entries are live).
//
// std references: std::unordered_map with the same hash as the arena maps, with std::hash, with
// std::string_view keys (string keys only: no copy of the characters, like the arena maps), and
// std::map. Every map is built from the same keys in the same order, and queried with the same
// shuffled query arrays (independent lookups, so their latencies can overlap).
//
// Timing: each sample calls the timed function often enough to take at least 5 ms (Windows'
// clock ticks every 100 ns), after one untimed call to warm the caches; a cell is the fastest of
// `reps` samples. The whole set runs three times, each run building its maps anew (so their
// pages land elsewhere), and the tables show the median of the three.
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "../../src/styx.h"
#include "../compiler.h"

using styx::mem::arena_ref;
using styx::mem::growing_arena;
using u8  = std::uint8_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;

volatile u64 g_sink; // keeps each timed call's result alive

inline void sink( u64 v ) { g_sink = v; }

// --- keys and hashing -----------------------------------------------------------------------

// A string key as the arena maps store it: a slice into memory the caller keeps.
struct key_slice {
  const char *p;
  u32         n;
};

inline bool operator==( const key_slice &a, const key_slice &b ) {
  return a.n == b.n && std::memcmp( a.p, b.p, a.n ) == 0;
}

// splitmix64's finalizer.
inline u64 mix( u64 x ) {
  x ^= x >> 30;
  x *= 0xbf58476d1ce4e5b9ull;
  x ^= x >> 27;
  x *= 0x94d049bb133111ebull;
  x ^= x >> 31;
  return x;
}

// The one string hash every map uses: 8 bytes at a time (the last 1-8 bytes as overlapping
// loads), a multiply per word, then the finalizer.
inline u64 hash_bytes( const char *p, std::size_t n ) {
  const u64 k = 0x9e3779b97f4a7c15ull;
  u64       h = k ^ u64( n );
  while( n > 8 ) {
    u64 w;
    std::memcpy( &w, p, 8 );
    h = ( h ^ w ) * k;
    h ^= h >> 32;
    p += 8;
    n -= 8;
  }
  u64 w = 0;
  if( n >= 4 ) {
    u32 a;
    u32 b;
    std::memcpy( &a, p, 4 );
    std::memcpy( &b, p + n - 4, 4 );
    w = u64( a ) | ( u64( b ) << 32 );
  } else if( n > 0 ) {
    const unsigned char *q = reinterpret_cast<const unsigned char *>( p );
    w                      = ( u64( q[0] ) << 16 ) | ( u64( q[n >> 1] ) << 8 ) | u64( q[n - 1] );
  }
  return mix( ( h ^ w ) * k );
}

inline u64 hash_key( u64 k ) { return mix( k ); }
inline u64 hash_key( const key_slice &k ) { return hash_bytes( k.p, k.n ); }

// The arena maps' hash, for the std containers.
struct same_hash {
  std::size_t operator()( u64 k ) const { return std::size_t( mix( k ) ); }
  std::size_t operator()( const std::string &s ) const {
    return std::size_t( hash_bytes( s.data(), s.size() ) );
  }
  std::size_t operator()( std::string_view s ) const {
    return std::size_t( hash_bytes( s.data(), s.size() ) );
  }
};

// --- arena maps -----------------------------------------------------------------------------

enum class erase_mark { none, byte_array, in_entry, in_tag };

struct slot {
  u32 idx1; // entry index + 1; 0 = empty
  u32 tag;  // the hash's high 32 bits with bit 0 set; bit 0 cleared = erased (mark tag)
};

template <class K, bool Marked> struct entry_t {
  K   key;
  u32 value;
};

template <class K> struct entry_t<K, true> {
  K   key;
  u32 value;
  u8  dead; // in the padding after value
};

inline u32 slots_for( std::size_t expected, unsigned load8 ) {
  u32 cap = 8;
  while( expected * 8 > std::size_t( cap ) * load8 ) {
    cap *= 2;
  }
  return cap;
}

template <class K, erase_mark M, unsigned Load8> class index_map {
  public:
  using key                         = K;
  using entry                       = entry_t<K, M == erase_mark::in_entry>;
  static constexpr bool on_arena    = true;
  static constexpr bool can_reserve = true;
  static constexpr bool mark_bytes  = M == erase_mark::byte_array || M == erase_mark::in_tag;

  index_map( arena_ref a, std::size_t expected ) : a_( a ) {
    alloc( slots_for( expected, Load8 ) );
  }

  std::size_t size() const { return live_; }
  std::size_t capacity() const { return std::size_t( mask_ ) + 1; }
  std::size_t entries() const { return count_; }
  std::size_t structure_bytes() const {
    return capacity() * sizeof( slot ) + std::size_t( max_ ) * ( sizeof( entry ) + mark_bytes );
  }

  const u32 *find( const K &k ) const {
    const u64 h   = hash_key( k );
    const u32 tag = u32( h >> 32 ) | 1u;
    u32       i   = u32( h ) & mask_;
    for( ;; ) {
      const slot s = t_[i];
      if( s.idx1 == 0 ) {
        return nullptr;
      }
      if( s.tag == tag ) {
        const entry &e = e_[s.idx1 - 1];
        if( e.key == k ) {
          if constexpr( M == erase_mark::byte_array ) {
            if( dead_[s.idx1 - 1] ) {
              return nullptr;
            }
          } else if constexpr( M == erase_mark::in_entry ) {
            if( e.dead ) {
              return nullptr;
            }
          }
          return &e.value;
        }
      }
      i = ( i + 1 ) & mask_;
    }
  }

  void insert( const K &k, u32 v ) {
    if( count_ == max_ ) {
      grow();
    }
    const u64 h   = hash_key( k );
    const u32 tag = u32( h >> 32 ) | 1u;
    u32       i   = u32( h ) & mask_;
    for( ;; ) {
      const slot s = t_[i];
      if( s.idx1 == 0 ) {
        break;
      }
      if( s.tag == tag ) {
        entry &e = e_[s.idx1 - 1];
        if( e.key == k ) {
          if constexpr( M == erase_mark::byte_array ) {
            if( dead_[s.idx1 - 1] ) {
              dead_[s.idx1 - 1] = 0;
              ++live_;
            }
          } else if constexpr( M == erase_mark::in_entry ) {
            if( e.dead ) {
              e.dead = 0;
              ++live_;
            }
          }
          e.value = v;
          return;
        }
      }
      i = ( i + 1 ) & mask_;
    }
    append( k, v );
    t_[i] = slot{ count_, tag };
    ++live_;
  }

  bool erase( const K &k ) {
    static_assert( M != erase_mark::none, "this map has no erase" );
    const u64 h   = hash_key( k );
    const u32 tag = u32( h >> 32 ) | 1u;
    u32       i   = u32( h ) & mask_;
    for( ;; ) {
      slot &s = t_[i];
      if( s.idx1 == 0 ) {
        return false;
      }
      if( s.tag == tag ) {
        entry &e = e_[s.idx1 - 1];
        if( e.key == k ) {
          if constexpr( M == erase_mark::in_entry ) {
            if( e.dead ) {
              return false;
            }
            e.dead = 1;
          } else {
            if( dead_[s.idx1 - 1] ) {
              return false;
            }
            dead_[s.idx1 - 1] = 1;
            if constexpr( M == erase_mark::in_tag ) {
              s.tag &= ~1u;
            }
          }
          --live_;
          return true;
        }
      }
      i = ( i + 1 ) & mask_;
    }
  }

  template <class F> void each( F f ) const {
    for( u32 j = 0; j < count_; ++j ) {
      if( !is_dead( e_, dead_, j ) ) {
        f( e_[j].key, e_[j].value );
      }
    }
  }

  private:
  static bool is_dead( const entry *e, const u8 *dead, u32 j ) {
    if constexpr( M == erase_mark::in_entry ) {
      return e[j].dead != 0;
    } else if constexpr( mark_bytes ) {
      return dead[j] != 0;
    } else {
      return false;
    }
  }

  void alloc( u32 cap ) {
    t_    = static_cast<slot *>( a_.push_bytes_zeroed( cap * sizeof( slot ), alignof( slot ) ) );
    mask_ = cap - 1;
    max_  = u32( std::size_t( cap ) * Load8 / 8 );
    e_    = static_cast<entry *>( a_.push_bytes( max_ * sizeof( entry ), alignof( entry ) ) );
    if constexpr( mark_bytes ) {
      dead_ = static_cast<u8 *>( a_.push_bytes( max_, 1 ) );
    }
    count_ = 0;
  }

  // Writes entry count_ and counts it; count_ is then its idx1.
  void append( const K &k, u32 v ) {
    entry &e = e_[count_];
    e.key    = k;
    e.value  = v;
    if constexpr( M == erase_mark::in_entry ) {
      e.dead = 0;
    } else if constexpr( mark_bytes ) {
      dead_[count_] = 0;
    }
    ++count_;
  }

  // Doubles the slots and entries, or rebuilds at the same size when at most half the entries
  // are live; marked entries are dropped. The old arrays stay in the arena.
  void grow() {
    const entry *old_e     = e_;
    const u8    *old_dead  = dead_;
    const u32    old_count = count_;
    const u32    cap       = mask_ + 1;
    alloc( live_ * 2 > max_ ? cap * 2 : cap );
    for( u32 j = 0; j < old_count; ++j ) {
      if( is_dead( old_e, old_dead, j ) ) {
        continue;
      }
      const u64 h = hash_key( old_e[j].key );
      u32       i = u32( h ) & mask_;
      while( t_[i].idx1 != 0 ) {
        i = ( i + 1 ) & mask_;
      }
      append( old_e[j].key, old_e[j].value );
      t_[i] = slot{ count_, u32( h >> 32 ) | 1u };
    }
  }

  arena_ref a_;
  slot     *t_     = nullptr;
  entry    *e_     = nullptr;
  u8       *dead_  = nullptr;
  u32       mask_  = 0;
  u32       max_   = 0; // entries before the next grow
  u32       count_ = 0; // entries appended, live or marked
  u32       live_  = 0;
};

// Key and value in the slot itself; tag 0 = empty.
template <class K> struct inline_slot {
  K   key;
  u32 value;
  u32 tag;
};

template <class K, unsigned Load8> class inline_map {
  public:
  using key                         = K;
  using islot                       = inline_slot<K>;
  static constexpr bool on_arena    = true;
  static constexpr bool can_reserve = true;

  inline_map( arena_ref a, std::size_t expected ) : a_( a ) {
    alloc( slots_for( expected, Load8 ) );
  }

  std::size_t size() const { return count_; }
  std::size_t capacity() const { return std::size_t( mask_ ) + 1; }
  std::size_t entries() const { return count_; }
  std::size_t structure_bytes() const { return capacity() * sizeof( islot ); }

  const u32 *find( const K &k ) const {
    const u64 h   = hash_key( k );
    const u32 tag = u32( h >> 32 ) | 1u;
    u32       i   = u32( h ) & mask_;
    for( ;; ) {
      const islot &s = t_[i];
      if( s.tag == 0 ) {
        return nullptr;
      }
      if( s.tag == tag && s.key == k ) {
        return &s.value;
      }
      i = ( i + 1 ) & mask_;
    }
  }

  void insert( const K &k, u32 v ) {
    if( count_ == max_ ) {
      grow();
    }
    const u64 h   = hash_key( k );
    const u32 tag = u32( h >> 32 ) | 1u;
    u32       i   = u32( h ) & mask_;
    for( ;; ) {
      islot &s = t_[i];
      if( s.tag == 0 ) {
        s.key   = k;
        s.value = v;
        s.tag   = tag;
        ++count_;
        return;
      }
      if( s.tag == tag && s.key == k ) {
        s.value = v;
        return;
      }
      i = ( i + 1 ) & mask_;
    }
  }

  template <class F> void each( F f ) const {
    const u32 cap = mask_ + 1;
    for( u32 j = 0; j < cap; ++j ) {
      if( t_[j].tag != 0 ) {
        f( t_[j].key, t_[j].value );
      }
    }
  }

  private:
  void alloc( u32 cap ) {
    t_    = static_cast<islot *>( a_.push_bytes_zeroed( cap * sizeof( islot ), alignof( islot ) ) );
    mask_ = cap - 1;
    max_  = u32( std::size_t( cap ) * Load8 / 8 );
  }

  void grow() {
    const islot *old     = t_;
    const u32    old_cap = mask_ + 1;
    alloc( old_cap * 2 );
    for( u32 j = 0; j < old_cap; ++j ) {
      if( old[j].tag == 0 ) {
        continue;
      }
      u32 i = u32( hash_key( old[j].key ) ) & mask_;
      while( t_[i].tag != 0 ) {
        i = ( i + 1 ) & mask_;
      }
      t_[i] = old[j];
    }
  }

  arena_ref a_;
  islot    *t_     = nullptr;
  u32       mask_  = 0;
  u32       max_   = 0;
  u32       count_ = 0;
};

// Block layouts: the entries live in fixed blocks of 256 with a directory of block pointers, so
// growing never copies an entry, only (when it is full) the directory. With Extendible the
// slots too live in fixed blocks of 512 slots (4 KiB), found through a directory indexed by the
// top bits of the hash (extendible hashing): a block that would pass 3/4 full splits in two by
// the next hash bit, moving only its own slots; the directory doubles when a block's depth
// reaches it. Without Extendible the slot table doubles as in index_map, re-hashing the keys
// from the entries, which stay where they are. Old directories and tables stay in the arena.
const u32 entry_block_bits = 8;
const u32 slot_block_bits  = 9;

template <class K, bool Extendible> class block_map {
  public:
  using key                         = K;
  using entry                       = entry_t<K, false>;
  static constexpr bool on_arena    = true;
  static constexpr bool can_reserve = true;
  static constexpr u32  eb          = 1u << entry_block_bits;
  static constexpr u32  sb          = 1u << slot_block_bits;
  static constexpr u32  sb_max      = sb * 3 / 4;

  struct sblock {
    slot s[sb];
    u32  used;
    u32  depth; // hash bits this block's keys share
  };

  block_map( arena_ref a, std::size_t expected ) : a_( a ) {
    u32 eblocks = 1;
    while( std::size_t( eblocks ) * eb < expected ) {
      eblocks *= 2;
    }
    alloc_edir( eblocks );
    if constexpr( Extendible ) {
      u32 g = 0;
      while( ( std::size_t( 1 ) << g ) * sb_max < expected ) {
        ++g;
      }
      depth_ = g;
      dir_ =
        static_cast<sblock **>( a_.push_bytes( sizeof( sblock * ) << g, alignof( sblock * ) ) );
      for( u32 i = 0; i < ( 1u << g ); ++i ) {
        dir_[i] = new_block( g );
      }
    } else {
      alloc_table( slots_for( expected, 6 ) );
    }
  }

  std::size_t size() const { return count_; }
  std::size_t capacity() const {
    if constexpr( Extendible ) {
      return std::size_t( blocks_ ) * sb;
    } else {
      return std::size_t( mask_ ) + 1;
    }
  }
  std::size_t entries() const { return count_; }
  std::size_t structure_bytes() const {
    const std::size_t e = std::size_t( ( count_ + eb - 1 ) / eb ) * eb * sizeof( entry ) +
                          std::size_t( edir_cap_ ) * sizeof( entry * );
    if constexpr( Extendible ) {
      return e + std::size_t( blocks_ ) * sizeof( sblock ) + ( sizeof( sblock * ) << depth_ );
    } else {
      return e + capacity() * sizeof( slot );
    }
  }

  const u32 *find( const K &k ) const {
    const u64   h   = hash_key( k );
    const u32   tag = u32( h >> 32 ) | 1u;
    const slot *t;
    u32         m;
    if constexpr( Extendible ) {
      t = dir_[dir_index( tag )]->s;
      m = sb - 1;
    } else {
      t = t_;
      m = mask_;
    }
    u32 i = u32( h ) & m;
    for( ;; ) {
      const slot s = t[i];
      if( s.idx1 == 0 ) {
        return nullptr;
      }
      if( s.tag == tag ) {
        const entry &e = at( s.idx1 - 1 );
        if( e.key == k ) {
          return &e.value;
        }
      }
      i = ( i + 1 ) & m;
    }
  }

  void insert( const K &k, u32 v ) {
    const u64 h   = hash_key( k );
    const u32 tag = u32( h >> 32 ) | 1u;
    for( ;; ) {
      slot *t;
      u32   m;
      bool  room;
      if constexpr( Extendible ) {
        sblock *b = dir_[dir_index( tag )];
        t         = b->s;
        m         = sb - 1;
        room      = b->used < sb_max;
      } else {
        t    = t_;
        m    = mask_;
        room = count_ < max_;
      }
      u32 i = u32( h ) & m;
      for( ;; ) {
        const slot s = t[i];
        if( s.idx1 == 0 ) {
          break;
        }
        if( s.tag == tag ) {
          entry &e = at( s.idx1 - 1 );
          if( e.key == k ) {
            e.value = v;
            return;
          }
        }
        i = ( i + 1 ) & m;
      }
      if( room ) {
        append( k, v );
        t[i] = slot{ count_, tag };
        if constexpr( Extendible ) {
          ++dir_[dir_index( tag )]->used;
        }
        return;
      }
      if constexpr( Extendible ) {
        split( tag );
      } else {
        grow();
      }
    }
  }

  template <class F> void each( F f ) const {
    for( u32 b = 0; b * eb < count_; ++b ) {
      const entry *e = edir_[b];
      const u32    n = count_ - b * eb < eb ? count_ - b * eb : eb;
      for( u32 j = 0; j < n; ++j ) {
        f( e[j].key, e[j].value );
      }
    }
  }

  private:
  entry       &at( u32 j ) { return edir_[j >> entry_block_bits][j & ( eb - 1 )]; }
  const entry &at( u32 j ) const { return edir_[j >> entry_block_bits][j & ( eb - 1 )]; }

  u32 dir_index( u32 tag ) const { return u32( u64( tag ) >> ( 32 - depth_ ) ); }

  void alloc_edir( u32 cap ) {
    entry **d =
      static_cast<entry **>( a_.push_bytes( cap * sizeof( entry * ), alignof( entry * ) ) );
    for( u32 b = 0; b < edir_cap_; ++b ) {
      d[b] = edir_[b];
    }
    edir_     = d;
    edir_cap_ = cap;
  }

  // Writes entry count_ (a new block when it starts one) and counts it; count_ is then its idx1.
  void append( const K &k, u32 v ) {
    const u32 b = count_ >> entry_block_bits;
    if( ( count_ & ( eb - 1 ) ) == 0 ) {
      if( b == edir_cap_ ) {
        alloc_edir( edir_cap_ * 2 );
      }
      edir_[b] = static_cast<entry *>( a_.push_bytes( eb * sizeof( entry ), 64 ) );
    }
    entry &e = edir_[b][count_ & ( eb - 1 )];
    e.key    = k;
    e.value  = v;
    ++count_;
  }

  void alloc_table( u32 cap ) {
    t_    = static_cast<slot *>( a_.push_bytes_zeroed( cap * sizeof( slot ), alignof( slot ) ) );
    mask_ = cap - 1;
    max_  = u32( std::size_t( cap ) * 6 / 8 );
  }

  // Doubles the slot table; the entries stay where they are.
  void grow() {
    alloc_table( ( mask_ + 1 ) * 2 );
    for( u32 j = 0; j < count_; ++j ) {
      const u64 h = hash_key( at( j ).key );
      u32       i = u32( h ) & mask_;
      while( t_[i].idx1 != 0 ) {
        i = ( i + 1 ) & mask_;
      }
      t_[i] = slot{ j + 1, u32( h >> 32 ) | 1u };
    }
  }

  sblock *new_block( u32 depth ) {
    sblock *b = static_cast<sblock *>( a_.push_bytes_zeroed( sizeof( sblock ), 64 ) );
    b->depth  = depth;
    ++blocks_;
    return b;
  }

  // Splits the block that tag maps to: its slots go back into it or into a new block by the next
  // hash bit, and the second half of its directory range points to the new block.
  void split( u32 tag ) {
    sblock   *b = dir_[dir_index( tag )];
    const u32 d = b->depth;
    if( d == depth_ ) {
      sblock **nd = static_cast<sblock **>(
        a_.push_bytes( sizeof( sblock * ) << ( depth_ + 1 ), alignof( sblock * ) )
      );
      for( u32 i = 0; i < ( 2u << depth_ ); ++i ) {
        nd[i] = dir_[i >> 1];
      }
      dir_ = nd;
      ++depth_;
    }
    sblock *n = new_block( d + 1 );
    b->depth  = d + 1;
    slot old[sb];
    std::memcpy( old, b->s, sizeof old );
    std::memset( b->s, 0, sizeof b->s );
    b->used = 0;
    for( u32 j = 0; j < sb; ++j ) {
      if( old[j].idx1 == 0 ) {
        continue;
      }
      sblock *to = ( old[j].tag >> ( 31 - d ) ) & 1u ? n : b;
      u32     i  = u32( hash_key( at( old[j].idx1 - 1 ).key ) ) & ( sb - 1 );
      while( to->s[i].idx1 != 0 ) {
        i = ( i + 1 ) & ( sb - 1 );
      }
      to->s[i] = old[j];
      ++to->used;
    }
    const u32 span  = 1u << ( depth_ - d );
    const u32 start = dir_index( tag ) & ~( span - 1 );
    for( u32 i = start + span / 2; i < start + span; ++i ) {
      dir_[i] = n;
    }
  }

  arena_ref a_;
  entry   **edir_     = nullptr;
  u32       edir_cap_ = 0;
  u32       count_    = 0;
  slot     *t_        = nullptr; // !Extendible
  u32       mask_     = 0;
  u32       max_      = 0;
  sblock  **dir_      = nullptr; // Extendible
  u32       depth_    = 0;
  u32       blocks_   = 0;
};

// --- std containers behind the same interface -----------------------------------------------

template <class Map, bool Reserve> class std_map_of {
  public:
  using key                         = typename Map::key_type;
  static constexpr bool on_arena    = false;
  static constexpr bool can_reserve = Reserve;

  std_map_of( arena_ref, std::size_t expected ) {
    if constexpr( Reserve ) {
      if( expected > 0 ) {
        m_.reserve( expected );
      }
    } else {
      (void)expected;
    }
  }

  std::size_t size() const { return m_.size(); }
  std::size_t capacity() const { return 0; }
  std::size_t entries() const { return m_.size(); }
  std::size_t structure_bytes() const { return 0; }

  const u32 *find( const key &k ) const {
    const auto it = m_.find( k );
    if( it == m_.end() ) {
      return nullptr;
    }
    return &it->second;
  }
  void insert( const key &k, u32 v ) { m_.insert_or_assign( k, v ); }
  bool erase( const key &k ) { return m_.erase( k ) != 0; }

  template <class F> void each( F f ) const {
    for( const auto &kv : m_ ) {
      f( kv.first, kv.second );
    }
  }

  private:
  Map m_;
};

template <class K> using umap_same = std_map_of<std::unordered_map<K, u32, same_hash>, true>;
template <class K> using umap_std  = std_map_of<std::unordered_map<K, u32>, true>;
template <class K> using tree_map  = std_map_of<std::map<K, u32>, false>;

// --- key sets -------------------------------------------------------------------------------

// splitmix64 as a generator, so shuffles are the same on every compiler.
struct rng {
  u64 s;
  u64 next() { return mix( s += 0x9e3779b97f4a7c15ull ); }
  u32 below( u32 n ) { return u32( ( ( next() >> 32 ) * n ) >> 32 ); }
};

template <class T> void shuffle( std::vector<T> &v, rng &r ) {
  for( std::size_t i = v.size(); i > 1; --i ) {
    const std::size_t j = r.below( u32( i ) );
    std::swap( v[i - 1], v[j] );
  }
}

// One key representation's arrays. A key's value is its index in `ins`.
template <class R> struct sets {
  std::vector<R> ins;      // inserted, in insertion order
  std::vector<R> hit;      // ins shuffled
  std::vector<R> miss;     // never inserted, shuffled
  std::vector<R> live;     // ins without the erased quarter, in insertion order
  std::vector<R> live_q;   // live shuffled
  std::vector<R> erased_q; // the erased quarter, shuffled
};

// What each representation's sets share: the order of everything, as indices.
struct plan {
  std::size_t              n = 0;
  std::vector<std::size_t> hit, live, live_q, erased_q;
  u64                      tri_n = 0, tri_live = 0, live_orig = 0; // expected checksums

  plan( std::size_t count, rng &r ) : n( count ) {
    std::vector<std::size_t> perm( n );
    for( std::size_t i = 0; i < n; ++i ) {
      perm[i] = i;
    }
    hit = perm;
    shuffle( hit, r );
    std::vector<std::size_t> order = perm;
    shuffle( order, r );
    std::vector<u8> erased( n, 0 );
    for( std::size_t i = 0; i < n / 4; ++i ) {
      erased[order[i]] = 1;
      erased_q.push_back( order[i] );
    }
    for( std::size_t i = 0; i < n; ++i ) {
      if( !erased[i] ) {
        live.push_back( i );
        live_orig += i;
      }
    }
    live_q = live;
    shuffle( live_q, r );
    tri_n    = u64( n ) * ( n - 1 ) / 2;
    tri_live = u64( live.size() ) * ( live.size() - 1 ) / 2;
  }

  // `ins` and `missing` (n each) in a representation, to every set.
  template <class R>
  sets<R> make( const std::vector<R> &ins, std::vector<R> missing, rng &r ) const {
    sets<R> s;
    s.ins = ins;
    for( std::size_t i : hit ) {
      s.hit.push_back( ins[i] );
    }
    shuffle( missing, r );
    s.miss = missing;
    for( std::size_t i : live ) {
      s.live.push_back( ins[i] );
    }
    for( std::size_t i : live_q ) {
      s.live_q.push_back( ins[i] );
    }
    for( std::size_t i : erased_q ) {
      s.erased_q.push_back( ins[i] );
    }
    return s;
  }
};

struct u64_keys {
  plan      p;
  sets<u64> k;
};

struct str_keys {
  plan                   p;
  std::vector<char>      pool;
  sets<key_slice>        slice;
  sets<std::string>      string;
  sets<std::string_view> view;
};

inline const sets<u64>         &pick( const u64_keys &s, const u64 * ) { return s.k; }
inline const sets<key_slice>   &pick( const str_keys &s, const key_slice * ) { return s.slice; }
inline const sets<std::string> &pick( const str_keys &s, const std::string * ) { return s.string; }
inline const sets<std::string_view> &pick( const str_keys &s, const std::string_view * ) {
  return s.view;
}

// Keys mix( i ): distinct, since mix is a bijection.
u64_keys make_u64_keys( std::size_t n ) {
  rng              r{ 1 };
  u64_keys         out{ plan( n, r ), {} };
  std::vector<u64> ins( n ), missing( n );
  for( std::size_t i = 0; i < n; ++i ) {
    ins[i]     = mix( i + 1 );
    missing[i] = mix( i + 1 + n );
  }
  out.k = out.p.make( ins, missing, r );
  return out;
}

// Distinct names of 6-20 characters from [a-z0-9_], like operation names.
str_keys make_str_keys( std::size_t n ) {
  rng      r{ 2 };
  str_keys out{ plan( n, r ), {}, {}, {}, {} };
  out.pool.resize( 2 * n * 20 );
  static const char                    chars[] = "abcdefghijklmnopqrstuvwxyz0123456789_";
  std::unordered_set<std::string_view> seen;
  std::vector<key_slice>               all;
  std::size_t                          used = 0;
  while( all.size() < 2 * n ) {
    const u32 len = 6 + r.below( 15 );
    char     *p   = out.pool.data() + used;
    for( u32 i = 0; i < len; ++i ) {
      p[i] = chars[r.below( 37 )];
    }
    if( seen.insert( std::string_view( p, len ) ).second ) {
      all.push_back( key_slice{ p, len } );
      used += len;
    }
  }
  std::vector<key_slice> ins( all.begin(), all.begin() + std::ptrdiff_t( n ) );
  std::vector<key_slice> missing( all.begin() + std::ptrdiff_t( n ), all.end() );
  // One rng per representation, so all three shuffle the misses the same way.
  rng r1 = r, r2 = r, r3 = r;
  out.slice = out.p.make( ins, missing, r1 );
  std::vector<std::string>      ins_s, missing_s;
  std::vector<std::string_view> ins_v, missing_v;
  for( const key_slice &k : ins ) {
    ins_s.emplace_back( k.p, k.n );
    ins_v.emplace_back( k.p, k.n );
  }
  for( const key_slice &k : missing ) {
    missing_s.emplace_back( k.p, k.n );
    missing_v.emplace_back( k.p, k.n );
  }
  out.string = out.p.make( ins_s, missing_s, r2 );
  out.view   = out.p.make( ins_v, missing_v, r3 );
  return out;
}

// --- timed functions ------------------------------------------------------------------------

// Builds a map of n keys in a reset arena, value = index; for std maps, the destructor runs at
// the end, so the time includes freeing the nodes (an arena map's free is the next reset).
template <class M>
NOINL u64 kit_build( growing_arena &ar, const typename M::key *k, std::size_t n, bool reserve ) {
  ar.reset();
  M m( ar, reserve ? n : 0 );
  for( std::size_t i = 0; i < n; ++i ) {
    m.insert( k[i], u32( i ) );
  }
  return m.size();
}

template <class M> NOINL u64 kit_lookups( const M &m, const typename M::key *q, std::size_t n ) {
  u64 s = 0;
  for( std::size_t i = 0; i < n; ++i ) {
    const u32 *v = m.find( q[i] );
    if( v ) {
      s += *v;
    } else {
      s += 1;
    }
  }
  return s;
}

template <class M> NOINL u64 kit_iterate( const M &m ) {
  u64 s = 0;
  m.each( [&s]( const typename M::key &, u32 v ) { s += v; } );
  return s;
}

template <class M> void fill( M &m, const std::vector<typename M::key> &keys ) {
  for( std::size_t i = 0; i < keys.size(); ++i ) {
    m.insert( keys[i], u32( i ) );
  }
}

// --- timing ---------------------------------------------------------------------------------

const double no_value = -1.0;

// ns per operation of the fastest of `reps` samples; f() does `ops` operations. A sample calls
// f often enough to take at least 5 ms; the call count is measured on a warm call.
template <class F> double time_per_op( F &&f, std::size_t ops, int reps ) {
  using clock = std::chrono::steady_clock;
  sink( f() );
  const clock::time_point c0 = clock::now();
  sink( f() );
  const double first = std::chrono::duration<double, std::nano>( clock::now() - c0 ).count();
  std::size_t  calls = 1;
  if( first < 5e6 ) {
    calls = std::size_t( 5e6 / ( first > 100.0 ? first : 100.0 ) ) + 1;
  }
  double best = 1e300;
  for( int r = 0; r < reps; ++r ) {
    const clock::time_point t0 = clock::now();
    for( std::size_t c = 0; c < calls; ++c ) {
      sink( f() );
    }
    const clock::time_point t1 = clock::now();
    const double            ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count();
    best                       = ns < best ? ns : best;
  }
  return best / double( calls * ops );
}

void check( bool ok, const char *map, const char *what ) {
  if( !ok ) {
    std::printf( "FAILED: %s: %s\n", map, what );
    std::exit( 1 );
  }
}

growing_arena make_arena() { return growing_arena( 1u << 20, 16u << 20, std::size_t( 1 ) << 31 ); }

struct mem_info {
  bool        valid = false;
  std::size_t grown = 0, reserved = 0, structure = 0, slots = 0, n = 0;
};

struct churn_info {
  bool        valid   = false;
  std::size_t entries = 0, live = 0, slots = 0, arena = 0, structure = 0;
};

// Insert (growing and reserved), find hit, find miss, iterate: ns[0..4].
template <class M, class S>
void measure_main( const S &all, const char *name, int reps, double *ns, mem_info *mem ) {
  using R              = typename M::key;
  const sets<R>    &s  = pick( all, static_cast<const R *>( nullptr ) );
  const std::size_t n  = s.ins.size();
  growing_arena     ar = make_arena();
  ns[0] = time_per_op( [&] { return kit_build<M>( ar, s.ins.data(), n, false ); }, n, reps );
  ns[1] = no_value;
  if constexpr( M::can_reserve ) {
    ns[1] = time_per_op( [&] { return kit_build<M>( ar, s.ins.data(), n, true ); }, n, reps );
  }
  if( mem && M::on_arena ) {
    ar.reset();
    {
      M m( ar, 0 );
      fill( m, s.ins );
      mem->grown     = ar.pos();
      mem->structure = m.structure_bytes();
      mem->slots     = m.capacity();
    }
    ar.reset();
    {
      M m( ar, n );
      fill( m, s.ins );
      mem->reserved = ar.pos();
    }
    mem->n     = n;
    mem->valid = true;
  }
  ar.reset();
  std::unique_ptr<M> m( new M( ar, 0 ) );
  fill( *m, s.ins );
  check( m->size() == n, name, "size" );
  check( kit_lookups( *m, s.hit.data(), n ) == all.p.tri_n, name, "hits" );
  check( kit_lookups( *m, s.miss.data(), n ) == n, name, "misses" );
  check( kit_iterate( *m ) == all.p.tri_n, name, "iteration" );
  ns[2] = time_per_op( [&] { return kit_lookups( *m, s.hit.data(), n ); }, n, reps );
  ns[3] = time_per_op( [&] { return kit_lookups( *m, s.miss.data(), n ); }, n, reps );
  ns[4] = time_per_op( [&] { return kit_iterate( *m ); }, n, reps );
}

// With a quarter of the keys erased: find hit (live key), miss (erased key), miss (never
// inserted), iterate (per live element): ns[0..3].
template <class M, class S>
void measure_erased( const S &all, const char *name, int reps, double *ns ) {
  using R               = typename M::key;
  const sets<R>     &s  = pick( all, static_cast<const R *>( nullptr ) );
  const plan        &p  = all.p;
  const std::size_t  nl = s.live_q.size(), ne = s.erased_q.size();
  growing_arena      ar = make_arena();
  std::unique_ptr<M> m( new M( ar, 0 ) );
  fill( *m, s.ins );
  for( const R &k : s.erased_q ) {
    check( m->erase( k ), name, "erase" );
  }
  check( m->size() == nl, name, "size" );
  check( kit_lookups( *m, s.live_q.data(), nl ) == p.live_orig, name, "hits" );
  check( kit_lookups( *m, s.erased_q.data(), ne ) == ne, name, "erased misses" );
  check( kit_iterate( *m ) == p.live_orig, name, "iteration" );
  ns[0] = time_per_op( [&] { return kit_lookups( *m, s.live_q.data(), nl ); }, nl, reps );
  ns[1] = time_per_op( [&] { return kit_lookups( *m, s.erased_q.data(), ne ); }, ne, reps );
  ns[2] = time_per_op( [&] { return kit_lookups( *m, s.miss.data(), p.n ); }, p.n, reps );
  ns[3] = time_per_op( [&] { return kit_iterate( *m ); }, nl, reps );
}

// The same queries on a map without erase built from the live keys only.
template <class M, class S>
void measure_live_only( const S &all, const char *name, int reps, double *ns ) {
  using R               = typename M::key;
  const sets<R>     &s  = pick( all, static_cast<const R *>( nullptr ) );
  const plan        &p  = all.p;
  const std::size_t  nl = s.live_q.size(), ne = s.erased_q.size();
  growing_arena      ar = make_arena();
  std::unique_ptr<M> m( new M( ar, 0 ) );
  fill( *m, s.live );
  check( kit_lookups( *m, s.live_q.data(), nl ) == p.tri_live, name, "hits" );
  check( kit_lookups( *m, s.erased_q.data(), ne ) == ne, name, "erased misses" );
  ns[0] = time_per_op( [&] { return kit_lookups( *m, s.live_q.data(), nl ); }, nl, reps );
  ns[1] = time_per_op( [&] { return kit_lookups( *m, s.erased_q.data(), ne ); }, ne, reps );
  ns[2] = time_per_op( [&] { return kit_lookups( *m, s.miss.data(), p.n ); }, p.n, reps );
  ns[3] = time_per_op( [&] { return kit_iterate( *m ); }, nl, reps );
}

// The same queries on a map without erase holding all keys (the erased quarter would hit, so
// no erased-key column); iterate is per element of all n.
template <class M, class S>
void measure_all_keys( const S &all, const char *name, int reps, double *ns ) {
  using R               = typename M::key;
  const sets<R>     &s  = pick( all, static_cast<const R *>( nullptr ) );
  const plan        &p  = all.p;
  const std::size_t  nl = s.live_q.size();
  growing_arena      ar = make_arena();
  std::unique_ptr<M> m( new M( ar, 0 ) );
  fill( *m, s.ins );
  check( kit_lookups( *m, s.live_q.data(), nl ) == p.live_orig, name, "hits" );
  ns[0] = time_per_op( [&] { return kit_lookups( *m, s.live_q.data(), nl ); }, nl, reps );
  ns[1] = no_value;
  ns[2] = time_per_op( [&] { return kit_lookups( *m, s.miss.data(), p.n ); }, p.n, reps );
  ns[3] = time_per_op( [&] { return kit_iterate( *m ); }, p.n, reps );
}

// Insert n keys, then four rounds of: erase a quarter of the live keys, insert as many new
// ones. The live count stays n; the arena shows what the dropped marks and rebuilds cost.
template <class M, class S> void measure_churn( const S &all, const char *name, churn_info *out ) {
  using R              = typename M::key;
  const sets<R>    &s  = pick( all, static_cast<const R *>( nullptr ) );
  const std::size_t n  = s.ins.size();
  growing_arena     ar = make_arena();
  M                 m( ar, 0 );
  fill( m, s.ins );
  std::vector<R> live  = s.hit; // shuffled: erase from the front, new keys at the back
  std::size_t    front = 0, next_new = 0;
  for( int round = 0; round < 4; ++round ) {
    const std::size_t q = n / 4;
    for( std::size_t i = 0; i < q; ++i ) {
      check( m.erase( live[front + i] ), name, "churn erase" );
    }
    front += q;
    for( std::size_t i = 0; i < q; ++i ) {
      m.insert( s.miss[next_new], u32( i ) );
      live.push_back( s.miss[next_new] );
      ++next_new;
    }
  }
  check( m.size() == n, name, "churn size" );
  std::size_t found = 0;
  for( std::size_t i = front; i < live.size(); ++i ) {
    found += m.find( live[i] ) != nullptr;
  }
  check( found == n, name, "churn finds" );
  out->entries   = m.entries();
  out->live      = m.size();
  out->slots     = m.capacity();
  out->arena     = ar.pos();
  out->structure = m.structure_bytes();
  out->valid     = true;
}

// Erase and re-insert on a small map: (a)/(b) revive the entry, (c) appends a new one.
template <class M> void test_reinsert( const char *name, bool appends ) {
  growing_arena ar = make_arena();
  M             m( ar, 0 );
  for( u64 i = 0; i < 1000; ++i ) {
    m.insert( mix( i ), u32( i ) );
  }
  for( u64 i = 0; i < 1000; i += 2 ) {
    check( m.erase( mix( i ) ), name, "reinsert test: erase" );
    check( !m.erase( mix( i ) ), name, "reinsert test: erase twice" );
  }
  check( m.size() == 500, name, "reinsert test: size after erase" );
  for( u64 i = 0; i < 1000; ++i ) {
    check( ( m.find( mix( i ) ) != nullptr ) == ( i % 2 == 1 ), name, "reinsert test: find" );
  }
  for( u64 i = 0; i < 1000; i += 2 ) {
    m.insert( mix( i ), u32( i + 5000 ) );
  }
  check( m.size() == 1000, name, "reinsert test: size after re-insert" );
  for( u64 i = 0; i < 1000; ++i ) {
    const u32 *v = m.find( mix( i ) );
    check( v && *v == ( i % 2 == 0 ? i + 5000 : i ), name, "reinsert test: values" );
  }
  check( m.entries() == ( appends ? 1500u : 1000u ), name, "reinsert test: entries" );
  std::size_t seen = 0;
  m.each( [&seen]( u64, u32 ) { ++seen; } );
  check( seen == 1000, name, "reinsert test: iteration" );
}

// --- variants and tables --------------------------------------------------------------------

template <class S> struct main_variant {
  const char *name;
  void ( *run )( const S &, const char *, int, double *, mem_info * );
  bool tree = false; // std::map: left out at the largest size in kit mode
};

template <class S> struct erase_variant {
  const char *name;
  void ( *run )( const S &, const char *, int, double * );
  void ( *churn )( const S &, const char *, churn_info * );
};

void print_cell( double v ) {
  if( v < 0 ) {
    std::printf( " - |" );
  } else {
    std::printf( " %.2f |", v );
  }
}

const int runs = 3;

// Median of the runs per cell, and the largest run-to-run difference in the row.
void print_row( const char *name, const double *const r[runs], int cols ) {
  std::printf( "| %s |", name );
  double spread = 0;
  for( int c = 0; c < cols; ++c ) {
    const double a = r[0][c], b = r[1][c], d = r[2][c];
    const double lo  = a < b ? ( a < d ? a : d ) : ( b < d ? b : d );
    const double hi  = a > b ? ( a > d ? a : d ) : ( b > d ? b : d );
    const double med = a + b + d - lo - hi;
    print_cell( med );
    if( med > 0 && ( hi - lo ) / med > spread ) {
      spread = ( hi - lo ) / med;
    }
  }
  std::printf( " %.0f%% |\n", spread * 100.0 );
}

template <class S>
void run_size(
  const char *key_name, const S &keys, std::size_t key_bytes, const main_variant<S> *mv, int mc,
  const erase_variant<S> *ev, int ec, int reps, bool skip_tree
) {
  const std::size_t n = keys.p.n;
  double            mains[runs][16][5];
  double            erases[runs][16][4];
  mem_info          mem[16];
  churn_info        churn[16];
  for( int run = 0; run < runs; ++run ) {
    for( int v = 0; v < mc; ++v ) {
      if( skip_tree && mv[v].tree ) {
        continue;
      }
      mv[v].run( keys, mv[v].name, reps, mains[run][v], run == 0 ? &mem[v] : nullptr );
    }
    for( int v = 0; v < ec; ++v ) {
      ev[v].run( keys, ev[v].name, reps, erases[run][v] );
    }
  }
  for( int v = 0; v < ec; ++v ) {
    if( ev[v].churn ) {
      ev[v].churn( keys, ev[v].name, &churn[v] );
    }
  }

  std::printf( "\n### %s keys, %zu keys\n\n", key_name, n );
  std::printf(
    "ns per operation, the median of three runs; lower is better. Insert: per key, building the\n"
    "map from empty (std: including its destructor). Iterate: per element. Spread: the largest\n"
    "difference between the runs in the row, in %% of the median.\n\n"
  );
  std::printf(
    "| map | insert, growing | insert, reserved | find hit | find miss | iterate | spread |\n"
  );
  std::printf( "|---|---:|---:|---:|---:|---:|---:|\n" );
  for( int v = 0; v < mc; ++v ) {
    if( skip_tree && mv[v].tree ) {
      continue;
    }
    const double *const r[runs] = { mains[0][v], mains[1][v], mains[2][v] };
    print_row( mv[v].name, r, 5 );
  }

  std::printf(
    "\nA quarter of the keys erased (std: erased for real). ns per lookup, and per live element\n"
    "for iterate, the median of three runs; lower is better. The last two rows have no erase:\n"
    "one built from the live keys only, one holding all keys (iterate per element of all).\n\n"
  );
  std::printf(
    "| map | find hit | find miss, erased key | find miss, never inserted | iterate | spread |\n"
  );
  std::printf( "|---|---:|---:|---:|---:|---:|\n" );
  for( int v = 0; v < ec; ++v ) {
    const double *const r[runs] = { erases[0][v], erases[1][v], erases[2][v] };
    print_row( ev[v].name, r, 4 );
  }

  std::printf(
    "\nMemory of the arena maps after inserting all keys, KiB. Arena = bytes the arena handed\n"
    "out (old tables and entry arrays included); final = the last table and entry array (and\n"
    "mark bytes); live data = keys + 4-byte values (%zu bytes per key%s). Load = keys / slots.\n"
    "Lower is better for the sizes; arena / live is the factor.\n\n",
    key_bytes + 4, key_bytes == 16 ? ", the slice, not its characters" : ""
  );
  std::printf(
    "| map | slots | load | arena, growing | arena, reserved | final | live data | arena / live |\n"
  );
  std::printf( "|---|---:|---:|---:|---:|---:|---:|---:|\n" );
  const double live_kib = double( n * ( key_bytes + 4 ) ) / 1024.0;
  for( int v = 0; v < mc; ++v ) {
    if( !mem[v].valid ) {
      continue;
    }
    std::printf(
      "| %s | %zu | %.2f | %.1f | %.1f | %.1f | %.1f | %.2f |\n", mv[v].name, mem[v].slots,
      double( n ) / double( mem[v].slots ), double( mem[v].grown ) / 1024.0,
      double( mem[v].reserved ) / 1024.0, double( mem[v].structure ) / 1024.0, live_kib,
      double( mem[v].grown ) / 1024.0 / live_kib
    );
  }

  std::printf(
    "\nChurn: insert all keys, then four rounds of erasing a quarter of the live keys and\n"
    "inserting as many new ones (%zu live at the end). Entries = entries in the final array,\n"
    "live and marked; arena and final in KiB, as above; lower is better.\n\n",
    n
  );
  std::printf( "| map | entries | slots | arena | final | arena / live |\n" );
  std::printf( "|---|---:|---:|---:|---:|---:|\n" );
  for( int v = 0; v < ec; ++v ) {
    if( !churn[v].valid ) {
      continue;
    }
    std::printf(
      "| %s | %zu | %zu | %.1f | %.1f | %.2f |\n", ev[v].name, churn[v].entries, churn[v].slots,
      double( churn[v].arena ) / 1024.0, double( churn[v].structure ) / 1024.0,
      double( churn[v].arena ) / 1024.0 / live_kib
    );
  }
}

template <class K> using idx34  = index_map<K, erase_mark::none, 6>;
template <class K> using idx78  = index_map<K, erase_mark::none, 7>;
template <class K> using inl34  = inline_map<K, 6>;
template <class K> using mark_a = index_map<K, erase_mark::byte_array, 6>;
template <class K> using mark_b = index_map<K, erase_mark::in_entry, 6>;
template <class K> using mark_c = index_map<K, erase_mark::in_tag, 6>;
template <class K> using blk_e  = block_map<K, false>;
template <class K> using blk_s  = block_map<K, true>;

// The argument `kit` (the benchmark kit) runs 3 samples instead of 5 at 3,600,000 keys and
// leaves std::map out there. That halves the run (std::map alone took 31% of it), and the
// noise at that size comes from where the pages land, which three runs still show.
int main( int argc, char **argv ) {
  const bool kit = argc > 1 && std::strcmp( argv[1], "kit" ) == 0;
  std::printf( "Arena hash maps against std::unordered_map and std::map.\n" );
  if( kit ) {
    std::printf( "Kit mode: 3 samples and no std::map at 3,600,000 keys.\n" );
  }
  std::printf(
    "sizes: index slot %zu B; index entry, u64 key %zu B, string key %zu B; inline slot, u64 key\n"
    "%zu B, string key %zu B; std::string %zu B.\n",
    sizeof( slot ), sizeof( idx34<u64>::entry ), sizeof( idx34<key_slice>::entry ),
    sizeof( inline_slot<u64> ), sizeof( inline_slot<key_slice> ), sizeof( std::string )
  );

  test_reinsert<mark_a<u64>>( "mark array", false );
  test_reinsert<mark_b<u64>>( "mark entry", false );
  test_reinsert<mark_c<u64>>( "mark tag", true );

  // clang-format off
  const main_variant<u64_keys> u64_main[] = {
    { "index 3/4", measure_main<idx34<u64>, u64_keys> },
    { "index 7/8", measure_main<idx78<u64>, u64_keys> },
    { "inline 3/4", measure_main<inl34<u64>, u64_keys> },
    { "block entries", measure_main<blk_e<u64>, u64_keys> },
    { "block slots", measure_main<blk_s<u64>, u64_keys> },
    { "mark array", measure_main<mark_a<u64>, u64_keys> },
    { "mark entry", measure_main<mark_b<u64>, u64_keys> },
    { "mark tag", measure_main<mark_c<u64>, u64_keys> },
    { "std::unordered_map, same hash", measure_main<umap_same<u64>, u64_keys> },
    { "std::unordered_map, std::hash", measure_main<umap_std<u64>, u64_keys> },
    { "std::map", measure_main<tree_map<u64>, u64_keys>, true },
  };
  const erase_variant<u64_keys> u64_erase[] = {
    { "mark array", measure_erased<mark_a<u64>, u64_keys>, measure_churn<mark_a<u64>, u64_keys> },
    { "mark entry", measure_erased<mark_b<u64>, u64_keys>, measure_churn<mark_b<u64>, u64_keys> },
    { "mark tag", measure_erased<mark_c<u64>, u64_keys>, measure_churn<mark_c<u64>, u64_keys> },
    { "std::unordered_map, same hash", measure_erased<umap_same<u64>, u64_keys>, nullptr },
    { "index 3/4, live keys only", measure_live_only<idx34<u64>, u64_keys>, nullptr },
    { "index 3/4, all keys", measure_all_keys<idx34<u64>, u64_keys>, nullptr },
  };
  const main_variant<str_keys> str_main[] = {
    { "index 3/4", measure_main<idx34<key_slice>, str_keys> },
    { "index 7/8", measure_main<idx78<key_slice>, str_keys> },
    { "inline 3/4", measure_main<inl34<key_slice>, str_keys> },
    { "block entries", measure_main<blk_e<key_slice>, str_keys> },
    { "block slots", measure_main<blk_s<key_slice>, str_keys> },
    { "mark array", measure_main<mark_a<key_slice>, str_keys> },
    { "mark entry", measure_main<mark_b<key_slice>, str_keys> },
    { "mark tag", measure_main<mark_c<key_slice>, str_keys> },
    { "std::unordered_map, same hash", measure_main<umap_same<std::string>, str_keys> },
    { "std::unordered_map, std::hash", measure_main<umap_std<std::string>, str_keys> },
    { "std::unordered_map, string_view, same hash", measure_main<umap_same<std::string_view>, str_keys> },
    { "std::map", measure_main<tree_map<std::string>, str_keys>, true },
  };
  const erase_variant<str_keys> str_erase[] = {
    { "mark array", measure_erased<mark_a<key_slice>, str_keys>, measure_churn<mark_a<key_slice>, str_keys> },
    { "mark entry", measure_erased<mark_b<key_slice>, str_keys>, measure_churn<mark_b<key_slice>, str_keys> },
    { "mark tag", measure_erased<mark_c<key_slice>, str_keys>, measure_churn<mark_c<key_slice>, str_keys> },
    { "std::unordered_map, same hash", measure_erased<umap_same<std::string>, str_keys>, nullptr },
    { "index 3/4, live keys only", measure_live_only<idx34<key_slice>, str_keys>, nullptr },
    { "index 3/4, all keys", measure_all_keys<idx34<key_slice>, str_keys>, nullptr },
  };
  // clang-format on
  const int umc = int( sizeof u64_main / sizeof u64_main[0] );
  const int uec = int( sizeof u64_erase / sizeof u64_erase[0] );
  const int smc = int( sizeof str_main / sizeof str_main[0] );
  const int sec = int( sizeof str_erase / sizeof str_erase[0] );

  // 300 is the real use (names in a benchmark); 56,000 and 3,600,000 lie between 3/4 and 7/8 of
  // a power of two, so the 3/4 maps grow to twice the slots the 7/8 maps use. 3,600,000 keys take
  // well over 100 MB in every map, beyond any L3; a size whose maps are about as large as the L3
  // (900,000 keys on a 32 MB L3) times wherever the pages happen to land.
  const std::size_t sizes[] = { 300, 56000, 3600000 };
  const int         reps[]  = { 15, 9, kit ? 3 : 5 };
  for( int i = 0; i < 3; ++i ) {
    const u64_keys k = make_u64_keys( sizes[i] );
    run_size( "uint64", k, sizeof( u64 ), u64_main, umc, u64_erase, uec, reps[i], kit && i == 2 );
  }
  for( int i = 0; i < 3; ++i ) {
    const str_keys k = make_str_keys( sizes[i] );
    run_size(
      "string", k, sizeof( key_slice ), str_main, smc, str_erase, sec, reps[i], kit && i == 2
    );
  }
  return 0;
}
