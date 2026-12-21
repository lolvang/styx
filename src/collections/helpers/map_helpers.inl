#pragma once
#include <cstddef>
#include <cstdint>
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#endif

// The hash map's slot table, kept apart from the map's template so the growth strategy can be
// swapped without touching it. A slot is 64 bits: the entry's index in the high half, its hash
// tag in the low half. Tag 0 is an empty slot. A live tag has bit 0 set; erasing clears it, so
// an erased slot never matches a lookup's tag but still continues a probe. A tag's home slot
// comes from its own bits, so rebuilding the table needs no key and no hash.

namespace styx {
  namespace col {
    namespace helpers {
      struct slot_table {
        uint64 *slots; // null before the first insert
        usize   mask;  // slot count - 1; the slot count is a power of two
        usize   used;  // slots not empty: live and erased
      };

      inline uint32 live_tag( uint64 hash ) { return uint32( hash >> 32 ) | 1u; }
      inline uint32 erased_tag( uint32 tag ) {
        const uint32 t = tag & ~1u;
        return t != 0 ? t : 2u; // never 0, which would end probes early
      }
      inline usize home_slot( uint32 tag, usize mask ) { return usize( tag >> 1 ) & mask; }

      // Whether one more slot can be used without passing 3/4 full.
      inline bool slots_have_room( const slot_table &t ) {
        return t.slots != nullptr && ( t.used + 1 ) * 4 <= ( t.mask + 1 ) * 3;
      }

      // A table with room for `live` entries at most 3/8 full (so a full table doubles), at
      // least 16 slots; the old table's live slots are placed into it and the old one is left
      // in the arena. Adds the bytes taken to `bytes`.
      inline slot_table rebuild_slots(
        mem::arena_ref a, const slot_table &old, usize live, usize *bytes
      ) {
        usize n = 16;
        while( live * 8 > n * 3 ) {
          n *= 2;
        }
        if( n > ( usize( 1 ) << 32 ) ) {
          mem::helpers::fail( "styx: hash_map: more than 2^32 slots" );
        }
        const usize size = mem::helpers::element_bytes( n, sizeof( uint64 ), "hash_map" );
        slot_table  t{ static_cast<uint64 *>( a.push_bytes_zeroed( size, 64 ) ), n - 1, 0 };
        *bytes += size;
        if( old.slots != nullptr ) {
          for( usize i = 0; i <= old.mask; ++i ) {
            const uint64 s = old.slots[i];
            if( ( s & 1u ) != 0 ) {
              usize j = home_slot( uint32( s ), t.mask );
              while( t.slots[j] != 0 ) {
                j = ( j + 1 ) & t.mask;
              }
              t.slots[j] = s;
              ++t.used;
            }
          }
        }
        return t;
      }

      // The index of the lowest set bit of w, which isn't 0.
      inline usize lowest_bit( uint64 w ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
        unsigned long bit;
        _BitScanForward64( &bit, w );
        return usize( bit );
#elif defined( __GNUC__ ) || defined( __clang__ )
        return usize( __builtin_ctzll( w ) );
#else
#error "styx: lowest_bit needs a count of trailing zero bits for this compiler"
#endif
      }

      [[noreturn]] inline void map_too_many_entries() {
        mem::helpers::fail( "styx: hash_map: more than 2^32 - 1 entries" );
      }
    } // namespace helpers
  } // namespace col
} // namespace styx
