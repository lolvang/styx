#pragma once
#include <new>

namespace styx {
  namespace col {
    template <class K, class V>
    fixed_unstable_map<K, V>::fixed_unstable_map( mem::arena_ref a, usize capacity )
    : arena( a ), entries( nullptr ), tags( nullptr ), count( 0 ), cap( capacity ),
      mask( helpers::unstable_map_slots( capacity ) - 1 ), resets( a.reset_count() ) {
      const usize n = mask + 1;
      entries       = static_cast<entry *>( a.push_bytes(
        mem::helpers::element_bytes( n, sizeof( entry ), "fixed_unstable_map" ), alignof( entry )
      ) );
      tags =
        static_cast<uint32 *>( a.push_bytes_zeroed( n * sizeof( uint32 ), alignof( uint32 ) ) );
    }

    template <class K, class V>
    fixed_unstable_map<K, V>::fixed_unstable_map( fixed_unstable_map &&other ) noexcept
    : arena( other.arena ), entries( other.entries ), tags( other.tags ), count( other.count ),
      cap( other.cap ), mask( other.mask ), resets( other.resets ) {
      other.empty();
    }

    template <class K, class V>
    fixed_unstable_map<K, V> &fixed_unstable_map<K, V>::operator=(
      fixed_unstable_map &&other
    ) noexcept {
      if( this != &other ) {
        arena   = other.arena;
        entries = other.entries;
        tags    = other.tags;
        count   = other.count;
        cap     = other.cap;
        mask    = other.mask;
        resets  = other.resets;
        other.empty();
      }
      return *this;
    }

    template <class K, class V> V *fixed_unstable_map<K, V>::find( const K &k ) const {
      check();
      if( count == 0 ) {
        return nullptr;
      }
      const usize i = slot_of( k, helpers::live_tag( key_hash<K>::of( k ) ) );
      return tags[i] != 0 ? &entries[i].value : nullptr;
    }

    template <class K, class V>
    typename fixed_unstable_map<K, V>::insert_res fixed_unstable_map<K, V>::try_insert(
      const K &k, const V &value
    ) {
      const insert_res r = place_for( k );
      if( r.inserted ) {
        new( r.value ) V( value );
      }
      return r;
    }

    template <class K, class V>
    typename fixed_unstable_map<K, V>::insert_res fixed_unstable_map<K, V>::insert(
      const K &k, const V &value
    ) {
      const insert_res r = try_insert( k, value );
      if( r.value == nullptr ) {
        helpers::unstable_map_full( cap );
      }
      return r;
    }

    template <class K, class V> V &fixed_unstable_map<K, V>::operator[]( const K &k ) {
      const insert_res r = place_for( k );
      if( r.value == nullptr ) {
        helpers::unstable_map_full( cap );
      }
      if( r.inserted ) {
        new( r.value ) V();
      }
      return *r.value;
    }

    template <class K, class V> bool fixed_unstable_map<K, V>::erase( const K &k ) {
      check();
      if( count == 0 ) {
        return false;
      }
      usize gap = slot_of( k, helpers::live_tag( key_hash<K>::of( k ) ) );
      if( tags[gap] == 0 ) {
        return false;
      }
      // Each entry from the gap to the next empty slot moves into the gap, unless its home slot
      // lies after it: a lookup of it would then no longer pass there.
      for( usize i = ( gap + 1 ) & mask; tags[i] != 0; i = ( i + 1 ) & mask ) {
        const usize home = helpers::home_slot( tags[i], mask );
        if( ( ( i - home ) & mask ) >= ( ( i - gap ) & mask ) ) {
          new( entries + gap ) entry( entries[i] );
          tags[gap] = tags[i];
          gap       = i;
        }
      }
      tags[gap] = 0;
      --count;
      return true;
    }

    template <class K, class V> void fixed_unstable_map<K, V>::clear() {
      check();
      const usize n = slots();
      for( usize i = 0; i < n; ++i ) {
        tags[i] = 0;
      }
      count = 0;
    }

    // --- private --------------------------------------------------------------------------------

    template <class K, class V> usize fixed_unstable_map<K, V>::live_from( usize slot ) const {
      const usize n = slots();
      while( slot < n && tags[slot] == 0 ) {
        ++slot;
      }
      return slot;
    }

    // The slot that holds `k`, or the empty one that ends its probe. There is always an empty one,
    // as at most 3/4 are used.
    template <class K, class V>
    usize fixed_unstable_map<K, V>::slot_of( const K &k, uint32 tag ) const {
      usize i = helpers::home_slot( tag, mask );
      while( tags[i] != 0 && !( tags[i] == tag && entries[i].key == k ) ) {
        i = ( i + 1 ) & mask;
      }
      return i;
    }

    // The value slot of `k`: its own if it is there, else a new entry with the key set and the
    // value not yet constructed; null when the map is full.
    template <class K, class V>
    typename fixed_unstable_map<K, V>::insert_res fixed_unstable_map<K, V>::place_for(
      const K &k
    ) {
      check();
      if( tags == nullptr ) {
        return insert_res{ nullptr, false };
      }
      const uint32 tag = helpers::live_tag( key_hash<K>::of( k ) );
      const usize  i   = slot_of( k, tag );
      if( tags[i] != 0 ) {
        return insert_res{ &entries[i].value, false };
      }
      if( count == cap ) {
        return insert_res{ nullptr, false };
      }
      new( &entries[i].key ) K( k );
      tags[i] = tag;
      ++count;
      return insert_res{ &entries[i].value, true };
    }

    template <class K, class V> void fixed_unstable_map<K, V>::empty() {
      entries = nullptr;
      tags    = nullptr;
      count   = 0;
      cap     = 0;
      mask    = 0;
    }
  } // namespace col
} // namespace styx
