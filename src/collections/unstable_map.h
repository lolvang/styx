#pragma once
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "helpers/array_helpers.inl"
#include "helpers/unstable_map_helpers.inl"
#include "map.h"

namespace styx {
  namespace col {
    // A hash map of at most `cap` entries, taken from the arena at once when it is made. Erasing
    // frees the entry's place for the next insert, so entries can come and go for ever in the same
    // memory; hash_map (map.h) keeps every entry it ever had until the arena's reset.
    //
    // The price is in the name: an erase moves other entries to close the gap, so it ends every
    // pointer to a value and every iterator. Inserts move nothing. When pointers must last or the
    // number of entries has no known bound, use hash_map.
    //
    // Open addressing with linear probing over a power-of-two number of slots, at most 3/4 full,
    // the entries in the slots themselves. An erase moves each entry that probed past the gap back
    // into it, so no marks of erased entries are left and lookups never slow down with age.
    //
    // Memory: sizeof( entry ) + 4 bytes per slot, at least 4 slots, 4/3 to 8/3 slots per entry
    // of the capacity.
    //
    // Inserting into a full map is reported through STYX_MEM_FAIL, then abort; try_insert gives a
    // null value instead. Keys are hashed by key_hash and compared with ==, as hash_map's, and
    // string keys are views here too. K and V must be trivially destructible. As the arrays, it
    // holds an arena_ref and must not outlive a move of its arena, checks under STYX_MEM_CHECK that
    // the arena wasn't reset, and can be moved, which leaves the source empty, but not copied.
    template <class K, class V> struct fixed_unstable_map {
      static_assert(
        std::is_trivially_destructible<K>::value && std::is_trivially_destructible<V>::value,
        "styx arenas never run destructors: K and V must be trivially destructible"
      );

      struct entry {
        K key;
        V value;
      };
      struct insert_res {
        V   *value;    // valid until the next erase
        bool inserted; // false: the key was there, and its value is unchanged
      };

      // For reading; only the members below may change them.
      mem::arena_ref arena;
      entry         *entries; // one per slot
      uint32        *tags;    // one per slot: a part of the key's hash, 0 in an empty slot
      usize          count;
      usize          cap;
      usize          mask;   // the number of slots - 1
      usize          resets; // the arena's reset count when the memory was taken

      fixed_unstable_map( mem::arena_ref a, usize capacity );
      fixed_unstable_map( const fixed_unstable_map & )            = delete;
      fixed_unstable_map &operator=( const fixed_unstable_map & ) = delete;
      fixed_unstable_map( fixed_unstable_map &&other ) noexcept;
      // What this held stays in its arena until its reset.
      fixed_unstable_map &operator=( fixed_unstable_map &&other ) noexcept;

      V   *find( const K &k ) const; // the value of `k`, or nullptr
      bool contains( const K &k ) const { return find( k ) != nullptr; }
      // Adds `k` with `value` unless it is there; either way returns its value.
      insert_res insert( const K &k, const V &value );
      insert_res try_insert( const K &k, const V &value ); // a null value when it doesn't fit
      V         &operator[]( const K &k ); // the value of `k`, added value-initialised if absent
      bool       erase( const K &k );      // false if it wasn't there; moves other entries
      void       clear();                  // erases every entry, in time linear in the slots

      // Iteration visits the entries slot by slot: in no useful order, and in time linear in the
      // slots. It must not erase or insert.
      struct iterator {
        const fixed_unstable_map *map;
        usize                     slot;

        entry    &operator*() const { return map->entries[slot]; }
        entry    *operator->() const { return map->entries + slot; }
        iterator &operator++() {
          slot = map->live_from( slot + 1 );
          return *this;
        }
        bool operator==( const iterator &o ) const { return slot == o.slot; }
        bool operator!=( const iterator &o ) const { return slot != o.slot; }
      };
      iterator begin() const { return iterator{ this, live_from( 0 ) }; }
      iterator end() const { return iterator{ this, slots() }; }

      private:
      usize slots() const { return tags != nullptr ? mask + 1 : 0; }
      usize live_from( usize slot ) const; // the first slot in use from this one on, or slots()
      void  check() const { helpers::check_resets( arena, tags, resets, "fixed_unstable_map" ); }
      usize slot_of( const K &k, uint32 tag ) const;
      insert_res place_for( const K &k );
      void       take( fixed_unstable_map &other );
    };
  } // namespace col
} // namespace styx

#include "unstable_map.inl"
