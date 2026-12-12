#pragma once
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "helpers/array_helpers.inl"
#include "helpers/map_helpers.inl"
#include "str.h"

namespace styx {
  namespace col {
    // The hash of a map key. Integers, enums and pointers are mixed with splitmix64's
    // finalizer, str_slice and str with hash(). Specialise it for other key types:
    //
    //   template <> struct key_hash<my_key> {
    //     static uint64 of( const my_key &k ) { ... }
    //   };
    //
    // Keys are compared with ==.
    template <class K, class Enable = void> struct key_hash;
    template <class K>
    struct key_hash<K, typename std::enable_if<std::is_integral<K>::value>::type> {
      static uint64 of( K k ) { return helpers::mix( uint64( k ) ); }
    };
    template <class K> struct key_hash<K, typename std::enable_if<std::is_enum<K>::value>::type> {
      static uint64 of( K k ) {
        return helpers::mix( uint64( static_cast<typename std::underlying_type<K>::type>( k ) ) );
      }
    };
    template <class K> struct key_hash<K *> {
      static uint64 of( const K *k ) { return helpers::mix( uint64( std::uintptr_t( k ) ) ); }
    };
    template <> struct key_hash<str_slice> {
      STYX_FORCE_INLINE static uint64 of( str_slice k ) { return hash( k ); }
    };
    template <> struct key_hash<str> {
      STYX_FORCE_INLINE static uint64 of( str_slice k ) { return hash( k ); }
    };

    // A hash map on an arena: open addressing with linear probing over a power-of-two slot
    // table at most 3/4 full, and the entries (key, value) appended in insertion order into
    // blocks of EntriesPerBlock behind a directory. Entries never move, so a pointer to a value
    // stays valid until the arena's reset. Nothing is taken until the first insert, unless a
    // reserve is given.
    //
    // String keys are views: the map keeps the str_slice, not the characters, so they must
    // outlive it (copy them into an arena first if they don't).
    //
    // Erase marks the entry and never compacts: an erased entry stays in its block until the
    // arena's reset, and inserting its key again appends a new entry. When the slot table is
    // full, it is rebuilt from the live entries only, at most 3/8 full, which doubles it when
    // nothing was erased; the old table stays in the arena. The public fields report what
    // that leaves behind, so a caller can poll for waste and copy_live() into a fresh arena at
    // a time that suits it. The slot table is private: its growth strategy may change.
    //
    // Memory per entry: the entry itself (sizeof(entry)) plus an erased bit, in blocks of
    // EntriesPerBlock, so the last block may be mostly empty; and 8 bytes per slot, with 4/3 to
    // 8/3 slots per live entry (11 to 21 bytes). A map that grew also leaves its old slot
    // tables behind, at most as much again, so it takes sizeof(entry) + 11 to 43 bytes per
    // entry; a reserve that covers every insert leaves none. The directory adds 16 bytes per
    // block at most. The first insert takes one whole block and a 16-slot table. `bytes` says
    // what a map has taken.
    //
    // K and V must be trivially destructible. The map holds an arena_ref and must not outlive
    // a move of its arena; under STYX_MEM_CHECK it checks that the arena wasn't reset under
    // it. It can be moved, which leaves the source empty, but not copied.
    template <class K, class V, std::size_t EntriesPerBlock = 256> class hash_map {
      static_assert(
        std::is_trivially_destructible<K>::value && std::is_trivially_destructible<V>::value,
        "styx arenas never run destructors: K and V must be trivially destructible"
      );
      static_assert(
        EntriesPerBlock != 0 && ( EntriesPerBlock & ( EntriesPerBlock - 1 ) ) == 0,
        "hash_map: EntriesPerBlock must be a power of two"
      );

      public:
      struct entry {
        K key;
        V value;
      };
      struct insert_res {
        V   *value;
        bool inserted; // false: the key was there, and its value is unchanged
      };

      // Reports, all kept current in constant time.
      std::size_t count    = 0; // live entries
      std::size_t appended = 0; // entries ever appended, erased ones included
      std::size_t bytes    = 0; // bytes taken from the arena, old slot tables included (not the
                                // padding the arena adds to align them)

      // `reserve` is a hint: that many inserts won't rebuild the slot table.
      explicit hash_map( mem::arena_ref a, std::size_t reserve = 0 );
      hash_map( const hash_map & )            = delete;
      hash_map &operator=( const hash_map & ) = delete;
      hash_map( hash_map &&other ) noexcept;
      hash_map &operator=( hash_map &&other ) noexcept; // what this held stays in its arena

      V   *find( const K &k ) const; // the value of `k`, or nullptr
      bool contains( const K &k ) const { return find( k ) != nullptr; }
      // Adds `k` with `value` unless it is there; either way returns its value.
      insert_res insert( const K &k, const V &value );
      V         &operator[]( const K &k ); // the value of `k`, added value-initialised if absent
      bool       erase( const K &k );      // marks `k`'s entry erased; false if it wasn't there

      // Diagnostics: the slot table's size and how many of its slots are used (live and
      // erased). Not part of any promise.
      std::size_t slot_count() const { return table_.slots != nullptr ? table_.mask + 1 : 0; }
      std::size_t slots_used() const { return table_.used; }

      // Iteration visits the live entries in insertion order, reading the blocks in order.
      class iterator {
        public:
        iterator() = default; // the end
        explicit iterator( const hash_map *m );
        entry    &operator*() const { return e_[i_]; }
        entry    *operator->() const { return e_ + i_; }
        iterator &operator++() {
          advance();
          return *this;
        }
        bool operator==( const iterator &o ) const { return e_ == o.e_ && i_ == o.i_; }
        bool operator!=( const iterator &o ) const { return !( *this == o ); }

        private:
        void enter( std::size_t k );
        void load_word();
        void advance();

        const hash_map      *m_      = nullptr;
        entry               *e_      = nullptr; // the block's entries; null at the end
        const std::uint64_t *erased_ = nullptr; // the block's erased words
        std::uint64_t        w_      = 0;       // live bits of word j_ not visited yet
        std::size_t          i_      = 0;       // the entry in the block
        std::size_t          j_      = 0;       // the erased word
        std::size_t          n_      = 0;       // entries in the block
        std::size_t          k_      = 0;       // the block
      };
      iterator begin() const;
      iterator end() const { return iterator(); }

      private:
      struct block {
        entry         e[EntriesPerBlock];
        std::uint64_t erased[( EntriesPerBlock + 63 ) / 64]; // a set bit per erased entry
      };
      struct probe {
        std::size_t slot;  // where the key is, or the empty slot that ends its probe
        std::size_t index; // the entry's index, when found
        bool        found;
      };

      entry &at( std::size_t i ) const {
        return static_cast<block *>( dir_[i / EntriesPerBlock] )->e[i % EntriesPerBlock];
      }
      void  check() const { helpers::check_resets( arena_, table_.slots, resets_, "hash_map" ); }
      probe find_slot( const K &k ) const;
      insert_res slot_for( const K &k );
      void       add_block();
      void       take( hash_map &o );

      mem::arena_ref      arena_;
      helpers::slot_table table_   = { nullptr, 0, 0 };
      void              **dir_     = nullptr; // the entry blocks
      std::size_t         dir_cap_ = 0;
      std::size_t         resets_  = 0;
    };

    // A new map on `a` holding `m`'s live entries in the same order, with no erased entries
    // and a slot table sized for them: the way to drop what erases and growth left behind.
    template <class K, class V, std::size_t E>
    hash_map<K, V, E> copy_live( mem::arena_ref a, const hash_map<K, V, E> &m );
  } // namespace col
} // namespace styx

#include "map.inl"
