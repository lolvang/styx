#pragma once
#include <cstddef>
#include <cstdint>
#include <new>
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
      static uint64 of( str_slice k ) { return hash( k ); }
    };
    template <> struct key_hash<str> {
      static uint64 of( str_slice k ) { return hash( k ); }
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
      explicit hash_map( mem::arena_ref a, std::size_t reserve = 0 )
      : arena_( a ), resets_( a.reset_count() ) {
        if( reserve != 0 ) {
          // A table at most 3/8 full for half the reserve is at most 3/4 full for all of it.
          table_ = helpers::rebuild_slots( arena_, table_, ( reserve + 1 ) / 2, &bytes );
        }
      }
      hash_map( const hash_map & )            = delete;
      hash_map &operator=( const hash_map & ) = delete;
      hash_map( hash_map &&other ) noexcept : arena_( other.arena_ ) { take( other ); }
      hash_map &operator=( hash_map &&other ) noexcept { // what this held stays in its arena
        if( this != &other ) {
          take( other );
        }
        return *this;
      }

      // The value of `k`, or nullptr.
      V *find( const K &k ) const {
        check();
        if( table_.slots == nullptr ) {
          return nullptr;
        }
        // The probe written out rather than through find_slot: MSVC keeps it tighter.
        const std::uint32_t tag = helpers::live_tag( key_hash<K>::of( k ) );
        std::size_t         i   = helpers::home_slot( tag, table_.mask );
        for( ;; ) {
          const std::uint64_t s = table_.slots[i];
          if( std::uint32_t( s ) == tag ) {
            entry &e = at( std::size_t( s >> 32 ) );
            if( e.key == k ) {
              return &e.value;
            }
          } else if( s == 0 ) {
            return nullptr;
          }
          i = ( i + 1 ) & table_.mask;
        }
      }
      bool contains( const K &k ) const { return find( k ) != nullptr; }

      // Adds `k` with `value` unless it is there; either way returns its value.
      insert_res insert( const K &k, const V &value ) {
        const insert_res r = slot_for( k );
        if( r.inserted ) {
          new( r.value ) V( value );
        }
        return r;
      }
      // The value of `k`, added value-initialised if it isn't there.
      V &operator[]( const K &k ) {
        const insert_res r = slot_for( k );
        if( r.inserted ) {
          new( r.value ) V();
        }
        return *r.value;
      }

      // Marks `k`'s entry erased; false if it wasn't there.
      bool erase( const K &k ) {
        check();
        if( table_.slots == nullptr ) {
          return false;
        }
        const probe p = find_slot( k );
        if( !p.found ) {
          return false;
        }
        const std::uint64_t s = table_.slots[p.slot];
        table_.slots[p.slot] =
          ( s & ~std::uint64_t( 0xffffffffu ) ) | helpers::erased_tag( std::uint32_t( s ) );
        const std::size_t off = p.index % EntriesPerBlock;
        static_cast<block *>( dir_[p.index / EntriesPerBlock] )->erased[off / 64] |=
          std::uint64_t( 1 ) << ( off % 64 );
        --count;
        return true;
      }

      // Diagnostics: the slot table's size and how many of its slots are used (live and
      // erased). Not part of any promise.
      std::size_t slot_count() const { return table_.slots != nullptr ? table_.mask + 1 : 0; }
      std::size_t slots_used() const { return table_.used; }

      // Iteration visits the live entries in insertion order, reading the blocks in order.
      class iterator {
        public:
        iterator()
        : m_( nullptr ), e_( nullptr ), erased_( nullptr ), w_( 0 ), i_( 0 ), j_( 0 ), n_( 0 ),
          k_( 0 ) {}
        explicit iterator( const hash_map *m )
        : m_( m ), e_( nullptr ), erased_( nullptr ), w_( 0 ), i_( 0 ), j_( 0 ), n_( 0 ), k_( 0 ) {
          if( m->appended != 0 ) {
            enter( 0 );
            advance();
          }
        }
        entry    &operator*() const { return e_[i_]; }
        entry    *operator->() const { return e_ + i_; }
        iterator &operator++() {
          advance();
          return *this;
        }
        bool operator==( const iterator &o ) const { return e_ == o.e_ && i_ == o.i_; }
        bool operator!=( const iterator &o ) const { return !( *this == o ); }

        private:
        // The live entries of a block are the clear bits of its erased words. w_ holds the live
        // bits of word j_ not visited yet; each step takes its lowest bit, so a random pattern
        // of erased entries costs no mispredicted branch per entry.
        void enter( std::size_t k ) {
          block            *b    = static_cast<block *>( m_->dir_[k] );
          const std::size_t left = m_->appended - k * EntriesPerBlock;
          k_                     = k;
          e_                     = b->e;
          erased_                = b->erased;
          n_                     = left < EntriesPerBlock ? left : EntriesPerBlock;
          j_                     = 0;
          load_word();
        }
        void load_word() {
          std::uint64_t     w    = ~erased_[j_];
          const std::size_t rest = n_ - j_ * 64;
          if( rest < 64 ) {
            w &= ( std::uint64_t( 1 ) << rest ) - 1;
          }
          w_ = w;
        }
        // On to the next live entry, or to the end (e_ null).
        void advance() {
          while( w_ == 0 ) {
            ++j_;
            if( j_ * 64 < n_ ) {
              load_word();
            } else if( ( k_ + 1 ) * EntriesPerBlock < m_->appended ) {
              enter( k_ + 1 );
            } else {
              e_ = nullptr;
              i_ = 0;
              return;
            }
          }
          i_ = j_ * 64 + helpers::lowest_bit( w_ );
          w_ &= w_ - 1;
        }
        const hash_map      *m_;
        entry               *e_;
        const std::uint64_t *erased_;
        std::uint64_t        w_; // live bits of word j_ not visited yet
        std::size_t          i_; // the entry in the block
        std::size_t          j_; // the erased word
        std::size_t          n_; // entries in the block
        std::size_t          k_; // the block
      };
      iterator begin() const {
        check();
        return iterator( this );
      }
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
      void check() const { helpers::check_resets( arena_, table_.slots, resets_, "hash_map" ); }

      probe find_slot( const K &k ) const {
        const std::uint32_t tag = helpers::live_tag( key_hash<K>::of( k ) );
        std::size_t         i   = helpers::home_slot( tag, table_.mask );
        for( ;; ) {
          const std::uint64_t s = table_.slots[i];
          if( s == 0 ) {
            return probe{ i, 0, false };
          }
          if( std::uint32_t( s ) == tag ) {
            const std::size_t index = std::size_t( s >> 32 );
            if( at( index ).key == k ) {
              return probe{ i, index, true };
            }
          }
          i = ( i + 1 ) & table_.mask;
        }
      }

      // The value slot of `k`: its own if it is there, else a new entry with the key set and
      // the value not yet constructed.
      insert_res slot_for( const K &k ) {
        check();
        if( table_.slots == nullptr ) {
          resets_ = arena_.reset_count();
        }
        if( !helpers::slots_have_room( table_ ) ) {
          table_ = helpers::rebuild_slots( arena_, table_, count, &bytes );
        }
        const probe p = find_slot( k );
        if( p.found ) {
          return insert_res{ &at( p.index ).value, false };
        }
        const std::size_t index = appended;
        if( index % EntriesPerBlock == 0 ) {
          add_block();
        }
        entry &e = at( index );
        new( &e.key ) K( k );
        table_.slots[p.slot] =
          ( std::uint64_t( index ) << 32 ) | helpers::live_tag( key_hash<K>::of( k ) );
        ++table_.used;
        ++appended;
        ++count;
        return insert_res{ &e.value, true };
      }

      void add_block() {
        if( appended >= 0xffffffffu ) {
          helpers::map_too_many_entries();
        }
        const std::size_t        n = appended / EntriesPerBlock;
        const helpers::directory d =
          helpers::grow_directory( arena_, dir_, n, dir_cap_, "hash_map" );
        if( d.blocks != dir_ ) {
          bytes += d.cap * sizeof( void * );
        }
        dir_     = d.blocks;
        dir_cap_ = d.cap;
        dir_[n]  = arena_.push_bytes_zeroed(
          sizeof( block ), alignof( block ) > 64 ? alignof( block ) : 64
        );
        bytes += sizeof( block );
      }

      void take( hash_map &o ) {
        count      = o.count;
        appended   = o.appended;
        bytes      = o.bytes;
        arena_     = o.arena_;
        table_     = o.table_;
        dir_       = o.dir_;
        dir_cap_   = o.dir_cap_;
        resets_    = o.resets_;
        o.count    = 0;
        o.appended = 0;
        o.bytes    = 0;
        o.table_   = helpers::slot_table{ nullptr, 0, 0 };
        o.dir_     = nullptr;
        o.dir_cap_ = 0;
      }

      mem::arena_ref      arena_;
      helpers::slot_table table_   = { nullptr, 0, 0 };
      void              **dir_     = nullptr; // the entry blocks
      std::size_t         dir_cap_ = 0;
      std::size_t         resets_  = 0;
    };

    // A new map on `a` holding `m`'s live entries in the same order, with no erased entries
    // and a slot table sized for them: the way to drop what erases and growth left behind.
    template <class K, class V, std::size_t E>
    hash_map<K, V, E> copy_live( mem::arena_ref a, const hash_map<K, V, E> &m ) {
      hash_map<K, V, E> r( a, m.count );
      for( const typename hash_map<K, V, E>::entry &e : m ) {
        r.insert( e.key, e.value );
      }
      return r;
    }
  } // namespace col
} // namespace styx
