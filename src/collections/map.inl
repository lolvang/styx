#pragma once
#include <cstddef>
#include <cstdint>
#include <new>

namespace styx {
  namespace col {
    template <class K, class V, usize E>
    hash_map<K, V, E>::hash_map( mem::arena_ref a, usize reserve )
    : arena_( a ), resets_( a.reset_count() ) {
      if( reserve != 0 ) {
        // A table at most 3/8 full for half the reserve is at most 3/4 full for all of it.
        table_ = helpers::rebuild_slots( arena_, table_, ( reserve + 1 ) / 2, &bytes );
      }
    }

    template <class K, class V, usize E>
    hash_map<K, V, E>::hash_map( hash_map &&other ) noexcept : arena_( other.arena_ ) {
      take( other );
    }

    template <class K, class V, usize E>
    hash_map<K, V, E> &hash_map<K, V, E>::operator=( hash_map &&other ) noexcept {
      if( this != &other ) {
        take( other );
      }
      return *this;
    }

    template <class K, class V, usize E> V *hash_map<K, V, E>::find( const K &k ) const {
      check();
      if( table_.slots == nullptr ) {
        return nullptr;
      }
      // The probe written out rather than through find_slot: MSVC keeps it tighter.
      const uint32 tag = helpers::live_tag( key_hash<K>::of( k ) );
      usize        i   = helpers::home_slot( tag, table_.mask );
      for( ;; ) {
        const uint64 s = table_.slots[i];
        if( uint32( s ) == tag ) {
          entry &e = at( usize( s >> 32 ) );
          if( e.key == k ) {
            return &e.value;
          }
        } else if( s == 0 ) {
          return nullptr;
        }
        i = ( i + 1 ) & table_.mask;
      }
    }

    template <class K, class V, usize E>
    typename hash_map<K, V, E>::insert_res hash_map<K, V, E>::insert( const K &k, const V &value ) {
      const insert_res r = slot_for( k );
      if( r.inserted ) {
        new( r.value ) V( value );
      }
      return r;
    }

    template <class K, class V, usize E> V &hash_map<K, V, E>::operator[]( const K &k ) {
      const insert_res r = slot_for( k );
      if( r.inserted ) {
        new( r.value ) V();
      }
      return *r.value;
    }

    template <class K, class V, usize E> bool hash_map<K, V, E>::erase( const K &k ) {
      check();
      if( table_.slots == nullptr ) {
        return false;
      }
      const probe p = find_slot( k, helpers::live_tag( key_hash<K>::of( k ) ) );
      if( !p.found ) {
        return false;
      }
      const uint64 s       = table_.slots[p.slot];
      table_.slots[p.slot] = ( s & ~uint64( 0xffffffffu ) ) | helpers::erased_tag( uint32( s ) );
      const usize off      = p.index % E;
      static_cast<block *>( dir_[p.index / E] )->erased[off / 64] |= uint64( 1 ) << ( off % 64 );
      --count;
      return true;
    }

    template <class K, class V, usize E>
    typename hash_map<K, V, E>::iterator hash_map<K, V, E>::begin() const {
      check();
      return iterator( this );
    }

    // --- iteration ----------------------------------------------------------------------------

    // The live entries of a block are the clear bits of its erased words. w_ holds the live bits
    // of word j_ not visited yet; each step takes its lowest bit, so a random pattern of erased
    // entries costs no mispredicted branch per entry.

    template <class K, class V, usize E>
    hash_map<K, V, E>::iterator::iterator( const hash_map *m ) : m_( m ) {
      if( m->appended != 0 ) {
        enter( 0 );
        advance();
      }
    }

    template <class K, class V, usize E> void hash_map<K, V, E>::iterator::enter( usize k ) {
      block      *b    = static_cast<block *>( m_->dir_[k] );
      const usize left = m_->appended - k * E;
      k_               = k;
      e_               = b->e;
      erased_          = b->erased;
      n_               = left < E ? left : E;
      j_               = 0;
      load_word();
    }

    template <class K, class V, usize E> void hash_map<K, V, E>::iterator::load_word() {
      uint64      w    = ~erased_[j_];
      const usize rest = n_ - j_ * 64;
      if( rest < 64 ) {
        w &= ( uint64( 1 ) << rest ) - 1;
      }
      w_ = w;
    }

    // On to the next live entry, or to the end (e_ null). Forced inline: MSVC otherwise calls it
    // per entry with the iterator in memory.
    template <class K, class V, usize E>
    STYX_FORCE_INLINE void hash_map<K, V, E>::iterator::advance() {
      while( w_ == 0 ) {
        ++j_;
        if( j_ * 64 < n_ ) {
          load_word();
        } else if( ( k_ + 1 ) * E < m_->appended ) {
          enter( k_ + 1 );
        } else {
          e_ = nullptr;
          i_ = 0;
          return;
        }
      }
      i_ = j_ * 64 + styx::helpers::lowest_bit( w_ );
      w_ &= w_ - 1;
    }

    // --- private --------------------------------------------------------------------------------

    template <class K, class V, usize E>
    typename hash_map<K, V, E>::probe hash_map<K, V, E>::find_slot( const K &k, uint32 tag ) const {
      usize i = helpers::home_slot( tag, table_.mask );
      for( ;; ) {
        const uint64 s = table_.slots[i];
        if( s == 0 ) {
          return probe{ i, 0, false };
        }
        if( uint32( s ) == tag ) {
          const usize index = usize( s >> 32 );
          if( at( index ).key == k ) {
            return probe{ i, index, true };
          }
        }
        i = ( i + 1 ) & table_.mask;
      }
    }

    // The value slot of `k`: its own if it is there, else a new entry with the key set and the
    // value not yet constructed.
    template <class K, class V, usize E>
    typename hash_map<K, V, E>::insert_res hash_map<K, V, E>::slot_for( const K &k ) {
      check();
      const uint32 tag = helpers::live_tag( key_hash<K>::of( k ) );
      probe        p   = { 0, 0, false };
      if( table_.slots == nullptr ) {
        resets_ = arena_.reset_count();
      } else {
        p = find_slot( k, tag );
        if( p.found ) {
          return insert_res{ &at( p.index ).value, false };
        }
      }
      if( !helpers::slots_have_room( table_ ) ) {
        table_ = helpers::rebuild_slots( arena_, table_, count, &bytes );
        p.slot = helpers::empty_slot( table_, tag );
      }
      const usize index = appended;
      if( index % E == 0 ) {
        add_block();
      }
      entry &e = at( index );
      new( &e.key ) K( k );
      table_.slots[p.slot] = ( uint64( index ) << 32 ) | tag;
      ++table_.used;
      ++appended;
      ++count;
      return insert_res{ &e.value, true };
    }

    template <class K, class V, usize E> void hash_map<K, V, E>::add_block() {
      if( appended >= 0xffffffffu ) {
        helpers::map_too_many_entries();
      }
      const usize              n = appended / E;
      const helpers::directory d = helpers::grow_directory( arena_, dir_, n, dir_cap_, "hash_map" );
      if( d.blocks != dir_ ) {
        bytes += d.cap * sizeof( void * );
      }
      dir_     = d.blocks;
      dir_cap_ = d.cap;
      dir_[n] =
        arena_.push_bytes_zeroed( sizeof( block ), alignof( block ) > 64 ? alignof( block ) : 64 );
      bytes += sizeof( block );
    }

    template <class K, class V, usize E> void hash_map<K, V, E>::take( hash_map &o ) {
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

    template <class K, class V, usize E>
    hash_map<K, V, E> copy_live( mem::arena_ref a, const hash_map<K, V, E> &m ) {
      hash_map<K, V, E> r( a, m.count );
      for( const typename hash_map<K, V, E>::entry &e : m ) {
        r.insert( e.key, e.value );
      }
      return r;
    }
  } // namespace col
} // namespace styx
