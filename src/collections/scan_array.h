#pragma once
#include <cstddef>
#include <new>
#include <type_traits>

#include "../memory/copy.h"
#include "../memory/typed_arena.h"
#include "helpers/collections_helpers.inl"
#include "helpers/scan_array_helpers.inl"
#include "slice.h"

namespace styx {
  namespace col {
    template <class T> struct scan_array;

    // A search through a scan_array, made by its search(). It changes nothing; the array must not
    // change while it runs.
    template <class T> struct scan_search {
      const scan_array<T> *array;
      fp32                 x;
      usize                index;   // of the entry next() gave last
      usize                block;   // the block being read
      uint64               entries; // a bit for each entry of it still to give
      usize                group;   // the first of the 16 blocks being opened
      uint32               open;    // a bit for each of them still to open
      usize                ahead;   // the first block not yet looked at

      // The next entry with a key of at least x, in the array's order; nullptr after the last.
      const T *next();
    };

    // An array for finding the few entries with a key of at least some x without reading all of
    // them: the contacts that hit hard, the timers that are due. An entry's key is the fp32 it
    // starts with:
    //
    //   struct hit {
    //     fp32   speed; // the key
    //     uint32 a, b;
    //   };
    //   col::scan_array<hit> hits( arena );
    //   hits.push( hit{ 3, a, b } );
    //   col::scan_search<hit> s = hits.search( 2 );
    //   while( const hit *h = s.next() ) { ... }
    //
    // It is two arrays: the entries, in blocks of 64, and the largest key of each block. A search
    // sweeps the short one and reads only the blocks that hold something. That is fast when few
    // blocks do; when most of them do, a plain array is as good. One call of next() finds just
    // the first.
    //
    // For the smallest keys, at most x, store them with the sign changed and search for -x. A key
    // that is NaN is never found. A key rounded from an fp64 must be rounded up, and x down, for
    // none to be missed.
    //
    // It grows as block_array does: blocks from a shared arena behind a directory, so no entry
    // ever moves. pop(), clear() and a smaller resize() keep the blocks, and later pushes fill them
    // again. It takes nothing before the first push; then 64 T at a time, and 12 bytes per block
    // for the directory and the largest keys, which start with room for 16 blocks and double, the
    // old ones staying in the arena.
    //
    // Entries are read through operator[] and changed with set(), which keeps the largest key
    // right. The fields are public: many entries can also be written straight into the blocks,
    // with update_block() after. Several threads can fill one array that way, after a resize(),
    // each its own blocks.
    template <class T> struct scan_array {
      static_assert(
        std::is_trivially_copyable<T>::value && std::is_standard_layout<T>::value &&
          sizeof( T ) >= sizeof( fp32 ) && alignof( T ) >= alignof( fp32 ),
        "a scan_array's T must be a plain struct that starts with an fp32, the key"
      );
      static constexpr usize per_block = 64;

      mem::arena_ref arena;
      T            **dir;     // the blocks, each T[per_block]; null before the first push
      fp32          *largest; // the largest key of each block in use
      usize          blocks;  // blocks in use
      usize          taken;   // blocks taken from the arena: in use, then kept for reuse
      usize          dir_cap; // blocks that dir and largest have room for, a multiple of 16
      usize          count;   // entries
      usize          resets;  // the arena's reset count when the directory was first taken

      explicit scan_array( mem::arena_ref a )
      : arena( a ), dir( nullptr ), largest( nullptr ), blocks( 0 ), taken( 0 ), dir_cap( 0 ),
        count( 0 ), resets( a.reset_count() ) {}
      scan_array( const scan_array & )            = delete;
      scan_array &operator=( const scan_array & ) = delete;
      scan_array( scan_array &&other ) noexcept : arena( other.arena ) { take( other ); }
      // The old entries stay in their arena until its reset.
      scan_array &operator=( scan_array &&other ) noexcept {
        if( this != &other ) {
          arena = other.arena;
          take( other );
        }
        return *this;
      }

      // Adds one entry. Many at once are faster with push_all().
      const T *push( const T &value ) {
        if( count == taken * per_block ) {
          make_room( taken + 1, true );
        }
        return add( value );
      }
      // nullptr, changing nothing, when the arena is full.
      const T *try_push( const T &value ) {
        if( count == taken * per_block && !make_room( taken + 1, false ) ) {
          return nullptr;
        }
        return add( value );
      }
      void push_all( const T *values, usize n ) {
        reserve( count + n );
        while( n != 0 ) {
          const usize in_block = count % per_block;
          const usize left     = per_block - in_block;
          const usize now      = n < left ? n : left;
          mem::copy( dir[count / per_block] + in_block, values, now * sizeof( T ) );
          if( in_block == 0 ) {
            largest[blocks++] = helpers::no_key;
          }
          largest[blocks - 1] =
            helpers::larger_key( largest[blocks - 1], helpers::largest_key( values, now ) );
          count += now;
          values += now;
          n -= now;
        }
      }

      // Takes the blocks for n entries in all, in one piece if there are several to take.
      void reserve( usize n ) {
        helpers::check_resets( arena, dir, resets, "scan_array" );
        if( blocks_for( n ) > taken ) {
          make_room( blocks_for( n ), true );
        }
      }

      // Makes the count n. Entries added are whatever the memory held: write each one, then call
      // update_block() for each block they are in, before the next search.
      void resize( usize n ) {
        reserve( n );
        const usize old = blocks;
        const bool  cut = n < count;
        count           = n;
        blocks          = blocks_for( n );
        for( usize k = old; k < blocks; ++k ) {
          largest[k] = helpers::no_key;
        }
        if( cut && n % per_block != 0 ) {
          update_block( blocks - 1 );
        }
      }

      // Finds block k's largest key again, after its entries were written to directly.
      void update_block( usize k ) {
        const slice<T> b = block( k );
        largest[k]       = helpers::largest_key( b.data, b.count );
      }

      // Changes entry i. Reads its whole block again only when its key was the largest and became
      // smaller.
      void set( usize i, const T &value ) {
        const T     v   = value; // which may be entry i itself
        const fp32  was = helpers::key_of( ( *this )[i] ), key = helpers::key_of( v );
        const usize k         = i / per_block;
        dir[k][i % per_block] = v;
        if( key >= largest[k] ) {
          largest[k] = key;
        } else if( was == largest[k] ) {
          update_block( k );
        }
      }

      // Ends the last n entries; false, changing nothing, when fewer are there.
      bool pop( usize n = 1 ) {
        if( n > count ) {
          return false;
        }
        resize( count - n );
        return true;
      }
      void clear() {
        count  = 0;
        blocks = 0;
      }

      const T &operator[]( usize i ) const {
        helpers::check_resets( arena, dir, resets, "scan_array" );
        helpers::check_index( i, count, "scan_array" );
        return dir[i / per_block][i % per_block];
      }

      // Block k's entries: per_block of them, fewer in the last block.
      slice<T> block( usize k ) const {
        helpers::check_resets( arena, dir, resets, "scan_array" );
        helpers::check_index( k, blocks, "scan_array block" );
        return slice<T>{ dir[k], k + 1 < blocks ? per_block : count - k * per_block };
      }

      // The entries with a key of at least x, in the array's order, through next().
      scan_search<T> search( fp32 x ) const {
        helpers::check_resets( arena, dir, resets, "scan_array" );
        return scan_search<T>{ this, x, 0, 0, 0, 0, 0, 0 };
      }

      private:
      static constexpr usize blocks_for( usize n ) {
        return n / per_block + ( n % per_block != 0 ? 1 : 0 );
      }

      void take( scan_array &other ) {
        dir           = other.dir;
        largest       = other.largest;
        blocks        = other.blocks;
        taken         = other.taken;
        dir_cap       = other.dir_cap;
        count         = other.count;
        resets        = other.resets;
        other.dir     = nullptr;
        other.largest = nullptr;
        other.blocks  = 0;
        other.taken   = 0;
        other.dir_cap = 0;
        other.count   = 0;
      }

      const T *add( const T &value ) {
        helpers::check_resets( arena, dir, resets, "scan_array" );
        const usize k = count / per_block;
        const T    *e = new( dir[k] + count % per_block ) T( value );
        if( k == blocks ) {
          largest[k] = helpers::no_key;
          ++blocks;
        }
        largest[k] = helpers::larger_key( largest[k], helpers::key_of( *e ) );
        ++count;
        return e;
      }

      void *bytes( usize n, usize size, usize align, bool must ) {
        const usize all = mem::helpers::element_bytes( n, size, "scan_array" );
        return must ? arena.push_bytes( all, align ) : arena.try_push_bytes( all, align );
      }

      // Takes blocks up to `want` in all. When the arena is full: false, with nothing changed that
      // shows, or its failure if it must.
      STYX_NOINLINE bool make_room( usize want, bool must ) {
        helpers::check_resets( arena, dir, resets, "scan_array" );
        if( dir == nullptr ) {
          resets = arena.reset_count();
        }
        if( want > dir_cap ) {
          const usize twice = dir_cap * 2;
          const usize cap   = ( ( want > twice ? want : twice ) + 15 ) / 16 * 16;
          T         **d = static_cast<T **>( bytes( cap, sizeof( T * ), alignof( T * ), must ) );
          fp32       *l =
            d == nullptr ? nullptr : static_cast<fp32 *>( bytes( cap, sizeof( fp32 ), 64, must ) );
          if( l == nullptr ) {
            return false;
          }
          if( taken != 0 ) {
            mem::copy( d, dir, taken * sizeof( T * ) );
            mem::copy( l, largest, blocks * sizeof( fp32 ) );
          }
          dir     = d;
          largest = l;
          dir_cap = cap;
        }
        const usize line  = alignof( T ) < 64 ? 64 : alignof( T );
        const usize n     = want - taken;
        T          *fresh = static_cast<T *>( bytes( n, per_block * sizeof( T ), line, must ) );
        if( fresh == nullptr ) {
          return false;
        }
        for( usize i = 0; i < n; ++i ) {
          dir[taken + i] = fresh + i * per_block;
        }
        taken = want;
        return true;
      }
    };

    template <class T> inline const T *scan_search<T>::next() {
      const scan_array<T> &a = *array;
      while( entries == 0 ) {
        while( open == 0 ) {
          if( ahead >= a.blocks ) {
            return nullptr;
          }
          const usize left = a.blocks - ahead;
          open             = helpers::at_least_16( a.largest + ahead, x );
          open &= left < 16 ? ( uint32( 1 ) << left ) - 1 : 0xffffu; // the rest hold anything
          group = ahead;
          ahead += 16;
        }
        block = group + styx::helpers::lowest_bit( open );
        open &= open - 1;
        entries              = helpers::keys_at_least( a.dir[block], x );
        const usize in_block = a.count - block * a.per_block;
        if( in_block < a.per_block ) {
          entries &= ( uint64( 1 ) << in_block ) - 1;
        }
      }
      const usize i = styx::helpers::lowest_bit( entries );
      entries &= entries - 1;
      index = block * a.per_block + i;
      return a.dir[block] + i;
    }
  } // namespace col
} // namespace styx
