#pragma once
#include <cmath> // INFINITY
#include <cstddef>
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
      fp32                 least, most;
      usize                index;   // of the entry next() gave last
      usize                block;   // the block being read
      uint64               entries; // a bit for each entry of it still to give
      usize                group;   // the first of the 16 blocks being opened
      uint32               open;    // a bit for each of them still to open
      usize                ahead;   // the first block not yet looked at

      // The next entry with a key from least to most, in the array's order; nullptr after the last.
      const T *next();
    };

    // An array for finding the few entries with a key in some range without reading all of them:
    // the contacts that hit hard, the timers that are due. An entry's key is the fp32 it starts
    // with:
    //
    //   struct hit {
    //     fp32   speed; // the key
    //     uint32 a, b;
    //   };
    //   col::scan_array<hit> hits( arena );
    //   hits.push( hit{ 3, a, b } );
    //   col::scan_search<hit> s = hits.search( 2 ); // at least 2; ( 2, 5 ) for 2 to 5
    //   while( const hit *h = s.next() ) { ... }
    //
    // It is the entries, in blocks of 64, and the largest and smallest key of each block. A search
    // sweeps those and reads only the blocks that may hold something. That is fast when few blocks
    // do: for the largest or the smallest keys, and for any others when neighbours are alike. When
    // most blocks do, as for a middle range of keys in no order, a plain array is as good. One call
    // of next() finds just the first.
    //
    // A key that is NaN is never found. Keys rounded from fp64 can fall just outside a range whose
    // ends were rounded too: round the ends outwards, for none to be missed.
    //
    // It grows as block_array does: blocks from a shared arena behind a directory, so no entry
    // ever moves. pop(), clear() and a smaller resize() keep the blocks, and later pushes fill them
    // again. It takes nothing before the first push; then 64 T at a time, and 16 bytes per block
    // for the directory and the largest and smallest keys, which start with room for 16 blocks and
    // double, the old ones staying in the arena.
    //
    // Entries are read through operator[] and changed with set(), which keeps its block's
    // largest and smallest key right. The fields are public: many entries can also be written
    // straight into the blocks, with update_block() after. Several threads can fill one array that
    // way, after a resize(), each its own blocks.
    template <class T> struct scan_array {
      static_assert(
        std::is_trivially_copyable<T>::value && std::is_standard_layout<T>::value &&
          sizeof( T ) >= sizeof( fp32 ) && alignof( T ) >= alignof( fp32 ),
        "a scan_array's T must be a plain struct that starts with an fp32, the key"
      );
      static constexpr usize per_block = 64;

      mem::arena_ref arena;
      T            **dir;      // the blocks, each T[per_block]; null before the first push
      fp32          *largest;  // the largest key of each block in use
      fp32          *smallest; // and the smallest
      usize          blocks;   // blocks in use
      usize          taken;    // blocks taken from the arena: in use, then kept for reuse
      usize          dir_cap;  // blocks that those three have room for, a multiple of 16
      usize          count;    // entries
      usize          resets;   // the arena's reset count when the directory was first taken

      explicit scan_array( mem::arena_ref a )
      : arena( a ), dir( nullptr ), largest( nullptr ), smallest( nullptr ), blocks( 0 ),
        taken( 0 ), dir_cap( 0 ), count( 0 ), resets( a.reset_count() ) {}
      scan_array( const scan_array & )            = delete;
      scan_array &operator=( const scan_array & ) = delete;
      scan_array( scan_array &&other ) noexcept : arena( other.arena ) { take( other ); }
      // The old entries stay in their arena until its reset.
      scan_array &operator=( scan_array &&other ) noexcept;

      // Adds one entry. Many at once are faster with push_all().
      const T *push( const T &value );
      // nullptr, changing nothing, when the arena is full.
      const T *try_push( const T &value );
      void     push_all( const T *values, usize n );

      // Takes the blocks for n entries in all, in one piece if there are several to take.
      void reserve( usize n );

      // Makes the count n. Entries added are whatever the memory held: write each one, then call
      // update_block() for each block they are in, before the next search.
      void resize( usize n );

      // Finds block k's largest and smallest key again, after its entries were written to directly.
      void update_block( usize k );

      // Changes entry i. Reads its whole block again only when its key was the largest or
      // the smallest and isn't any more.
      void set( usize i, const T &value );

      // Ends the last n entries; false, changing nothing, when fewer are there.
      bool pop( usize n = 1 );
      void clear();

      const T &operator[]( usize i ) const;

      // Block k's entries: per_block of them, fewer in the last block.
      slice<T> block( usize k ) const;

      // The entries with a key of at least x, in the array's order, through next().
      scan_search<T> search( fp32 x ) const { return search( x, INFINITY ); }

      // Those with a key from least to most, both included. search( -INFINITY, x ) gives all of at
      // most x.
      scan_search<T> search( fp32 least, fp32 most ) const;

      private:
      static constexpr usize blocks_for( usize n );
      helpers::key_range     range_of_block( usize k ) const;
      void                   keep_range( usize k, helpers::key_range r );
      void                   take( scan_array &other );
      const T               *add( const T &value );
      void                  *bytes( usize n, usize size, usize align, bool must );

      // Takes blocks up to `want` in all. When the arena is full: false, with nothing changed that
      // shows, or its failure if it must.
      bool make_room( usize want, bool must );
    };
  } // namespace col
} // namespace styx

#include "scan_array.inl"
