#pragma once
#include <cstddef>
#include <new>
#include <type_traits>

#include "helpers/array_helpers.inl"
#include "slice.h"

namespace styx {
  namespace col {
    // Arrays come in three kinds, by how they may grow (none ever moves an element, so pointers
    // to elements stay valid until the arena's reset):
    //
    //   fixed_array<T>               its capacity is given when it is made and never grows, so
    //                                many can share one arena; its data is one slice
    //   mem::typed_growing_arena<T>  the dedicated array: an arena of its own that grows in
    //                                place up to its cap, one slice at any time (view())
    //   block_array<T, BlockBytes>   grows without limit on a shared arena, in fixed blocks
    //                                behind a directory; no single slice, read block by block
    //
    // T must be trivially destructible: the arenas never run destructors. Pushes construct the
    // elements in place, as the typed arenas' do. The arrays hold an arena_ref and must not
    // outlive a move of their arena; under STYX_MEM_CHECK they check indexes and that the arena
    // hasn't been reset under them. They can be moved, which leaves the source empty, but not
    // copied: two arrays would push into one buffer.
    // Their fields are public, as a slice's are: nothing hides, the caller keeps them sensible.

    // An array of at most `cap` elements, taken from the arena at once when it is made. Pushing
    // past the capacity is reported through STYX_MEM_FAIL, then abort; try_push returns nullptr
    // instead.
    //
    // The fields are public: elements can be written into data directly and count set after, and
    // a.count = 0 empties it. Keep count <= cap. arena and resets exist for the STYX_MEM_CHECK
    // check that the arena wasn't reset under the array.
    template <class T> struct fixed_array {
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );

      mem::arena_ref arena;
      T             *data;
      std::size_t    count;
      std::size_t    cap;
      std::size_t    resets; // the arena's reset count when data was taken

      fixed_array( mem::arena_ref a, std::size_t capacity )
      : arena( a ),
        data(
          static_cast<T *>( a.push_bytes(
            mem::helpers::element_bytes( capacity, sizeof( T ), "fixed_array" ), alignof( T )
          ) )
        ),
        count( 0 ), cap( capacity ), resets( a.reset_count() ) {}
      fixed_array( const fixed_array & )            = delete;
      fixed_array &operator=( const fixed_array & ) = delete;
      fixed_array( fixed_array &&other ) noexcept
      : arena( other.arena ), data( other.data ), count( other.count ), cap( other.cap ),
        resets( other.resets ) {
        other.empty();
      }
      // The old elements stay in their arena until its reset.
      fixed_array &operator=( fixed_array &&other ) noexcept {
        if( this != &other ) {
          arena  = other.arena;
          data   = other.data;
          count  = other.count;
          cap    = other.cap;
          resets = other.resets;
          other.empty();
        }
        return *this;
      }

      T *push() { return new( slot() ) T; }
      T *push( const T &value ) { return new( slot() ) T( value ); }
      T *try_push( const T &value ) {
        helpers::check_resets( arena, data, resets, "fixed_array" );
        if( count == cap ) {
          return nullptr;
        }
        return new( data + count++ ) T( value );
      }

      // Ends the last n elements, whose memory the next pushes reuse; false, changing nothing,
      // when fewer are there.
      bool pop( std::size_t n = 1 ) {
        if( n > count ) {
          return false;
        }
        count -= n;
        return true;
      }
      // The last element, or nullptr when there is none: read it here before popping it.
      T *last() const { return count != 0 ? data + count - 1 : nullptr; }
      // Ends every element, as block_array's clear() does.
      void clear() { count = 0; }

      T &operator[]( std::size_t i ) const {
        helpers::check_resets( arena, data, resets, "fixed_array" );
        helpers::check_index( i, count, "fixed_array" );
        return data[i];
      }
      T *begin() const { return data; }
      T *end() const { return data + count; }

      private:
      void empty() {
        data  = nullptr;
        count = 0;
        cap   = 0;
      }
      T *slot() {
        helpers::check_resets( arena, data, resets, "fixed_array" );
        if( count == cap ) {
          helpers::array_full( cap );
        }
        return data + count++;
      }
    };

    // An array on a shared arena that grows without limit: its elements sit in blocks of
    // per_block elements (the largest power of two that fits in the block size, at least one)
    // behind a directory of block pointers. Growing pushes a new block, and when the directory
    // is full a new one twice as large; no element moves. Every array takes at least one block,
    // so it suits a few large arrays, not many small ones.
    //
    // The block size is BlockBytes, 4 KB (a page) by default, fixed at compile time so that
    // indexing shifts and masks by constants. block_array<T, 0> takes it at run time instead,
    // from the constructor, at the cost of loading it: Quickhull built 3-15% slower that way.
    //
    //   block_array<particle>        a( arena );          // 4 KB blocks
    //   block_array<particle, 16384> b( arena );          // 16 KB blocks
    //   block_array<particle, 0>     c( arena, bytes );   // chosen at run time
    //
    // There is no single slice. operator[] loads the directory first, which is fine for lookups
    // but 3-62 times slower than a pointer loop for reading everything (explorations/
    // block_reads); read everything block by block instead, which is as fast as a contiguous
    // array:
    //
    //   for( std::size_t k = 0; k < a.blocks; ++k ) {
    //     for( particle &p : a.block( k ) ) { ... }
    //   }
    //
    // last() is the last element (nullptr when empty), pop( n ) ends the last n elements and
    // clear() all of them, but both keep the blocks, and later pushes fill them again before
    // taking new ones, so an array emptied and refilled in a loop takes memory only for the
    // largest fill. Pointers to ended elements then point at the new ones.
    //
    // The fields are public; change them only together: block k is dir[k], every block but the
    // last in use holds per_block elements, the blocks from `blocks` up to `taken` are kept for
    // reuse, and count fills blocks of the dir_cap the directory has room for. Blocks of 1 KB
    // or more start on a 64-byte line; smaller ones only as T needs, so tiny blocks waste
    // nothing on padding.
    template <class T, std::size_t BlockBytes = 4096>
    struct block_array : helpers::block_geometry<T, BlockBytes> {
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );
      using geometry = helpers::block_geometry<T, BlockBytes>;
      using geometry::per_block;
      using geometry::shift;

      mem::arena_ref arena;
      void         **dir;     // the blocks, each T[per_block]; null before the first push
      std::size_t    blocks;  // blocks in use
      std::size_t    taken;   // blocks taken from the arena: in use, then kept by clear()
      std::size_t    dir_cap; // block pointers the directory has room for
      std::size_t    count;   // elements
      std::size_t    resets;  // the arena's reset count when the directory was first taken

      // block_bytes is needed only with BlockBytes 0; otherwise it must be BlockBytes, so that
      // code can pass the size to an array of either kind.
      explicit block_array(
        mem::arena_ref a, std::size_t block_bytes = BlockBytes != 0 ? BlockBytes : 4096
      )
      : geometry( block_bytes ), arena( a ), dir( nullptr ), blocks( 0 ), taken( 0 ), dir_cap( 0 ),
        count( 0 ), resets( a.reset_count() ) {}
      block_array( const block_array & )            = delete;
      block_array &operator=( const block_array & ) = delete;
      block_array( block_array &&other ) noexcept
      : geometry( other ), arena( other.arena ), dir( other.dir ), blocks( other.blocks ),
        taken( other.taken ), dir_cap( other.dir_cap ), count( other.count ),
        resets( other.resets ) {
        other.empty();
      }
      // The old elements stay in their arena until its reset.
      block_array &operator=( block_array &&other ) noexcept {
        if( this != &other ) {
          static_cast<geometry &>( *this ) = other;
          arena                            = other.arena;
          dir                              = other.dir;
          blocks                           = other.blocks;
          taken                            = other.taken;
          dir_cap                          = other.dir_cap;
          count                            = other.count;
          resets                           = other.resets;
          other.empty();
        }
        return *this;
      }

      T *push() { return new( slot() ) T; }
      T *push( const T &value ) { return new( slot() ) T( value ); }

      // Ends the last n elements, keeping their blocks for the pushes that follow; false,
      // changing nothing, when fewer are there.
      bool pop( std::size_t n = 1 ) {
        if( n > count ) {
          return false;
        }
        count -= n;
        blocks = ( count + per_block - 1 ) >> shift;
        return true;
      }
      // The last element, or nullptr when there is none: read it here before popping it.
      T *last() const {
        return count != 0 ? static_cast<T *>( dir[( count - 1 ) >> shift] ) +
                              ( ( count - 1 ) & ( per_block - 1 ) ) :
                            nullptr;
      }
      // Empties the array and keeps its blocks for the pushes that follow.
      void clear() {
        count  = 0;
        blocks = 0;
      }

      T &operator[]( std::size_t i ) const {
        helpers::check_resets( arena, dir, resets, "block_array" );
        helpers::check_index( i, count, "block_array" );
        return static_cast<T *>( dir[i >> shift] )[i & ( per_block - 1 )];
      }

      // Block k's elements: per_block of them, fewer in the last block.
      slice<T> block( std::size_t k ) const {
        helpers::check_index( k, blocks, "block_array block" );
        return slice<T>{
          static_cast<T *>( dir[k] ), k + 1 < blocks ? per_block : count - ( k << shift )
        };
      }

      private:
      void empty() {
        dir     = nullptr;
        blocks  = 0;
        taken   = 0;
        dir_cap = 0;
        count   = 0;
      }
      T *slot() {
        helpers::check_resets( arena, dir, resets, "block_array" );
        const std::size_t in_block = count & ( per_block - 1 );
        if( in_block == 0 ) {
          if( blocks == taken ) {
            if( dir == nullptr ) {
              resets = arena.reset_count();
            }
            const helpers::directory d =
              helpers::grow_directory( arena, dir, taken, dir_cap, "block_array" );
            dir                     = d.blocks;
            dir_cap                 = d.cap;
            const std::size_t bytes = per_block * sizeof( T );
            const std::size_t line  = bytes >= 1024 && alignof( T ) < 64 ? 64 : alignof( T );
            dir[taken]              = arena.push_bytes( bytes, line );
            ++taken;
          }
          ++blocks;
        }
        ++count;
        return static_cast<T *>( dir[blocks - 1] ) + in_block;
      }
    };

    // The elements as one slice: a fixed array's, or a typed growing arena's (the dedicated
    // array).
    template <class T> slice<T> view( const fixed_array<T> &a ) {
      return slice<T>{ a.data, a.count };
    }
    template <class T> slice<T> view( mem::typed_growing_arena<T> &a ) {
      return slice<T>{ a.data(), a.count() };
    }
    template <class T> slice<const T> view( const mem::typed_growing_arena<T> &a ) {
      return slice<const T>{ a.data(), a.count() };
    }
  } // namespace col
} // namespace styx
