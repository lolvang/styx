#pragma once
#include <cmath> // INFINITY
#include <new>

namespace styx {
  namespace col {
    template <class T>
    inline scan_array<T> &scan_array<T>::operator=( scan_array &&other ) noexcept {
      if( this != &other ) {
        arena = other.arena;
        take( other );
      }
      return *this;
    }

    template <class T> inline const T *scan_array<T>::push( const T &value ) {
      if( count == taken * per_block ) {
        make_room( taken + 1, true );
      }
      return add( value );
    }

    template <class T> inline const T *scan_array<T>::try_push( const T &value ) {
      if( count == taken * per_block && !make_room( taken + 1, false ) ) {
        return nullptr;
      }
      return add( value );
    }

    template <class T> inline void scan_array<T>::push_all( const T *values, usize n ) {
      reserve( count + n );
      while( n != 0 ) {
        const usize in_block = count % per_block;
        const usize left     = per_block - in_block;
        const usize now      = n < left ? n : left;
        mem::copy( dir[count / per_block] + in_block, values, now * sizeof( T ) );
        if( in_block == 0 ) {
          keep_range( blocks++, helpers::no_keys );
        }
        const helpers::key_range more = helpers::range_of( values, now );
        keep_range( blocks - 1, helpers::both_ranges( range_of_block( blocks - 1 ), more ) );
        count += now;
        values += now;
        n -= now;
      }
    }

    template <class T> inline void scan_array<T>::reserve( usize n ) {
      helpers::check_resets( arena, dir, resets, "scan_array" );
      if( blocks_for( n ) > taken ) {
        make_room( blocks_for( n ), true );
      }
    }

    template <class T> inline void scan_array<T>::resize( usize n ) {
      reserve( n );
      const usize old = blocks;
      const bool  cut = n < count;
      count           = n;
      blocks          = blocks_for( n );
      for( usize k = old; k < blocks; ++k ) {
        keep_range( k, helpers::no_keys );
      }
      if( cut && n % per_block != 0 ) {
        update_block( blocks - 1 );
      }
    }

    template <class T> inline void scan_array<T>::update_block( usize k ) {
      const slice<T> b = block( k );
      keep_range( k, helpers::range_of( b.data, b.count ) );
    }

    template <class T> inline void scan_array<T>::set( usize i, const T &value ) {
      const T     v   = value; // which may be entry i itself
      const fp32  was = helpers::key_of( ( *this )[i] ), key = helpers::key_of( v );
      const usize k         = i / per_block;
      dir[k][i % per_block] = v;
      if( ( was == largest[k] && !( key >= was ) ) || ( was == smallest[k] && !( key <= was ) ) ) {
        update_block( k );
      } else {
        keep_range( k, helpers::with_key( range_of_block( k ), key ) );
      }
    }

    template <class T> inline bool scan_array<T>::pop( usize n ) {
      if( n > count ) {
        return false;
      }
      resize( count - n );
      return true;
    }

    template <class T> inline void scan_array<T>::clear() {
      count  = 0;
      blocks = 0;
    }

    template <class T> inline const T &scan_array<T>::operator[]( usize i ) const {
      helpers::check_resets( arena, dir, resets, "scan_array" );
      helpers::check_index( i, count, "scan_array" );
      return dir[i / per_block][i % per_block];
    }

    template <class T> inline slice<T> scan_array<T>::block( usize k ) const {
      helpers::check_resets( arena, dir, resets, "scan_array" );
      helpers::check_index( k, blocks, "scan_array block" );
      return slice<T>{ dir[k], k + 1 < blocks ? per_block : count - k * per_block };
    }

    template <class T> inline scan_search<T> scan_array<T>::search( fp32 least, fp32 most ) const {
      helpers::check_resets( arena, dir, resets, "scan_array" );
      return scan_search<T>{ this, least, most, 0, 0, 0, 0, 0, 0 };
    }

    template <class T> constexpr usize scan_array<T>::blocks_for( usize n ) {
      return n / per_block + ( n % per_block != 0 ? 1 : 0 );
    }

    template <class T> inline helpers::key_range scan_array<T>::range_of_block( usize k ) const {
      return helpers::key_range{ smallest[k], largest[k] };
    }

    template <class T> inline void scan_array<T>::keep_range( usize k, helpers::key_range r ) {
      smallest[k] = r.smallest;
      largest[k]  = r.largest;
    }

    template <class T> inline void scan_array<T>::take( scan_array &other ) {
      dir            = other.dir;
      largest        = other.largest;
      smallest       = other.smallest;
      blocks         = other.blocks;
      taken          = other.taken;
      dir_cap        = other.dir_cap;
      count          = other.count;
      resets         = other.resets;
      other.dir      = nullptr;
      other.largest  = nullptr;
      other.smallest = nullptr;
      other.blocks   = 0;
      other.taken    = 0;
      other.dir_cap  = 0;
      other.count    = 0;
    }

    template <class T> inline const T *scan_array<T>::add( const T &value ) {
      helpers::check_resets( arena, dir, resets, "scan_array" );
      const usize k = count / per_block;
      const T    *e = new( dir[k] + count % per_block ) T( value );
      if( k == blocks ) {
        keep_range( k, helpers::no_keys );
        ++blocks;
      }
      keep_range( k, helpers::with_key( range_of_block( k ), helpers::key_of( *e ) ) );
      ++count;
      return e;
    }

    template <class T>
    inline void *scan_array<T>::bytes( usize n, usize size, usize align, bool must ) {
      const usize all = mem::helpers::element_bytes( n, size, "scan_array" );
      return must ? arena.push_bytes( all, align ) : arena.try_push_bytes( all, align );
    }

    template <class T> STYX_NOINLINE bool scan_array<T>::make_room( usize want, bool must ) {
      helpers::check_resets( arena, dir, resets, "scan_array" );
      if( dir == nullptr ) {
        resets = arena.reset_count();
      }
      if( want > dir_cap ) {
        const usize twice = dir_cap * 2;
        const usize cap   = ( ( want > twice ? want : twice ) + 15 ) / 16 * 16;
        T         **d     = static_cast<T **>( bytes( cap, sizeof( T * ), alignof( T * ), must ) );
        fp32       *l     = // the largest, then the smallest
          d == nullptr ? nullptr :
                         static_cast<fp32 *>( bytes( cap, 2 * sizeof( fp32 ), 64, must ) );
        if( l == nullptr ) {
          return false;
        }
        if( taken != 0 ) {
          mem::copy( d, dir, taken * sizeof( T * ) );
          mem::copy( l, largest, blocks * sizeof( fp32 ) );
          mem::copy( l + cap, smallest, blocks * sizeof( fp32 ) );
        }
        dir      = d;
        largest  = l;
        smallest = l + cap;
        dir_cap  = cap;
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

    template <class T> inline const T *scan_search<T>::next() {
      const scan_array<T> &a = *array;
      while( entries == 0 ) {
        while( open == 0 ) {
          if( ahead >= a.blocks ) {
            return nullptr;
          }
          const usize left = a.blocks - ahead;
          open = helpers::between_16( a.largest + ahead, least, a.smallest + ahead, most );
          open &= left < 16 ? ( uint32( 1 ) << left ) - 1 : 0xffffu; // the rest hold anything
          group = ahead;
          ahead += 16;
        }
        block = group + styx::helpers::lowest_bit( open );
        open &= open - 1;
        entries              = helpers::keys_between( a.dir[block], least, most );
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
