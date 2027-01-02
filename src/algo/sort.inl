#pragma once

namespace styx {
  namespace algo {
    template <class T, class Order>
    void insertion_sort( T *items, usize count, const Order &order ) {
      for( usize i = 1; i < count; ++i ) {
        const T moved = items[i];
        usize   j     = i;
        while( j > 0 && order.before( moved, items[j - 1] ) ) {
          items[j] = items[j - 1];
          --j;
        }
        items[j] = moved;
      }
    }

    namespace helpers {
      // Pieces of at most this many items are sorted by insertion.
      constexpr usize insertion_most = 32;

      // The middle one of three items.
      template <class T, class Order>
      const T &middle_of( const T &a, const T &b, const T &c, const Order &order ) {
        if( order.before( b, a ) ) {
          if( order.before( c, b ) ) {
            return b;
          }
          return order.before( c, a ) ? c : a;
        }
        if( order.before( c, a ) ) {
          return a;
        }
        return order.before( c, b ) ? c : b;
      }

      template <class T, class Order>
      void quick_sort_piece( T *items, usize count, const Order &order, split_mix::Rng64 &random ) {
        while( count > insertion_most ) {
          // Hoare's partition: items not after the pivot to the left, not before it to the right.
          // Both scans stop at items equal to it, so many equal items still split in half.
          // Picked one by one: compilers differ in the order they work out a call's arguments.
          const usize a = usize( random.next() % count ), b = usize( random.next() % count );
          const usize c     = usize( random.next() % count );
          const T     pivot = middle_of( items[a], items[b], items[c], order );
          isize       i = 0, j = isize( count ) - 1;
          while( i <= j ) {
            while( order.before( items[i], pivot ) ) {
              ++i;
            }
            while( order.before( pivot, items[j] ) ) {
              --j;
            }
            if( i <= j ) {
              const T t  = items[i];
              items[i++] = items[j];
              items[j--] = t;
            }
          }
          // the shorter piece by a call, the longer one here, so the calls nest log2 n deep
          const usize left = usize( j + 1 ), right = count - usize( i );
          if( left < right ) {
            quick_sort_piece( items, left, order, random );
            items += i;
            count = right;
          } else {
            quick_sort_piece( items + i, right, order, random );
            count = left;
          }
        }
        insertion_sort( items, count, order );
      }

      template <class T, class ByKey> struct key_order {
        const ByKey &by;
        bool         before( const T &a, const T &b ) const { return by.key( a ) < by.key( b ); }
      };

      // In place, pieces of at most this many items are sorted by quick_sort: 256 buckets cost
      // more.
      constexpr usize quick_most = 256;

      // The bits in which the items' keys differ, first being the first one's.
      template <class T, class ByKey, class Key>
      Key differing_bits( const T *items, usize count, const ByKey &by, Key first ) {
        Key differ = 0;
        for( usize i = 1; i < count; ++i ) {
          differ = Key( differ | ( by.key( items[i] ) ^ first ) );
        }
        return differ;
      }

      // How many items each bucket has, turned into where its first one goes.
      inline void counts_to_starts( usize *place, uint32 buckets ) {
        usize at = 0;
        for( uint32 b = 0; b < buckets; ++b ) {
          const usize here = place[b];
          place[b]         = at;
          at += here;
        }
      }

      // Least digit first, over the bits in which the keys differ: each pass is a counting sort
      // that keeps the order of the one before, from the items to the buffer and back.
      template <class T, class ByKey, class Key>
      void radix_sort_digits(
        T *items, usize count, const ByKey &by, Key first, mem::arena_ref scratch
      ) {
        constexpr uint32 digit_bits = 8, buckets = 1u << digit_bits;
        constexpr uint32 digits_most = ( 8 * sizeof( Key ) + digit_bits - 1 ) / digit_bits;
        const Key        differ      = differing_bits( items, count, by, first );
        if( differ == 0 ) {
          return;
        }
        uint32 lowest = 0, digits = 0;
        while( ( ( differ >> lowest ) & 1 ) == 0 ) {
          ++lowest;
        }
        for( Key left = Key( differ >> lowest ); left != 0; left = Key( left >> digit_bits ) ) {
          ++digits;
        }
        usize place[digits_most][buckets]; // the digits in use set below
        mem::set( place, 0, digits * sizeof( place[0] ) );
        for( usize i = 0; i < count; ++i ) {
          Key k = Key( by.key( items[i] ) >> lowest );
          for( uint32 d = 0; d < digits; ++d ) {
            ++place[d][k & ( buckets - 1 )];
            k = Key( k >> digit_bits );
          }
        }
        const usize mark = scratch.pos();
        T          *from = items, *to = scratch.push_array<T>( count );
        for( uint32 d = 0; d < digits; ++d ) {
          usize       *next  = place[d];
          const uint32 shift = lowest + d * digit_bits;
          if( next[( first >> shift ) & ( buckets - 1 )] == count ) {
            continue; // every key has this digit
          }
          counts_to_starts( next, buckets );
          for( usize i = 0; i < count; ++i ) {
            to[next[( by.key( from[i] ) >> shift ) & ( buckets - 1 )]++] = from[i];
          }
          T *t = from;
          from = to;
          to   = t;
        }
        if( from != items ) {
          for( usize i = 0; i < count; ++i ) {
            items[i] = from[i];
          }
        }
        scratch.pop( scratch.pos() - mark );
      }

      // Splits the items over 256 buckets by the highest 8 bits in which their keys differ, then
      // sorts each bucket the same way. Each round settles 8 bits, so the calls nest at most
      // sizeof( Key ) deep.
      template <class T, class ByKey, class Key>
      void radix_sort_buckets( T *items, usize count, const ByKey &by, Key first ) {
        const Key differ = differing_bits( items, count, by, first );
        if( differ == 0 ) {
          return;
        }
        uint32 shift = 0;
        while( ( differ >> shift ) > 255 ) {
          ++shift;
        }
        usize next[256] = {}, end[256]; // where each bucket's next item goes, and where it ends
        for( usize i = 0; i < count; ++i ) {
          ++next[( by.key( items[i] ) >> shift ) & 255];
        }
        counts_to_starts( next, 256 );
        for( uint32 b = 0; b < 255; ++b ) {
          end[b] = next[b + 1];
        }
        end[255] = count;
        // Each item not in its bucket is taken out and put in the next place of its own, whose item
        // is taken in turn, until one comes that belongs where the first was.
        for( uint32 b = 0; b < 256; ++b ) {
          while( next[b] < end[b] ) {
            T      item = items[next[b]];
            uint32 to   = uint32( ( by.key( item ) >> shift ) & 255 );
            while( to != b ) {
              const T taken     = items[next[to]];
              items[next[to]++] = item;
              item              = taken;
              to                = uint32( ( by.key( item ) >> shift ) & 255 );
            }
            items[next[b]++] = item;
          }
        }
        if( shift == 0 ) {
          return;
        }
        usize begin = 0;
        for( uint32 b = 0; b < 256; ++b ) {
          const usize n = end[b] - begin;
          if( n > quick_most ) {
            radix_sort_buckets( items + begin, n, by, by.key( items[begin] ) );
          } else if( n > 1 ) {
            quick_sort( items + begin, n, key_order<T, ByKey>{ by } );
          }
          begin = end[b];
        }
      }
    } // namespace helpers

    template <class T, class Order>
    void quick_sort( T *items, usize count, const Order &order, split_mix::Rng64 random ) {
      helpers::quick_sort_piece( items, count, order, random );
    }

    template <class T, class ByKey>
    void radix_sort( T *items, usize count, const ByKey &by, mem::arena_ref scratch ) {
      if( count > helpers::insertion_most ) {
        helpers::radix_sort_digits( items, count, by, by.key( items[0] ), scratch );
      } else {
        insertion_sort( items, count, helpers::key_order<T, ByKey>{ by } );
      }
    }

    template <class T, class ByKey>
    void radix_sort_in_place( T *items, usize count, const ByKey &by ) {
      if( count > helpers::quick_most ) {
        helpers::radix_sort_buckets( items, count, by, by.key( items[0] ) );
      } else {
        quick_sort( items, count, helpers::key_order<T, ByKey>{ by } );
      }
    }

    // A positive float's bits already sort as it does, below all with the sign bit set; a negative
    // one's sort backwards.
    inline uint32 radix_key( fp32 v ) {
      uint32 bits;
      mem::copy( &bits, &v, sizeof bits );
      return bits >> 31 ? ~bits : bits | 0x80000000u;
    }
    inline uint64 radix_key( fp64 v ) {
      uint64 bits;
      mem::copy( &bits, &v, sizeof bits );
      return bits >> 63 ? ~bits : bits | 0x8000000000000000ull;
    }
  } // namespace algo
} // namespace styx
