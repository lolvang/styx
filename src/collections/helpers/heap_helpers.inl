#pragma once
#include <cstddef>

namespace styx {
  namespace col {
    namespace helpers {
      // A heap in items[0 .. count): entry i's children are 2 i + 1 and 2 i + 2, and none comes
      // before its parent. Items is anything with operator[]: a pointer or an array. The moved
      // entry is held back and written once, at its place.

      // Entry i down to its place, below every child that comes before it.
      template <class T, class Items, class Order>
      void sift_down( Items &items, usize i, usize count, const Order &order ) {
        const T moved = items[i];
        for( ;; ) {
          usize c = 2 * i + 1;
          if( c >= count ) {
            break;
          }
          if( c + 1 < count && order.before( items[c + 1], items[c] ) ) {
            ++c;
          }
          if( !order.before( items[c], moved ) ) {
            break;
          }
          items[i] = items[c];
          i        = c;
        }
        items[i] = moved;
      }

      // Entry i up to its place, above every parent it comes before.
      template <class T, class Items, class Order>
      void sift_up( Items &items, usize i, const Order &order ) {
        const T moved = items[i];
        while( i > 0 ) {
          const usize up = ( i - 1 ) / 2;
          if( !order.before( moved, items[up] ) ) {
            break;
          }
          items[i] = items[up];
          i        = up;
        }
        items[i] = moved;
      }

      // Any entries made a heap, in time linear in their count.
      template <class T, class Items, class Order>
      void make_heap( Items &items, usize count, const Order &order ) {
        for( usize i = count / 2; i-- > 0; ) {
          sift_down<T>( items, i, count, order );
        }
      }
    } // namespace helpers
  } // namespace col
} // namespace styx
