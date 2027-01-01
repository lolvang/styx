#pragma once
#include <utility>

#include "array.h"
#include "helpers/heap_helpers.inl"

namespace styx {
  namespace col {
    // A binary heap: the item that comes first by `order` is always at the top, and pushing or
    // popping one takes about log2 n steps. For work taken best first: the face with the furthest
    // point, the next event.
    //
    // Order says which of two items comes first, so the caller chooses what the top is:
    //
    //   struct furthest {
    //     bool before( const candidate &a, const candidate &b ) const { return a.dist > b.dist; }
    //   };
    //   col::heap<candidate, furthest> h( col::block_array<candidate>( arena ) );
    //   h.push( c );
    //   const candidate best = h.pop();
    //
    // before() must be false for two equal items. An Order may hold what it compares by, such as a
    // pointer to the keys of items that are indices. Which of several equal items comes out first
    // depends on the order of the pushes, but is the same every time.
    //
    // The items sit in `items`, a block_array that grows or a fixed_array of a known capacity,
    // with which a push and a pop take about a sixth less time.
    // Both fields are public: items can be pushed into it directly, or their keys changed, with
    // settle() after.
    template <class T, class Order, class Array = block_array<T>> struct heap {
      Array items; // items[0] is the top
      Order order;

      explicit heap( Array &&empty, const Order &by = Order() )
      : items( std::move( empty ) ), order( by ) {}

      usize    count() const { return items.count; }
      const T &top() const { return items[0]; }

      void push( const T &value ) {
        items.push( value );
        helpers::sift_up<T>( items, items.count - 1, order );
      }

      // Takes the top out and returns it. The heap must not be empty.
      T pop() {
        const T first = items[0], last = items[items.count - 1];
        items.pop();
        if( items.count > 0 ) {
          items[0] = last;
          helpers::sift_down<T>( items, 0, items.count, order );
        }
        return first;
      }

      // The top moved down to its place, after its key changed to one that comes later.
      void settle_top() { helpers::sift_down<T>( items, 0, items.count, order ); }

      // Every item put in place, after any change: cheaper than pushing them one by one.
      void settle() { helpers::make_heap<T>( items, items.count, order ); }
    };
  } // namespace col
} // namespace styx
