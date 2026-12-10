#pragma once
#include <cstddef>

#include "helpers/collections_helpers.inl"

namespace styx {
  namespace col {
    // A view of `count` elements of T at `data`: it owns nothing, never grows and has no arena.
    // Built as an aggregate: slice<int>{ p, n }. operator[] checks the index under
    // STYX_MEM_CHECK; begin and end make it usable in a range-for loop.
    template <class T> struct slice {
      T          *data;
      std::size_t count;

      T &operator[]( std::size_t i ) const {
        helpers::check_index( i, count, "slice" );
        return data[i];
      }
    };

    template <class T> T *begin( slice<T> s ) { return s.data; }
    template <class T> T *end( slice<T> s ) { return s.data + s.count; }
  } // namespace col
} // namespace styx
