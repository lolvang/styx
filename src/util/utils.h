#pragma once
#include <utility>

#include "random.h"

#include "timer.h"

#include "cpuinfo..h"

namespace styx {
  namespace util {
    template <class T> void swap( T &a, T &b ) {
      T tmp( std::move( a ) );
      a = std::move( b );
      b = std::move( tmp );
    }
  } // namespace util
} // namespace styx
