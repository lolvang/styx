#pragma once
#include <string>

#include "../os/os_helpers.h" // page_state, for checks that memory went back to the OS

// What the arena tests share with the tests of what is built on arenas.
namespace styx {
  namespace arena_test {
    static const usize k_page = os::info().page_size;

    inline bool aligned( const void *p, usize align ) {
      return reinterpret_cast<uintptr>( p ) % align == 0;
    }

    // The failure message a push on a full arena reports, or "" when it doesn't fail.
    template <class F> std::string fail_message( F push ) {
      try {
        push();
      } catch( const styx_test_mem_fail &e ) {
        return e.msg;
      }
      return "";
    }
  } // namespace arena_test
} // namespace styx
