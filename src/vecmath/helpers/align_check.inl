#pragma once
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

// The alignment check's code (namespace styx::helpers, not part of the API), included by
// vecmath.h only with VECMATH_ALIGN_CHECK; vecmath.h documents the check and defines its macros.

namespace styx {
  namespace helpers {
    // The default VECMATH_ALIGN_FAIL: the message to stderr, then abort(). MSVC's debug runtime
    // would turn abort() into a "Debug Error" dialog, so that and its crash report are switched
    // off first; the program ends with exit code 3 as on a plain abort().
    [[noreturn]] inline void align_fail( const char *msg ) {
      std::fputs( msg, stderr );
      std::fputc( '\n', stderr );
      std::fflush( stderr );
#if defined( _MSC_VER )
      _set_abort_behavior( 0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT );
#endif
      std::abort();
    }

    inline void check_align( const void *p, std::size_t align, const char *type ) {
      if( reinterpret_cast<std::uintptr_t>( p ) % align != 0 ) {
        char msg[192];
        std::snprintf(
          msg, sizeof msg, "styx: %s at %p is not %u-byte aligned (%s needs alignas(%u) storage)",
          type, p, (unsigned)align, type, (unsigned)align
        );
        VECMATH_ALIGN_FAIL( msg );
      }
    }
  } // namespace helpers
} // namespace styx
