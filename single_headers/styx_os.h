#pragma once
// styx_os.h: generated from src/ by tools/single_header.py; edit src/, not this file.
// Any mix of styx's single headers can be included together.
// Layers: types, os.

// STYX_INCLUDE_WINDOWS_H: include the real <windows.h> before any of styx, as code that includes
// it first would (see os/helpers/win32.h). styx's tests define it.
#if defined( _WIN32 ) && defined( STYX_INCLUDE_WINDOWS_H )
#include <windows.h>
#endif

#ifndef STYX_LAYER_TYPES
#define STYX_LAYER_TYPES
#include <cstdint>

// The number types every part of styx uses, in a layer of their own below all the others, so
// each part can include them without vecmath. USE_FAST_INTS makes the integers the fast types
// of at least their width instead of the exact ones.
namespace styx {
#if defined( USE_FAST_INTS )
  typedef int_fast8_t  int8;
  typedef int_fast16_t int16;
  typedef int_fast32_t int32;
  typedef int_fast64_t int64;

  typedef uint_fast8_t  uint8;
  typedef uint_fast16_t uint16;
  typedef uint_fast32_t uint32;
  typedef uint_fast64_t uint64;
#else
  typedef int8_t  int8;
  typedef int16_t int16;
  typedef int32_t int32;
  typedef int64_t int64;

  typedef uint8_t  uint8;
  typedef uint16_t uint16;
  typedef uint32_t uint32;
  typedef uint64_t uint64;
#endif

  typedef float  fp32;
  typedef double fp64;
} // namespace styx

#endif // STYX_LAYER_TYPES

#ifndef STYX_LAYER_OS
#define STYX_LAYER_OS

// styx::os: the OS calls styx is built on, one plain function per call, with a branch per
// platform (Windows, POSIX). All of styx's OS-specific code lives here; the rest of styx
// (the arenas in styx::mem, the Timer in styx::timer) is written against these functions.
// They are public: code outside styx may call them too.

#include <cstdint>

namespace styx {
  namespace os {
    // The OS's high-resolution monotonic clock, raw: a tick count and the length of one tick.
    // The count only goes forward and is meant for measuring intervals (its zero point is
    // arbitrary). styx::timer::Timer wraps it for elapsed seconds.

    // The current tick count: QueryPerformanceCounter on Windows, std::chrono::steady_clock
    // elsewhere.
    std::int64_t ticks();

    // Seconds per tick, read from the OS once.
    double tick_seconds();
  } // namespace os
} // namespace styx

#if defined( _WIN32 )

// The few Win32 calls styx makes, declared here instead of including <windows.h>, so that styx
// doesn't bring windows.h's macros (min, max, near, far, small and thousands more) into the
// code that includes it.
//
// Each declaration has exactly the type windows.h gives the function, and the structs they take
// are only named (union _LARGE_INTEGER, struct _SYSTEM_INFO), never defined. So windows.h may
// be included before or after styx: the declarations agree and nothing is defined twice. styx
// passes its own layouts of those structs through a cast.
//
// Define STYX_INCLUDE_WINDOWS_H to have styx include the real <windows.h> first, before any of
// its own code (styx.h). styx's tests do, so a name that one of windows.h's macros would break,
// in code that includes windows.h before styx, breaks the tests too.

#if defined( _WIN32 )

#if defined( _WIN64 )
typedef unsigned long long styx_win32_size; // SIZE_T
#else
typedef unsigned long styx_win32_size;
#endif

extern "C" {
union _LARGE_INTEGER;
struct _SYSTEM_INFO;
__declspec( dllimport ) int __stdcall  QueryPerformanceCounter( union _LARGE_INTEGER *count );
__declspec( dllimport ) int __stdcall  QueryPerformanceFrequency( union _LARGE_INTEGER *frequency );
__declspec( dllimport ) void __stdcall GetSystemInfo( struct _SYSTEM_INFO *info );
__declspec( dllimport ) void *__stdcall VirtualAlloc(
  void *address, styx_win32_size size, unsigned long type, unsigned long protect
);
__declspec( dllimport ) int __stdcall VirtualFree(
  void *address, styx_win32_size size, unsigned long type
);
}

namespace styx {
  namespace os {
    namespace helpers {
      // windows.h's values, under styx's own names.
      constexpr unsigned long win32_mem_commit     = 0x1000;
      constexpr unsigned long win32_mem_reserve    = 0x2000;
      constexpr unsigned long win32_mem_decommit   = 0x4000;
      constexpr unsigned long win32_mem_release    = 0x8000;
      constexpr unsigned long win32_page_noaccess  = 0x01;
      constexpr unsigned long win32_page_readwrite = 0x04;

      // SYSTEM_INFO's layout, for GetSystemInfo.
      struct win32_system_info {
        unsigned long   oem_id;
        unsigned long   page_size;
        void           *minimum_address;
        void           *maximum_address;
        styx_win32_size active_processor_mask;
        unsigned long   processor_count;
        unsigned long   processor_type;
        unsigned long   allocation_granularity;
        unsigned short  processor_level;
        unsigned short  processor_revision;
      };
    } // namespace helpers
  } // namespace os
} // namespace styx

#endif

namespace styx {
  namespace os {
    inline std::int64_t ticks() {
      long long now = 0; // a LARGE_INTEGER
      QueryPerformanceCounter( reinterpret_cast<union _LARGE_INTEGER *>( &now ) );
      return std::int64_t( now );
    }

    inline double tick_seconds() {
      static const double cached = []() {
        long long freq = 0; // a LARGE_INTEGER
        QueryPerformanceFrequency( reinterpret_cast<union _LARGE_INTEGER *>( &freq ) );
        return 1.0 / double( freq );
      }();
      return cached;
    }
  } // namespace os
} // namespace styx

#else
#include <chrono>

namespace styx {
  namespace os {
    inline std::int64_t ticks() {
      return std::int64_t( std::chrono::steady_clock::now().time_since_epoch().count() );
    }

    inline double tick_seconds() {
      using period = std::chrono::steady_clock::period;
      return double( period::num ) / double( period::den );
    }
  } // namespace os
} // namespace styx
#endif
#include <cstddef>
#include <cstdint>

namespace styx {
  // The OS page calls styx::mem's arenas are built on: reserve address space, then commit
  // pages of it as they are needed. A new platform gets its own branch of these five functions
  // in memory.inl.
  //
  // Reserved memory costs address space but no RAM; committed memory can be read and written
  // and reads as zero until it is first written. Addresses passed to commit, decommit and
  // release must lie inside one reservation, start on a page boundary and cover whole pages
  // (multiples of info().page_size).
  namespace os {
    struct page_info {
      std::size_t page_size;           // commit granularity: 4 KiB on x86-64
      std::size_t reserve_granularity; // reservations start on multiples of this (64 KiB on
                                       // Windows, the page size elsewhere)
    };

    // The page size and reserve granularity, read from the OS once.
    page_info info();

    // Reserves `bytes` of address space, not yet usable. Returns nullptr on failure.
    void *reserve( std::size_t bytes );

    // Reserves `bytes` of address space at exactly `address`, for memory that must sit at the
    // same address in every run (a region restored from a dump). Returns `address`, or nullptr,
    // changing nothing, when any of the range is in use, `address` is null or not a multiple of
    // info().reserve_granularity, or `bytes` is 0. It never moves the reservation elsewhere and
    // never maps over memory in use. Released by release() like any reservation.
    //
    // Where to put it: 0x0800'0000'0000 to 0x4000'0000'0000 (8 TiB to 64 TiB) held nothing at
    // start-up in any run on Windows 11 and Linux 6.6 with address randomisation on; Windows
    // keeps its heaps below 3 TiB and its images in the top TiB, Linux its executables near
    // 85-100 TiB and its libraries and stacks above 112 TiB (explorations/address_space).
    void *reserve_at( void *address, std::size_t bytes );

    // Makes [p, p + bytes) readable and writable. Committing pages that are already committed is
    // allowed and keeps their contents. Returns false on failure (on Windows when the commit
    // limit, RAM plus page file, is reached).
    bool commit( void *p, std::size_t bytes );

    // Gives the RAM of [p, p + bytes) back to the OS and makes the range inaccessible again; it
    // stays reserved, and a later commit gives zeroed pages.
    void decommit( void *p, std::size_t bytes );

    // Releases a whole reservation: `p` and `bytes` as returned by and passed to reserve().
    void release( void *p, std::size_t bytes );
  } // namespace os
} // namespace styx

#if defined( _WIN32 )

namespace styx {
  namespace os {
    inline page_info info() {
      static const page_info cached = []() {
        helpers::win32_system_info si = {};
        GetSystemInfo( reinterpret_cast<struct _SYSTEM_INFO *>( &si ) );
        return page_info{ std::size_t( si.page_size ), std::size_t( si.allocation_granularity ) };
      }();
      return cached;
    }

    inline void *reserve( std::size_t bytes ) {
      return VirtualAlloc(
        nullptr, bytes, helpers::win32_mem_reserve, helpers::win32_page_noaccess
      );
    }

    inline void *reserve_at( void *address, std::size_t bytes ) {
      const std::uintptr_t a = reinterpret_cast<std::uintptr_t>( address );
      if( a == 0 || a % info().reserve_granularity != 0 || bytes == 0 ) {
        return nullptr; // VirtualAlloc would round a misaligned address down
      }
      // A range that is in use, even in part, fails with nothing changed.
      void *p =
        VirtualAlloc( address, bytes, helpers::win32_mem_reserve, helpers::win32_page_noaccess );
      if( p != nullptr && p != address ) {
        VirtualFree( p, 0, helpers::win32_mem_release );
        return nullptr;
      }
      return p;
    }

    inline bool commit( void *p, std::size_t bytes ) {
      return VirtualAlloc( p, bytes, helpers::win32_mem_commit, helpers::win32_page_readwrite ) !=
             nullptr;
    }

    inline void decommit( void *p, std::size_t bytes ) {
      // MEM_DECOMMIT is what this call is for; MSVC's analyzer warns about it (C6250) as if
      // MEM_RELEASE had been meant.
      VirtualFree( p, bytes, helpers::win32_mem_decommit );
    }

    inline void release( void *p, std::size_t bytes ) {
      (void)bytes; // MEM_RELEASE takes size 0 and frees the whole reservation
      VirtualFree( p, 0, helpers::win32_mem_release );
    }
  } // namespace os
} // namespace styx

#else
#include <sys/mman.h>
#include <unistd.h>

// MAP_NORESERVE: don't reserve swap for the range (matters where overcommit is off). macOS has
// no such flag and needs none.
#if defined( MAP_NORESERVE )
#define STYX_MEM_MAP_NORESERVE MAP_NORESERVE
#else
#define STYX_MEM_MAP_NORESERVE 0
#endif

// MAP_FIXED_NOREPLACE (Linux 4.17): map at the address or fail with EEXIST, never over a mapping
// in use. C libraries older than the kernel lack the name, so Linux gets its value; kernels
// before 4.17 ignore the flag and treat the address as a hint, as macOS and the BSDs do without
// it, which reserve_at catches by checking the address it got.
#if defined( MAP_FIXED_NOREPLACE )
#define STYX_MEM_MAP_FIXED_NOREPLACE MAP_FIXED_NOREPLACE
#elif defined( __linux__ )
#define STYX_MEM_MAP_FIXED_NOREPLACE 0x100000
#else
#define STYX_MEM_MAP_FIXED_NOREPLACE 0
#endif

namespace styx {
  namespace os {
    inline page_info info() {
      static const page_info cached = []() {
        const std::size_t page = std::size_t( sysconf( _SC_PAGESIZE ) );
        return page_info{ page, page };
      }();
      return cached;
    }

    inline void *reserve( std::size_t bytes ) {
      void *p = mmap(
        nullptr, bytes, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | STYX_MEM_MAP_NORESERVE, -1, 0
      );
      if( p == MAP_FAILED ) {
        return nullptr;
      }
      return p;
    }

    inline void *reserve_at( void *address, std::size_t bytes ) {
      const std::uintptr_t a = reinterpret_cast<std::uintptr_t>( address );
      if( a == 0 || a % info().reserve_granularity != 0 || bytes == 0 ) {
        return nullptr;
      }
      void *p = mmap(
        address, bytes, PROT_NONE,
        MAP_PRIVATE | MAP_ANONYMOUS | STYX_MEM_MAP_NORESERVE | STYX_MEM_MAP_FIXED_NOREPLACE, -1, 0
      );
      if( p == MAP_FAILED ) {
        return nullptr;
      }
      if( p != address ) { // the address was taken as a hint and is in use
        munmap( p, bytes );
        return nullptr;
      }
      return p;
    }

    inline bool commit( void *p, std::size_t bytes ) {
      return mprotect( p, bytes, PROT_READ | PROT_WRITE ) == 0;
    }

    inline void decommit( void *p, std::size_t bytes ) {
      // Map fresh inaccessible pages over the range: drops the old pages and their RAM at once,
      // on Linux and macOS alike (mprotect alone would keep the contents, and macOS's
      // MADV_DONTNEED doesn't free right away).
      mmap(
        p, bytes, PROT_NONE, MAP_FIXED | MAP_PRIVATE | MAP_ANONYMOUS | STYX_MEM_MAP_NORESERVE, -1, 0
      );
    }

    inline void release( void *p, std::size_t bytes ) { munmap( p, bytes ); }
  } // namespace os
} // namespace styx

#undef STYX_MEM_MAP_NORESERVE
#undef STYX_MEM_MAP_FIXED_NOREPLACE
#endif

#endif // STYX_LAYER_OS
