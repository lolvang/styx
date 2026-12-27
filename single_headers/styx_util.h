#pragma once
// styx_util.h: generated from src/ by tools/single_header.py; edit src/, not this file.
// Any mix of styx's single headers can be included together.
// Layers: types, os, util.

// STYX_INCLUDE_WINDOWS_H: include the real <windows.h> before any of styx, as code that includes
// it first would (see os/helpers/win32.h). styx's tests define it.
#if defined( _WIN32 ) && defined( STYX_INCLUDE_WINDOWS_H )
#include <windows.h>
#endif

#ifndef STYX_LAYER_TYPES
#define STYX_LAYER_TYPES
#include <cstddef>
#include <cstdint>

// The number types every part of styx uses, in a layer of their own below all the others, so
// each part can include them without vecmath. styx code uses these names rather than the
// standard library's, so a search for std:: finds real standard library use. The integers have
// exactly their width, so structs that are dumped or read by SIMD code keep their layout.
namespace styx {
  typedef std::int8_t  int8;
  typedef std::int16_t int16;
  typedef std::int32_t int32;
  typedef std::int64_t int64;

  typedef std::uint8_t  uint8;
  typedef std::uint16_t uint16;
  typedef std::uint32_t uint32;
  typedef std::uint64_t uint64;

  typedef std::size_t    usize;   // sizes, counts and indexes: what sizeof gives
  typedef std::ptrdiff_t isize;   // the difference of two pointers
  typedef std::uintptr_t uintptr; // a pointer as an integer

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
    int64 ticks();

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
    inline int64 ticks() {
      long long now = 0; // a LARGE_INTEGER
      QueryPerformanceCounter( reinterpret_cast<union _LARGE_INTEGER *>( &now ) );
      return int64( now );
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
    inline int64 ticks() {
      return int64( std::chrono::steady_clock::now().time_since_epoch().count() );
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
      usize page_size;           // commit granularity: 4 KiB on x86-64
      usize reserve_granularity; // reservations start on multiples of this (64 KiB on
                                 // Windows, the page size elsewhere)
    };

    // The page size and reserve granularity, read from the OS once.
    page_info info();

    // Reserves `bytes` of address space, not yet usable. Returns nullptr on failure.
    void *reserve( usize bytes );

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
    void *reserve_at( void *address, usize bytes );

    // Makes [p, p + bytes) readable and writable. Committing pages that are already committed is
    // allowed and keeps their contents. Returns false on failure (on Windows when the commit
    // limit, RAM plus page file, is reached).
    bool commit( void *p, usize bytes );

    // Gives the RAM of [p, p + bytes) back to the OS and makes the range inaccessible again; it
    // stays reserved, and a later commit gives zeroed pages.
    void decommit( void *p, usize bytes );

    // Releases a whole reservation: `p` and `bytes` as returned by and passed to reserve().
    void release( void *p, usize bytes );
  } // namespace os
} // namespace styx

#if defined( _WIN32 )

namespace styx {
  namespace os {
    inline page_info info() {
      static const page_info cached = []() {
        helpers::win32_system_info si = {};
        GetSystemInfo( reinterpret_cast<struct _SYSTEM_INFO *>( &si ) );
        return page_info{ usize( si.page_size ), usize( si.allocation_granularity ) };
      }();
      return cached;
    }

    inline void *reserve( usize bytes ) {
      return VirtualAlloc(
        nullptr, bytes, helpers::win32_mem_reserve, helpers::win32_page_noaccess
      );
    }

    inline void *reserve_at( void *address, usize bytes ) {
      const uintptr a = reinterpret_cast<uintptr>( address );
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

    inline bool commit( void *p, usize bytes ) {
      return VirtualAlloc( p, bytes, helpers::win32_mem_commit, helpers::win32_page_readwrite ) !=
             nullptr;
    }

    inline void decommit( void *p, usize bytes ) {
      // MEM_DECOMMIT is what this call is for; MSVC's analyzer warns about it (C6250) as if
      // MEM_RELEASE had been meant.
      VirtualFree( p, bytes, helpers::win32_mem_decommit );
    }

    inline void release( void *p, usize bytes ) {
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
        const usize page = usize( sysconf( _SC_PAGESIZE ) );
        return page_info{ page, page };
      }();
      return cached;
    }

    inline void *reserve( usize bytes ) {
      void *p = mmap(
        nullptr, bytes, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | STYX_MEM_MAP_NORESERVE, -1, 0
      );
      if( p == MAP_FAILED ) {
        return nullptr;
      }
      return p;
    }

    inline void *reserve_at( void *address, usize bytes ) {
      const uintptr a = reinterpret_cast<uintptr>( address );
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

    inline bool commit( void *p, usize bytes ) {
      return mprotect( p, bytes, PROT_READ | PROT_WRITE ) == 0;
    }

    inline void decommit( void *p, usize bytes ) {
      // Map fresh inaccessible pages over the range: drops the old pages and their RAM at once,
      // on Linux and macOS alike (mprotect alone would keep the contents, and macOS's
      // MADV_DONTNEED doesn't free right away).
      mmap(
        p, bytes, PROT_NONE, MAP_FIXED | MAP_PRIVATE | MAP_ANONYMOUS | STYX_MEM_MAP_NORESERVE, -1, 0
      );
    }

    inline void release( void *p, usize bytes ) { munmap( p, bytes ); }
  } // namespace os
} // namespace styx

#undef STYX_MEM_MAP_NORESERVE
#undef STYX_MEM_MAP_FIXED_NOREPLACE
#endif

#endif // STYX_LAYER_OS

#ifndef STYX_LAYER_UTIL
#define STYX_LAYER_UTIL
#include <utility>


namespace styx {
  // Random number generators, made to be fast and good enough for tests, simulations and games;
  // not for cryptography. Two families with the same interface:
  //
  //   xor_shift::Rng32   4 bytes of state, period 2^32 - 1
  //   xor_shift::Rng64   8 bytes,          period 2^64 - 1
  //   split_mix::Rng32   8 bytes,          period 2^64
  //   split_mix::Rng64   8 bytes,          period 2^64
  //
  // The seed picks the start; any seed will do, 0 too, and seeds next to each other (1, 2, 3)
  // give unrelated numbers.
  //
  //   next()                 the next 32 or 64 random bits
  //   frand(), drand()       a number in [0, 1), in steps of 2^-24 (frand) and of 2^-53, or 2^-32
  //                          from an Rng32 (drand)
  //   frand( lower, upper )  the same between lower and upper; rounding may give upper itself
  //
  // Which one: split_mix is as fast or faster wherever the compiler can work on several numbers at
  // once, since its state only counts. xor_shift::Rng32 is the smallest, but never repeats a
  // number within its period, which 32 random bits would do now and then, and the lowest bits of
  // xor_shift's next() are weaker than the others (linear in the state; frand and drand are led by
  // the high ones).

  namespace split_mix {
    // The high half of Rng64's numbers.
    struct Rng32 {
      uint64 state;

      explicit Rng32( uint32 seed );
      void   reseed( uint32 seed );
      uint32 next();
      fp32   frand();
      fp64   drand();
      fp32   frand( fp32 lower, fp32 upper );
      fp64   drand( fp64 lower, fp64 upper );
    };

    // splitmix64: the state counts in steps of an odd constant, so it passes every value once, and
    // each number is the count scrambled.
    struct Rng64 {
      uint64 state;

      explicit Rng64( uint64 seed );
      void   reseed( uint64 seed );
      uint64 next();
      fp32   frand();
      fp64   drand();
      fp32   frand( fp32 lower, fp32 upper );
      fp64   drand( fp64 lower, fp64 upper );
    };
  } // namespace split_mix

  namespace xor_shift {
    // The state goes through three shifts, whose period is full (every value but 0), and each
    // number is the state times a constant. The product must not become the state: that splits
    // the period into many shorter ones.
    struct Rng32 {
      uint32 state; // never 0, where it would stay

      explicit Rng32( uint32 seed );
      void   reseed( uint32 seed );
      uint32 next();
      fp32   frand();
      fp64   drand();
      fp32   frand( fp32 lower, fp32 upper );
      fp64   drand( fp64 lower, fp64 upper );
    };

    struct Rng64 {
      uint64 state; // never 0

      explicit Rng64( uint64 seed );
      void   reseed( uint64 seed );
      uint64 next();
      fp32   frand();
      fp64   drand();
      fp32   frand( fp32 lower, fp32 upper );
      fp64   drand( fp64 lower, fp64 upper );
    };
  } // namespace xor_shift
} // namespace styx


namespace styx {
  namespace split_mix {
    namespace helpers {
      constexpr uint64 step = 0x9E3779B97F4A7C15; // 2^64 over the golden ratio, odd

      // splitmix64's scrambling: one-to-one, and every bit of z reaches all bits of the result.
      inline uint64 scramble( uint64 z ) {
        z = ( z ^ ( z >> 30 ) ) * 0xBF58476D1CE4E5B9;
        z = ( z ^ ( z >> 27 ) ) * 0x94D049BB133111EB;
        return z ^ ( z >> 31 );
      }

      // The high bits of a number as a fraction in [0, 1). They go through signed integers, which
      // convert in one instruction at every CPU level, and are exact, so 1 never comes out.
      inline fp32 unit_fp32( uint32 bits ) { return fp32( int32( bits >> 8 ) ) * 0x1p-24f; }
      inline fp32 unit_fp32( uint64 bits ) { return fp32( int32( bits >> 40 ) ) * 0x1p-24f; }
      inline fp64 unit_fp64( uint32 bits ) { return fp64( int64( bits ) ) * 0x1p-32; }
      inline fp64 unit_fp64( uint64 bits ) { return fp64( int64( bits >> 11 ) ) * 0x1p-53; }
    } // namespace helpers

    inline uint32 Rng32::next() {
      state += helpers::step;
      return uint32( helpers::scramble( state ) >> 32 );
    }
    inline uint64 Rng64::next() {
      state += helpers::step;
      return helpers::scramble( state );
    }

    inline Rng32::Rng32( uint32 seed ) { reseed( seed ); }
    inline void Rng32::reseed( uint32 seed ) { state = seed; }
    inline fp32 Rng32::frand() { return helpers::unit_fp32( next() ); }
    inline fp64 Rng32::drand() { return helpers::unit_fp64( next() ); }
    inline fp32 Rng32::frand( fp32 lower, fp32 upper ) {
      const fp32 range  = upper - lower;
      const fp32 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
    inline fp64 Rng32::drand( fp64 lower, fp64 upper ) {
      const fp64 range  = upper - lower;
      const fp64 scaled = drand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }

    inline Rng64::Rng64( uint64 seed ) { reseed( seed ); }
    inline void Rng64::reseed( uint64 seed ) { state = seed; }
    inline fp32 Rng64::frand() { return helpers::unit_fp32( next() ); }
    inline fp64 Rng64::drand() { return helpers::unit_fp64( next() ); }
    inline fp32 Rng64::frand( fp32 lower, fp32 upper ) {
      const fp32 range  = upper - lower;
      const fp32 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
    inline fp64 Rng64::drand( fp64 lower, fp64 upper ) {
      const fp64 range  = upper - lower;
      const fp64 scaled = drand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
  } // namespace split_mix

  namespace xor_shift {
    namespace helpers {
      // One step of the state. The period of the shifts is full: test/random_test.h checks it.
      inline uint32 shift_step( uint32 state ) {
        state ^= state << 3;
        state ^= state >> 13;
        state ^= state << 7;
        return state;
      }
      inline uint64 shift_step( uint64 state ) {
        state ^= state >> 12;
        state ^= state << 25;
        state ^= state >> 27;
        return state;
      }

      // The state for a seed: scrambled, so that seeds next to each other start far apart, and
      // not 0.
      inline uint64 seed_state( uint64 seed ) {
        const uint64 s = split_mix::helpers::scramble( seed + split_mix::helpers::step );
        return s != 0 ? s : split_mix::helpers::step;
      }
      inline uint32 seed_state( uint32 seed ) {
        const uint32 s = uint32( seed_state( uint64( seed ) ) >> 32 );
        return s != 0 ? s : uint32( split_mix::helpers::step >> 32 );
      }
    } // namespace helpers

    inline uint32 Rng32::next() {
      state = helpers::shift_step( state );
      return state * uint32( 0x69069 );
    }
    inline uint64 Rng64::next() {
      state = helpers::shift_step( state );
      return state * uint64( 0x2545F4914F6CDD1D );
    }

    inline Rng32::Rng32( uint32 seed ) { reseed( seed ); }
    inline void Rng32::reseed( uint32 seed ) { state = helpers::seed_state( seed ); }
    inline fp32 Rng32::frand() { return split_mix::helpers::unit_fp32( next() ); }
    inline fp64 Rng32::drand() { return split_mix::helpers::unit_fp64( next() ); }
    inline fp32 Rng32::frand( fp32 lower, fp32 upper ) {
      const fp32 range  = upper - lower;
      const fp32 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
    inline fp64 Rng32::drand( fp64 lower, fp64 upper ) {
      const fp64 range  = upper - lower;
      const fp64 scaled = drand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }

    inline Rng64::Rng64( uint64 seed ) { reseed( seed ); }
    inline void Rng64::reseed( uint64 seed ) { state = helpers::seed_state( seed ); }
    inline fp32 Rng64::frand() { return split_mix::helpers::unit_fp32( next() ); }
    inline fp64 Rng64::drand() { return split_mix::helpers::unit_fp64( next() ); }
    inline fp32 Rng64::frand( fp32 lower, fp32 upper ) {
      const fp32 range  = upper - lower;
      const fp32 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
    inline fp64 Rng64::drand( fp64 lower, fp64 upper ) {
      const fp64 range  = upper - lower;
      const fp64 scaled = drand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
  } // namespace xor_shift
} // namespace styx


namespace styx {
  namespace timer {
    // Elapsed time in seconds, over the OS's monotonic clock (styx::os::ticks). tick() returns
    // the seconds since construction or since the previous tick().
    struct Timer {
      Timer();
      fp64  tick();
      fp64  s_freq;
      int64 last;
    };
  } // namespace timer
} // namespace styx


namespace styx {
  namespace timer {
    inline Timer::Timer() : s_freq( os::tick_seconds() ), last( os::ticks() ) {}

    inline fp64 Timer::tick() {
      const int64 now     = os::ticks();
      const int64 elapsed = now - last;
      last                = now;
      return elapsed * s_freq;
    }
  } // namespace timer
} // namespace styx

#include <cstdio>

#if defined( __x86_64__ ) || defined( _M_X64 ) || defined( __i386__ ) || defined( _M_IX86 )
#define STYX_CPUINFO_X86 1
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#else
#include <cpuid.h>
#endif
#elif defined( __aarch64__ ) || defined( _M_ARM64 )
#define STYX_CPUINFO_ARM64 1
#if defined( __APPLE__ )
#include <sys/sysctl.h>
#endif
#endif

#if defined( STYX_CPUINFO_X86 )
#ifndef _XCR_XFEATURE_ENABLED_MASK
#define _XCR_XFEATURE_ENABLED_MASK 0
#endif

// CPUID and XGETBV for runtime feature detection. MSVC has intrinsics for both. clang and gcc
// use <cpuid.h> and inline asm instead, because their _xgetbv intrinsic only compiles when the
// target already enables xsave (e.g. -march=native), which a generic x86-64 build does not.
// The four registers CPUID returns.
struct cpuid_res {
  int eax, ebx, ecx, edx;
};

#if defined( _MSC_VER ) && !defined( __clang__ )
inline cpuid_res styx_cpuid( int leaf ) {
  int r[4]; // the intrinsic itself writes into an array
  __cpuidex( r, leaf, 0 );
  cpuid_res res = { r[0], r[1], r[2], r[3] };
  return res;
}
inline unsigned long long styx_xgetbv( unsigned int xcr ) { return _xgetbv( xcr ); }
#else
inline cpuid_res styx_cpuid( int leaf ) {
  unsigned int a, b, c, d; // __cpuid_count is a macro that assigns to its last 4 arguments
  __cpuid_count( (unsigned int)leaf, 0, a, b, c, d );
  cpuid_res res = { (int)a, (int)b, (int)c, (int)d };
  return res;
}
inline unsigned long long styx_xgetbv( unsigned int xcr ) {
  unsigned int lo, hi;
  __asm__ volatile( "xgetbv" : "=a"( lo ), "=d"( hi ) : "c"( xcr ) );
  return ( (unsigned long long)hi << 32 ) | lo;
}
#endif

// What the OS saves of the registers when it switches threads, as bits of XCR0: AVX needs those of
// xmm and ymm, AVX-512 also its masks and both parts of zmm. All must be set.
constexpr unsigned long long styx_avx_state    = 0x6;
constexpr unsigned long long styx_avx512_state = 0xe6;

inline bool styx_saves_state( unsigned long long xcr0, unsigned long long state ) {
  return ( xcr0 & state ) == state;
}
#elif defined( STYX_CPUINFO_ARM64 ) && defined( __APPLE__ )
inline int styx_sysctl_int( const char *name ) {
  int    v    = 0;
  size_t size = sizeof( v );
  if( sysctlbyname( name, &v, &size, nullptr, 0 ) != 0 ) {
    return 0;
  }
  return v;
}
#endif


struct cpuinfo {
  //  Misc. (x86-64)
  bool MMX         = false;
  bool x64         = false;
  bool ABM         = false; // Advanced Bit Manipulation
  bool RDRAND      = false;
  bool BMI1        = false;
  bool BMI2        = false;
  bool ADX         = false;
  bool PREFETCHWT1 = false;


  //  SIMD: 128-bit (x86-64)
  bool SSE   = false;
  bool SSE2  = false;
  bool SSE3  = false;
  bool SSSE3 = false;
  bool SSE41 = false;
  bool SSE42 = false;
  bool SSE4a = false;
  bool AES   = false;
  bool SHA   = false;


  //  SIMD: 256-bit (x86-64)
  bool AVX  = false;
  bool XOP  = false;
  bool FMA3 = false;
  bool FMA4 = false;
  bool AVX2 = false;


  //  SIMD: 512-bit (x86-64)
  bool AVX512F    = false; //  AVX512 Foundation
  bool AVX512CD   = false; //  AVX512 Conflict Detection
  bool AVX512PF   = false; //  AVX512 Prefetch
  bool AVX512ER   = false; //  AVX512 Exponential + Reciprocal
  bool AVX512VL   = false; //  AVX512 Vector Length Extensions
  bool AVX512BW   = false; //  AVX512 Byte + Word
  bool AVX512DQ   = false; //  AVX512 Doubleword + Quadword
  bool AVX512IFMA = false; //  AVX512 Integer 52-bit Fused Multiply-Add
  bool AVX512VBMI = false; //  AVX512 Vector Byte Manipulation Instructions


  //  ARM64 (Apple Silicon / AArch64)
  bool ARM64        = false;
  bool NEON         = false;
  bool ARM_FMA      = false;
  bool ARM_FP16     = false;
  bool ARM_DOTPROD  = false;
  bool ARM_I8MM     = false;
  bool ARM_BF16     = false;
  bool ARM_SME      = false;
  bool ARM_SME2     = false;
  bool ARM_SME_F64  = false;
  int  ARM_SME_SVL  = 0; // Streaming SVE vector length in bytes (0 if no SME)


  cpuinfo() {
#if defined( STYX_CPUINFO_X86 )
    cpuid_res info = styx_cpuid( 0 );
    int       nIds = info.eax;

    info            = styx_cpuid( 0x80000000 );
    unsigned nExIds = info.eax;

    //  Detect Features
    if( nIds >= 0x00000001 ) {
      info = styx_cpuid( 0x00000001 );
      MMX  = ( info.edx & ( (int)1 << 23 ) ) != 0;
      SSE  = ( info.edx & ( (int)1 << 25 ) ) != 0;
      SSE2 = ( info.edx & ( (int)1 << 26 ) ) != 0;
      SSE3 = ( info.ecx & ( (int)1 << 0 ) ) != 0;

      SSSE3 = ( info.ecx & ( (int)1 << 9 ) ) != 0;
      SSE41 = ( info.ecx & ( (int)1 << 19 ) ) != 0;
      SSE42 = ( info.ecx & ( (int)1 << 20 ) ) != 0;
      AES   = ( info.ecx & ( (int)1 << 25 ) ) != 0;

      AVX  = ( info.ecx & ( (int)1 << 28 ) ) != 0;
      FMA3 = ( info.ecx & ( (int)1 << 12 ) ) != 0;

      RDRAND = ( info.ecx & ( (int)1 << 30 ) ) != 0;
    }
    if( nIds >= 0x00000007 ) {
      info = styx_cpuid( 0x00000007 );
      AVX2 = ( info.ebx & ( (int)1 << 5 ) ) != 0;

      BMI1        = ( info.ebx & ( (int)1 << 3 ) ) != 0;
      BMI2        = ( info.ebx & ( (int)1 << 8 ) ) != 0;
      ADX         = ( info.ebx & ( (int)1 << 19 ) ) != 0;
      SHA         = ( info.ebx & ( (int)1 << 29 ) ) != 0;
      PREFETCHWT1 = ( info.ecx & ( (int)1 << 0 ) ) != 0;

      AVX512F    = ( info.ebx & ( (int)1 << 16 ) ) != 0;
      AVX512CD   = ( info.ebx & ( (int)1 << 28 ) ) != 0;
      AVX512PF   = ( info.ebx & ( (int)1 << 26 ) ) != 0;
      AVX512ER   = ( info.ebx & ( (int)1 << 27 ) ) != 0;
      AVX512VL   = ( info.ebx & ( (int)1 << 31 ) ) != 0;
      AVX512BW   = ( info.ebx & ( (int)1 << 30 ) ) != 0;
      AVX512DQ   = ( info.ebx & ( (int)1 << 17 ) ) != 0;
      AVX512IFMA = ( info.ebx & ( (int)1 << 21 ) ) != 0;
      AVX512VBMI = ( info.ecx & ( (int)1 << 1 ) ) != 0;
    }
    if( nExIds >= 0x80000001 ) {
      info  = styx_cpuid( 0x80000001 );
      x64   = ( info.edx & ( (int)1 << 29 ) ) != 0;
      ABM   = ( info.ecx & ( (int)1 << 5 ) ) != 0;
      SSE4a = ( info.ecx & ( (int)1 << 6 ) ) != 0;
      FMA4  = ( info.ecx & ( (int)1 << 16 ) ) != 0;
      XOP   = ( info.ecx & ( (int)1 << 11 ) ) != 0;
    }
    bool avx_256_sup = false;
    bool avx_512_sup = false;

    // Checking for AVX requires 3 things:
    // 1) CPUID indicates that the OS uses XSAVE and XRSTORE
    //     instructions (allowing saving YMM registers on context
    //     switch)
    // 2) CPUID indicates support for AVX
    // 3) XGETBV indicates the AVX registers will be saved and
    //     restored on context switch
    //
    // Note that XGETBV is only available on 686 or later CPUs, so
    // the instruction needs to be conditionally run.
    cpuid_res cpuInfo             = styx_cpuid( 1 );
    bool      osUsesXSAVE_XRSTORE = cpuInfo.ecx & ( 1 << 27 ) || false;
    if( osUsesXSAVE_XRSTORE ) {
      // Check if the OS will save the YMM registers
      unsigned long long xcrFeatureMask = styx_xgetbv( _XCR_XFEATURE_ENABLED_MASK );
      avx_256_sup                       = styx_saves_state( xcrFeatureMask, styx_avx_state );
      avx_512_sup                       = styx_saves_state( xcrFeatureMask, styx_avx512_state );
    }
    AVX  = AVX && avx_256_sup;
    AVX2 = AVX2 && avx_256_sup;
    FMA3 = FMA3 && avx_256_sup; // these work on ymm registers too
    FMA4 = FMA4 && avx_256_sup;
    XOP  = XOP && avx_256_sup;

    AVX512F    = AVX512F && avx_512_sup;
    AVX512CD   = AVX512CD && avx_512_sup;
    AVX512PF   = AVX512PF && avx_512_sup;
    AVX512ER   = AVX512ER && avx_512_sup;
    AVX512VL   = AVX512VL && avx_512_sup;
    AVX512BW   = AVX512BW && avx_512_sup;
    AVX512DQ   = AVX512DQ && avx_512_sup;
    AVX512IFMA = AVX512IFMA && avx_512_sup;
    AVX512VBMI = AVX512VBMI && avx_512_sup;
#elif defined( STYX_CPUINFO_ARM64 )
    ARM64   = true;
    NEON    = true; // Mandatory in AArch64
    ARM_FMA = true; // Mandatory in AArch64
#if defined( __APPLE__ )
    NEON        = styx_sysctl_int( "hw.optional.arm.AdvSIMD" ) != 0 ||
                  styx_sysctl_int( "hw.optional.neon" ) != 0;
    ARM_FP16    = styx_sysctl_int( "hw.optional.arm.FEAT_FP16" ) != 0;
    ARM_DOTPROD = styx_sysctl_int( "hw.optional.arm.FEAT_DotProd" ) != 0;
    ARM_I8MM    = styx_sysctl_int( "hw.optional.arm.FEAT_I8MM" ) != 0;
    ARM_BF16    = styx_sysctl_int( "hw.optional.arm.FEAT_BF16" ) != 0;
    ARM_SME     = styx_sysctl_int( "hw.optional.arm.FEAT_SME" ) != 0;
    ARM_SME2    = styx_sysctl_int( "hw.optional.arm.FEAT_SME2" ) != 0;
    ARM_SME_F64 = styx_sysctl_int( "hw.optional.arm.FEAT_SME_F64F64" ) != 0;
    ARM_SME_SVL = ARM_SME ? styx_sysctl_int( "hw.optional.arm.sme_max_svl_b" ) : 0;
#endif
#endif
  }

  void print_support() const {
#if defined( STYX_CPUINFO_ARM64 )
    printf( "ARM64        = %s\n", ARM64 ? "true" : "false" );
    printf( "NEON         = %s\n", NEON ? "true" : "false" );
    printf( "ARM_FMA      = %s\n", ARM_FMA ? "true" : "false" );
    printf( "ARM_FP16     = %s\n", ARM_FP16 ? "true" : "false" );
    printf( "ARM_DOTPROD  = %s\n", ARM_DOTPROD ? "true" : "false" );
    printf( "ARM_I8MM     = %s\n", ARM_I8MM ? "true" : "false" );
    printf( "ARM_BF16     = %s\n", ARM_BF16 ? "true" : "false" );
    printf( "ARM_SME      = %s\n", ARM_SME ? "true" : "false" );
    printf( "ARM_SME2     = %s\n", ARM_SME2 ? "true" : "false" );
    printf( "ARM_SME_F64  = %s\n", ARM_SME_F64 ? "true" : "false" );
    printf( "ARM_SME_SVL  = %d bytes\n", ARM_SME_SVL );
#else
    printf( "MMX          = %s\n", MMX ? "true" : "false" );
    printf( "x64          = %s\n", x64 ? "true" : "false" );
    printf( "ABM          = %s\n", ABM ? "true" : "false" );
    printf( "RDRAND       = %s\n", RDRAND ? "true" : "false" );
    printf( "BMI1         = %s\n", BMI1 ? "true" : "false" );
    printf( "BMI2         = %s\n", BMI2 ? "true" : "false" );
    printf( "ADX          = %s\n", ADX ? "true" : "false" );
    printf( "PREFETCHWT1  = %s\n", PREFETCHWT1 ? "true" : "false" );

    printf( "\nSIMD: 128-bit operations:\n" );
    printf( "SSE          = %s\n", SSE ? "true" : "false" );
    printf( "SSE2         = %s\n", SSE2 ? "true" : "false" );
    printf( "SSE3         = %s\n", SSE3 ? "true" : "false" );
    printf( "SSSE3        = %s\n", SSSE3 ? "true" : "false" );
    printf( "SSE41        = %s\n", SSE41 ? "true" : "false" );
    printf( "SSE42        = %s\n", SSE42 ? "true" : "false" );
    printf( "SSE4a        = %s\n", SSE4a ? "true" : "false" );
    printf( "AES          = %s\n", AES ? "true" : "false" );
    printf( "SHA          = %s\n", SHA ? "true" : "false" );

    printf( "\nSIMD: 256-bit operations:\n" );
    printf( "AVX          = %s\n", AVX ? "true" : "false" );
    printf( "XOP          = %s\n", XOP ? "true" : "false" );
    printf( "FMA3         = %s\n", FMA3 ? "true" : "false" );
    printf( "FMA4         = %s\n", FMA4 ? "true" : "false" );
    printf( "AVX2         = %s\n", AVX2 ? "true" : "false" );

    printf( "\nSIMD: 512-bit operations:\n" );
    printf( "AVX512F      = %s\n", AVX512F ? "true" : "false" );
    printf( "AVX512CD     = %s\n", AVX512CD ? "true" : "false" );
    printf( "AVX512PF     = %s\n", AVX512PF ? "true" : "false" );
    printf( "AVX512ER     = %s\n", AVX512ER ? "true" : "false" );
    printf( "AVX512VL     = %s\n", AVX512VL ? "true" : "false" );
    printf( "AVX512BW     = %s\n", AVX512BW ? "true" : "false" );
    printf( "AVX512DQ     = %s\n", AVX512DQ ? "true" : "false" );
    printf( "AVX512IFMA   = %s\n", AVX512IFMA ? "true" : "false" );
    printf( "AVX512VBMI   = %s\n", AVX512VBMI ? "true" : "false" );
#endif
  }
};

#undef STYX_CPUINFO_X86
#undef STYX_CPUINFO_ARM64

namespace styx {
  namespace util {
    template <class T> void swap( T &a, T &b ) {
      T tmp( std::move( a ) );
      a = std::move( b );
      b = std::move( tmp );
    }
  } // namespace util
} // namespace styx

#endif // STYX_LAYER_UTIL
