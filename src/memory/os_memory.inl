#if defined( _WIN32 )
#include <windows.h>

namespace styx {
  namespace mem {
    namespace os {
      inline page_info info() {
        static const page_info cached = []() {
          SYSTEM_INFO si;
          GetSystemInfo( &si );
          return page_info{
            std::size_t( si.dwPageSize ), std::size_t( si.dwAllocationGranularity )
          };
        }();
        return cached;
      }

      inline void *reserve( std::size_t bytes ) {
        return VirtualAlloc( nullptr, bytes, MEM_RESERVE, PAGE_NOACCESS );
      }

      inline bool commit( void *p, std::size_t bytes ) {
        return VirtualAlloc( p, bytes, MEM_COMMIT, PAGE_READWRITE ) != nullptr;
      }

      inline void decommit( void *p, std::size_t bytes ) {
        // MEM_DECOMMIT is what this call is for; MSVC's analyzer warns about it (C6250) as if
        // MEM_RELEASE had been meant.
        VirtualFree( p, bytes, MEM_DECOMMIT );
      }

      inline void release( void *p, std::size_t bytes ) {
        (void)bytes; // MEM_RELEASE takes size 0 and frees the whole reservation
        VirtualFree( p, 0, MEM_RELEASE );
      }
    } // namespace os
  } // namespace mem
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

namespace styx {
  namespace mem {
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

      inline bool commit( void *p, std::size_t bytes ) {
        return mprotect( p, bytes, PROT_READ | PROT_WRITE ) == 0;
      }

      inline void decommit( void *p, std::size_t bytes ) {
        // Map fresh inaccessible pages over the range: drops the old pages and their RAM at once,
        // on Linux and macOS alike (mprotect alone would keep the contents, and macOS's
        // MADV_DONTNEED doesn't free right away).
        mmap(
          p, bytes, PROT_NONE, MAP_FIXED | MAP_PRIVATE | MAP_ANONYMOUS | STYX_MEM_MAP_NORESERVE, -1,
          0
        );
      }

      inline void release( void *p, std::size_t bytes ) { munmap( p, bytes ); }
    } // namespace os
  } // namespace mem
} // namespace styx

#undef STYX_MEM_MAP_NORESERVE
#endif
