#pragma once
#include <cstdio>
#include <cstring>
#if defined( _WIN32 )
#include <windows.h>
#else
#include <sys/mman.h>
#if defined( __APPLE__ )
#include <mach/mach.h>
#include <mach/mach_vm.h>
#endif
#endif

namespace styx {
  namespace os_test {

    // A byte pattern that differs between neighbouring bytes and pages.
    inline uint8 pattern( usize i ) { return uint8( ( i * 7 + i / 4096 + 1 ) & 0xff ); }

    inline void fill( uint8 *p, usize bytes ) {
      for( usize i = 0; i < bytes; ++i ) {
        p[i] = pattern( i );
      }
    }

    inline bool holds_pattern( const uint8 *p, usize bytes ) {
      for( usize i = 0; i < bytes; ++i ) {
        if( p[i] != pattern( i ) ) {
          return false;
        }
      }
      return true;
    }

    inline bool all_zero( const uint8 *p, usize bytes ) {
      for( usize i = 0; i < bytes; ++i ) {
        if( p[i] != 0 ) {
          return false;
        }
      }
      return true;
    }

    // TEST-ONLY HELPERS: page_state and resident_pages ask the OS about memory so the tests can
    // check what styx::mem did. styx itself never needs them: an arena knows its own state
    // (`end`, `reserved`), and asking the OS is slow (a system call; on Linux it reads and
    // parses /proc/self/maps). Don't copy them into production code to manage arenas.

    // What the OS says about the page at p, the same three states on every platform.
    enum class page { free, reserved, committed };

#if defined( _WIN32 )
    inline page page_state( const void *p ) {
      MEMORY_BASIC_INFORMATION mbi;
      VirtualQuery( p, &mbi, sizeof mbi );
      if( mbi.State == MEM_COMMIT ) {
        return page::committed;
      }
      return mbi.State == MEM_RESERVE ? page::reserved : page::free;
    }
#elif defined( __APPLE__ )
    // macOS has no /proc/self/maps; mach_vm_region reports the lowest mapping at or above `addr`,
    // so `p` is mapped iff the returned range covers it, and read+write protection means committed.
    inline page page_state( const void *p ) {
      const mach_vm_address_t        query  = reinterpret_cast<uintptr>( p );
      mach_vm_address_t              addr   = query;
      mach_vm_size_t                 size   = 0;
      vm_region_basic_info_data_64_t info   = {};
      mach_msg_type_number_t         count  = VM_REGION_BASIC_INFO_COUNT_64;
      mach_port_t                    object = MACH_PORT_NULL;
      const kern_return_t            kr     = mach_vm_region(
        mach_task_self(), &addr, &size, VM_REGION_BASIC_INFO_64,
        reinterpret_cast<vm_region_info_t>( &info ), &count, &object
      );
      if( kr != KERN_SUCCESS || query < addr || query >= addr + size ) {
        return page::free;
      }
      const vm_prot_t rw = VM_PROT_READ | VM_PROT_WRITE;
      return ( info.protection & rw ) == rw ? page::committed : page::reserved;
    }

    // How many of the pages in [p, p + bytes) are in RAM. Committed pages that were never
    // written aren't, so this can't tell committed from reserved; page_state does that.
    inline usize resident_pages( void *p, usize bytes ) {
      const usize page  = os::info().page_size;
      const usize pages = bytes / page;
      char        vec[64];
      REQUIRE( pages <= sizeof vec );
      REQUIRE( mincore( p, bytes, vec ) == 0 );
      usize n = 0;
      for( usize i = 0; i < pages; ++i ) {
        n += static_cast<unsigned char>( vec[i] ) & 1;
      }
      return n;
    }
#else
    // Linux has no reserved/committed query: styx::os reserves with PROT_NONE and commits
    // by making pages readable and writable, so the permissions of the mapping that holds p
    // (from /proc/self/maps) give the state; an address in no mapping is free.
    inline page page_state( const void *p ) {
      const unsigned long long a = reinterpret_cast<uintptr>( p );
      FILE                    *f = std::fopen( "/proc/self/maps", "r" );
      REQUIRE( f != nullptr );
      page result = page::free;
      char line[512];
      while( std::fgets( line, sizeof line, f ) != nullptr ) {
        unsigned long long lo, hi;
        char               perms[5];
        if( std::sscanf( line, "%llx-%llx %4s", &lo, &hi, perms ) == 3 && lo <= a && a < hi ) {
          result = perms[0] == 'r' && perms[1] == 'w' ? page::committed : page::reserved;
          break;
        }
      }
      std::fclose( f );
      return result;
    }

    // How many of the pages in [p, p + bytes) are in RAM. Committed pages that were never
    // written aren't, so this can't tell committed from reserved; page_state does that.
    inline usize resident_pages( void *p, usize bytes ) {
      const usize   page  = os::info().page_size;
      const usize   pages = bytes / page;
      unsigned char vec[64];
      REQUIRE( pages <= sizeof vec );
      REQUIRE( mincore( p, bytes, vec ) == 0 );
      usize n = 0;
      for( usize i = 0; i < pages; ++i ) {
        n += vec[i] & 1;
      }
      return n;
    }
#endif
  } // namespace os_test
} // namespace styx
