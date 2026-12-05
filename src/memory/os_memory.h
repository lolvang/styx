#pragma once
#include <cstddef>

namespace styx {
  namespace mem {
    // The OS page calls the arenas are built on: reserve address space, then commit pages of it
    // as they are needed. This is the only OS-specific code in styx::mem; a new platform gets its
    // own branch of these five functions in os_memory.inl.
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
  } // namespace mem
} // namespace styx

#include "os_memory.inl"
