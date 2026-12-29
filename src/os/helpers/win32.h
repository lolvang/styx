#pragma once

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
struct _SECURITY_ATTRIBUTES;
struct _SYSTEM_LOGICAL_PROCESSOR_INFORMATION;
__declspec( dllimport ) int __stdcall  QueryPerformanceCounter( union _LARGE_INTEGER *count );
__declspec( dllimport ) int __stdcall  QueryPerformanceFrequency( union _LARGE_INTEGER *frequency );
__declspec( dllimport ) void __stdcall GetSystemInfo( struct _SYSTEM_INFO *info );
__declspec( dllimport ) void *__stdcall VirtualAlloc(
  void *address, styx_win32_size size, unsigned long type, unsigned long protect
);
__declspec( dllimport ) int __stdcall VirtualFree(
  void *address, styx_win32_size size, unsigned long type
);
__declspec( dllimport ) void *__stdcall CreateThread(
  struct _SECURITY_ATTRIBUTES *security, styx_win32_size stack,
  unsigned long( __stdcall *start )( void * ), void *data, unsigned long flags, unsigned long *id
);
__declspec( dllimport ) unsigned long __stdcall WaitForSingleObject(
  void *handle, unsigned long milliseconds
);
__declspec( dllimport ) int __stdcall   CloseHandle( void *handle );
__declspec( dllimport ) void *__stdcall GetCurrentThread( void );
__declspec( dllimport ) void *__stdcall GetCurrentProcess( void );
__declspec( dllimport ) int __stdcall   GetProcessAffinityMask(
  void *process, styx_win32_size *own, styx_win32_size *all
);
__declspec( dllimport ) styx_win32_size __stdcall SetThreadAffinityMask(
  void *thread, styx_win32_size cpus
);
__declspec( dllimport ) int __stdcall GetLogicalProcessorInformation(
  struct _SYSTEM_LOGICAL_PROCESSOR_INFORMATION *all, unsigned long *bytes
);
__declspec( dllimport ) int __stdcall   SetThreadPriority( void *thread, int priority );
__declspec( dllimport ) void *__stdcall CreateSemaphoreA(
  struct _SECURITY_ATTRIBUTES *security, long count, long most, const char *name
);
__declspec( dllimport ) int __stdcall ReleaseSemaphore( void *handle, long count, long *before );
}

namespace styx {
  namespace os {
    namespace helpers {
      // windows.h's values, under styx's own names.
      constexpr unsigned long win32_mem_commit       = 0x1000;
      constexpr unsigned long win32_mem_reserve      = 0x2000;
      constexpr unsigned long win32_mem_decommit     = 0x4000;
      constexpr unsigned long win32_mem_release      = 0x8000;
      constexpr unsigned long win32_page_noaccess    = 0x01;
      constexpr unsigned long win32_page_readwrite   = 0x04;
      constexpr unsigned long win32_infinite         = 0xffffffff;
      constexpr int           win32_priority_lowest  = -2;
      constexpr int           win32_priority_highest = 2;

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

      // SYSTEM_LOGICAL_PROCESSOR_INFORMATION's layout, for GetLogicalProcessorInformation.
      struct win32_processor_info {
        styx_win32_size    cpus;
        int                relation; // what the CPUs share: 0 for a core
        unsigned long long about[2];
      };
    } // namespace helpers
  } // namespace os
} // namespace styx

#endif
