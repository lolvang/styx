# OS: memory pages and the clock

`styx::os` holds the operating system calls styx is built on, one plain function per call, with a
version for Windows and one for POSIX. All of styx's OS-specific code lives here. The
[memory arenas](../memory/README.md) and the [timer](../util/README.md#timer) are written against
these functions, and your code may call them too.

Include `single_headers/styx_os.h`. From `src/`, include `src/types/types.h` before
`src/os/os.h`, which does not include it itself. The layer builds on
[types](../README.md#types) only.

```cpp
#include "styx_os.h"
#include <cstdio>

using namespace styx;

int main() {
  const usize page  = os::info().page_size;
  const usize bytes = 1024 * page;

  const int64 start = os::ticks();
  char       *p     = static_cast<char *>( os::reserve( bytes ) ); // address space, no RAM yet
  if( p == nullptr || !os::commit( p, page ) ) {                   // one page can be used
    return 1;
  }
  p[0] = 1;
  os::release( p, bytes );

  const double seconds = double( os::ticks() - start ) * os::tick_seconds();
  printf( "page size %zu, took %g s\n", page, seconds );
}
```

## Memory pages

Reserve address space first, then commit pages of it as they are needed. Reserved memory costs
address space but no RAM. Committed memory can be read and written, and reads as zero until it
is first written.

```cpp
struct page_info {
  usize page_size;           // commit granularity: 4 KiB on x86-64
  usize reserve_granularity; // reservations start on multiples of this
};

page_info info();
void     *reserve( usize bytes );
void     *reserve_at( void *address, usize bytes );
bool      commit( void *p, usize bytes );
void      decommit( void *p, usize bytes );
void      release( void *p, usize bytes );
```

The addresses given to `commit` and `decommit` must lie inside one reservation, start on a page
boundary and cover whole pages (multiples of `info().page_size`).

`info` returns the page size and the reserve granularity (64 KiB on Windows, the page size
elsewhere), read from the OS once.

`reserve` returns `nullptr` on failure.

`commit` makes the range readable and writable and returns false on failure (on Windows when the
commit limit, RAM plus page file, is reached). Committing pages that are already committed is
allowed and keeps their contents.

`decommit` gives the RAM back and makes the range inaccessible again. It stays reserved, and a
later commit gives zeroed pages.

`release` frees a whole reservation, with `p` and `bytes` as returned by and passed to the
reserve call.

---

### Reserving at a chosen address

`reserve_at` is for memory that must sit at the same address in every run, such as a
[region restored from a dump](../memory/README.md#fixed-addresses-regions-and-dumps). It returns
`address`, or `nullptr` and changes nothing when any of the range is in use, when `address` is
null or not a multiple of `info().reserve_granularity`, or when `bytes` is 0. It never puts the
reservation elsewhere and never maps over memory in use.

The range from 8 TiB to 64 TiB (`0x0800'0000'0000` to `0x4000'0000'0000`) held nothing at
start-up in any run on Windows 11 and Linux 6.6 with address randomisation on; see
[explorations/address_space](../../explorations/address_space/).

```cpp
void *const at = reinterpret_cast<void *>( uintptr( 0x1000'0000'0000 ) ); // 16 TiB
void       *p  = os::reserve_at( at, 1 << 20 );
if( p != nullptr ) { // p == at
  os::release( p, 1 << 20 );
}
```

## Clock

```cpp
int64  ticks();
double tick_seconds();
```

`ticks` is the OS's high-resolution monotonic clock, raw. The count only goes forward and its
zero point is arbitrary, so use it to measure intervals. It is `QueryPerformanceCounter` on
Windows and `std::chrono::steady_clock` elsewhere. `tick_seconds` is the length of one tick in
seconds. [`timer::Timer`](../util/README.md#timer) wraps the two.

## windows.h

On Windows styx doesn't include `<windows.h>`: it declares the five Win32 functions it calls
itself ([helpers/win32.h](helpers/win32.h)), with the same types windows.h gives them, so none of
windows.h's macros (`min`, `max`, `near`, `far`, ...) reach your code through styx, and windows.h
may still be included before or after styx.

Define `STYX_INCLUDE_WINDOWS_H` to have `styx.h` or a single header include the real
`<windows.h>` first instead; the tests do, so that styx stays free of names those macros would
break.

## Files

| File or folder | What it holds |
|---|---|
| `os.h` | includes the two below |
| `memory.h`, `.inl` | the page calls, Windows and POSIX |
| `clock.h`, `.inl` | `ticks` and `tick_seconds` |
| `helpers/win32.h` | the Win32 calls and constants, declared instead of including windows.h |
