# OS: memory pages, the clock and threads

`styx::os` holds the operating system calls styx is built on, one plain function per call, with a
version for Windows and one for POSIX. All of styx's OS-specific code lives here. The [memory
arenas](../memory/README.md), the [timer](../util/README.md#timer) and the [thread
pool](../threads/README.md) are written against these functions, and your code may call them too.

Include `src/os/os.h`, or the single header `single_headers/styx_os.h`. The layer builds on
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

## Threads

For work on several threads, use the [thread pool](../threads/README.md). These are the calls it is
built on:

```cpp
struct thread {
  void ( *fn )( void *data );
  void   *data;
  uintptr handle;
};

bool   start_thread( thread &t );
void   join_thread( thread &t );
uint32 cpu_count();
uint32 core_count();
void   set_priority( priority p );
void   pause();
```

`start_thread` runs `t.fn( t.data )` on a new thread, and returns false when the OS has no more. The
struct must stay where it is until `join_thread`, which every started thread needs.

`cpu_count` counts the logical CPUs the process may use, which can be fewer than the machine has.
On macOS it is all of them. `core_count` counts the cores that these CPUs belong to, as many have
two each.

`set_priority` is for the thread that calls it: normal, low or high. Linux gives high only to those
with the right to it, and on macOS the call does nothing.

`pause` tells the CPU that the thread is in a loop that waits for another one.

---

### Tying a thread to a core

```cpp
struct cpu_set {
  uint64 bits[16]; // a bit for each logical CPU, by the OS's number
};

cpu_set core_cpus( uint32 core );       // below core_count()
cpu_set stay_on( const cpu_set &cpus ); // gives back where the thread could run before
```

`stay_on` is for the thread that calls it. Give it what it returned to let the thread go again:

```cpp
const os::cpu_set before = os::stay_on( os::core_cpus( 0 ) );
// this thread runs on the first core only
os::stay_on( before );
```

On Linux the threads that a tied thread starts are tied with it, and the three calls that count or
name CPUs see only its own when it makes them. macOS has no such call: there the sets are empty and
nothing happens.

---

### Semaphore

```cpp
os::semaphore s;
s.wait();    // sleeps until there is a post to take
s.post( 3 ); // lets three threads through
```

Posts are counted, so one made before anyone waits isn't lost. On Windows this is the fastest way
to wake many threads: 15 of them run after 12 us, against 22 when they wait for an address or a
condition variable ([explorations/thread_pool](../../explorations/thread_pool/README.md)).

## windows.h

On Windows styx doesn't include `<windows.h>`: it declares the few Win32 functions it calls
itself ([helpers/win32.h](helpers/win32.h)), with the same types windows.h gives them, so none of
windows.h's macros (`min`, `max`, `near`, `far`, ...) reach your code through styx, and windows.h
may still be included before or after styx.

Define `STYX_INCLUDE_WINDOWS_H` to have `styx.h` or a single header include the real
`<windows.h>` first instead; the tests do, so that styx stays free of names those macros would
break.

## Files

| File or folder | What it holds |
|---|---|
| `os.h` | includes the three below |
| `memory.h`, `.inl` | the page calls, Windows and POSIX |
| `clock.h`, `.inl` | `ticks` and `tick_seconds` |
| `thread.h`, `.inl` | threads, priority and the semaphore; Windows, Linux and macOS |
| `helpers/win32.h` | the Win32 calls and constants, declared instead of including windows.h |
