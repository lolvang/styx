// Includes styx_threads.h alone, and uses one function of each layer it holds, so a layer
// left out fails to compile (python build.py test-headers).
#include "../../single_headers/styx_threads.h"

#include <cstdio>

using namespace styx;

uint32 twice( const uint32 &x, thr::worker & ) { return x * 2; }

// MSVC builds the tests with another default calling convention (-Gv); main must be __cdecl.
#if defined( _MSC_VER )
int __cdecl main() {
#else
int main() {
#endif
  bool ok = true;
  // types
  uint32 u = 7;
  fp64   f = 0.5;
  ok       = ok && u == 7 && f == 0.5;

  // base
  char from[4] = { 1, 2, 3, 4 }, to[4] = {};
  mem::copy( to, from, 4 );
  ok = ok && to[3] == 4;

  // os
  ok = ok && os::ticks() != 0;

  // memory
  const char a[3] = { 1, 2, 3 }, b[3] = { 1, 2, 3 };
  ok = ok && mem::equal( a, b, 3 );

  // collections
  ok = ok && col::str_slice( "abc" ).size == 3;

  // threads
  mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 26 );
  thr::pool_options  options;
  options.threads = 2;
  thr::pool        p( arena, options );
  thr::job<uint32> j = thr::start( p.outside, twice, 21, arena );
  ok                 = ok && thr::wait( p.outside, j ) == 42;
  std::printf( "styx_threads: %s\n", ok ? "ok" : "wrong value" );
  return ok ? 0 : 1;
}
