// Includes styx_vecmath.h then styx_collections.h, and uses one function of each layer it holds, so
// a layer left out fails to compile (python build.py test-headers / python build.py test-headers). -Dcompiler=msvc
#include "../../single_headers/styx_collections.h"
#include "../../single_headers/styx_vecmath.h"

#include <cstdio>

using namespace styx;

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

  // vecmath
  ok = ok && len( vec3( 1, 2, 2 ) ) == 3;
  std::printf( "pair_vecmath_collections: %s\n", ok ? "ok" : "wrong value" );
  return ok ? 0 : 1;
}
