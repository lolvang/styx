// Includes styx_batch.h alone, and uses one function of each layer it holds, so a layer
// left out fails to compile (python build.py test-headers / python build.py test-headers). -Dcompiler=msvc
#include "../../single_headers/styx_batch.h"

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

  // vecmath
  ok = ok && len( vec3( 1, 2, 2 ) ) == 3;

  // batch
  const fp64 x[3] = { 0, 5, 2 }, y[3] = {}, z[3] = {};
  ok = ok && batch::furthest_along( x, y, z, 3, vec3( 1, 0, 0 ) ) == 1;
  std::printf( "styx_batch: %s\n", ok ? "ok" : "wrong value" );
  return ok ? 0 : 1;
}
