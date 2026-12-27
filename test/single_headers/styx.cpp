// Includes styx.h alone, and uses one function of each layer it holds, so a layer
// left out fails to compile (python build.py test-headers / python build.py test-headers). -Dcompiler=msvc
#include "../../single_headers/styx.h"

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

  // util
  xor_shift::Rng32 rng( 1 );
  const fp64       r = rng.drand();
  ok                 = ok && r >= 0 && r <= 1;

  // vecmath
  ok = ok && len( vec3( 1, 2, 2 ) ) == 3;

  // batch
  const fp64 x[3] = { 0, 5, 2 }, y[3] = {}, z[3] = {};
  ok = ok && batch::furthest_along( x, y, z, 3, vec3( 1, 0, 0 ) ) == 1;

  // algo
  mem::fixed_arena    arena( 1 << 12 );
  algo::disjoint_sets sets = algo::make_disjoint_sets( 3, arena );
  ok                       = ok && algo::join( sets, 2, 1 ) && algo::find( sets, 2 ) == 1;

  // geometric
  ok = ok && support( geometric::make_sphere( vec3( 0, 0, 0 ), 2 ), vec3( 0, 1, 0 ) ).y == 2;

  // physics
  mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 20 );
  mem::growing_arena contacts_a( 1 << 16, 1 << 16, 1 << 20 ),
    contacts_b( 1 << 16, 1 << 16, 1 << 20 ), resting( 1 << 16, 1 << 16, 1 << 20 );
  physics::world         w  = physics::make_world( 1, 0, memory, contacts_a, contacts_b, resting );
  const geometric::shape s  = geometric::make_sphere( vec3( 0, 0, 0 ), 1 );
  const physics::body_id id = physics::add_body( w, s, 1, memory );
  ok                        = ok && physics::find_body( w, id )->bound >= 1;
  std::printf( "styx: %s\n", ok ? "ok" : "wrong value" );
  return ok ? 0 : 1;
}
