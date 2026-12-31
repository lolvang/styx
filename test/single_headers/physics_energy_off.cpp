// Without the energy cap and its hook the check isn't there at all, and some bodies jump.
#define STYX_PHYSICS_ENERGY_CAP 0
#include "energy_throws.h"

#if defined( _MSC_VER )
int __cdecl main() {
#else
int main() {
#endif
  const double furthest = furthest_jump();
  const bool   ok       = furthest > 12;
  if( ok ) {
    std::printf( "physics_energy_off: ok\n" );
  } else {
    std::printf( "physics_energy_off: %.2f m\n", furthest );
  }
  return ok ? 0 : 1;
}
