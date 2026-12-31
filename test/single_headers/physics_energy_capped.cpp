// The energy cap as it is by default, with nobody told.

#include "energy_throws.h"

#if defined( _MSC_VER )
int __cdecl main() {
#else
int main() {
#endif
  const double furthest = furthest_jump();
  const bool   ok       = furthest < 0.5;
  if( ok ) {
    std::printf( "physics_energy_capped: ok\n" );
  } else {
    std::printf( "physics_energy_capped: %.2f m\n", furthest );
  }
  return ok ? 0 : 1;
}
