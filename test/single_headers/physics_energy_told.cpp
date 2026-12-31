// The hook without the cap: it is told, and nothing is taken back.
static unsigned rises = 0;
#define STYX_PHYSICS_ENERGY_CAP 0
#define STYX_HOOK_ENERGY_RISE( w, body, count, had, has, moved ) ++rises
#include "energy_throws.h"

#if defined( _MSC_VER )
int __cdecl main() {
#else
int main() {
#endif
  const double furthest = furthest_jump();
  const bool   ok       = furthest > 0.5 && rises > 0;
  if( ok ) {
    std::printf( "physics_energy_told: ok\n" );
  } else {
    std::printf( "physics_energy_told: %.2f m\n", furthest );
  }
  return ok ? 0 : 1;
}
