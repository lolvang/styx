// The validations: exhaustive checks of the library's results, run by name. A test is a quick
// check of everything, run on every build; a validation runs the same checks on the large
// inputs, every pair, every size, so it takes seconds or minutes and runs only when named.
//
//   validations -l                  lists the validations and their groups
//   validations hull-grid,mem-copy  runs those (names separated by commas or spaces)
//   validations hull                runs a group; all runs every validation
//
// Arguments from the first one starting with '-' (other than -l) go to Catch, e.g. -d yes for
// each validation's time. The checks are the tests' own functions with their sizes raised, so
// this program includes the test program for its setup and helpers; its main runs only the test
// cases tagged [validation].
#define STYX_VALIDATIONS
#include "../test/tests.cpp"

#include "./geometric/collision_validation.h"
#include "./geometric/hull_validation.h"
#include "./geometric/shape_validation.h"
#include "./memory/memory_validation.h"
#include "./physics/seams_validation.h"
#include "./physics/turns_validation.h"
#include "./physics/worlds_validation.h"
#include "./threads/pool_validation.h"
#include "./vecmath/vecmath_validation.h"

#include <cstring>

namespace {
  struct validation {
    const char *name;  // its tag, and the name it runs by
    const char *group; // the group it runs with
    const char *what;
  };

  const validation validations[] = {
    { "hull-sphere-rings", "hull",
      "1,000 points on a sphere and 40 rotated prisms of 16 to 256 sides" },
    { "hull-interior-hint", "hull",
      "every interior hint on 2,000 points, at the default thresholds" },
    { "hull-random-clouds", "hull", "5 kinds of cloud from 4 to 300 points, 6 seeds each" },
    { "hull-error", "hull", "the measured error against brute force on 2,000 points" },
    { "hull-cover", "hull", "the covering budgets on 2,000 points" },
    { "hull-grid", "hull", "the grid hull against Quickhull on 3,000 snapped points" },
    { "hull-sample", "hull", "support sampling on 3,000 points" },
    { "hull-coplanar", "hull", "the coplanar list on 4,000 points" },
    { "shape-volume", "shape",
      "every core type's volume at 3 sizes and 3 radii against 100,000 samples each" },
    { "shape-mass", "shape",
      "every core type's inertia tensor at 3 sizes and 3 radii against 100,000 samples each" },
    { "collision-sat", "collision", "gjk_epa_contact on 600 box and hull pairs against the SAT" },
    { "collision-epa-pairs", "collision", "gjk_epa_contact, 16 poses of every pair of kinds" },
    { "collision-contact-pairs", "collision", "contact(), 24 poses of every pair of kinds" },
    { "collision-resting", "collision", "contact() at rest, 6 poses of every pair of kinds" },
    { "collision-gjk-brute", "collision", "GJK on 400 hull pairs against brute force" },
    { "collision-gjk-pairs", "collision", "GJK, 40 poses of every pair of kinds" },
    { "collision-gjk-seeded", "collision", "seeded GJK, 20 poses of every pair of kinds" },
    { "collision-mpr-pairs", "collision", "MPR, 2 x 20 poses of every pair of kinds" },
    { "collision-manifold-pairs", "collision", "manifold(), 24 poses of every pair of kinds" },
    { "mem-copy", "memory", "mem::copy, every size up to 300 bytes at every width" },
    { "mem-copy-stream", "memory", "mem::copy_stream, every size up to 300 bytes" },
    { "mem-equal", "memory", "mem::equal, every size and difference up to 300 bytes" },
    { "mem-compare", "memory", "mem::compare, every size and difference up to 300 bytes" },
    { "physics-borders", "physics",
      "heaps on a border that moves to and fro for 600 steps, both solvers" },
    { "physics-grid", "physics",
      "a focus over 121 piles with four kinds of grid, and balls that roll meanwhile" },
    { "physics-origin", "physics", "moving the origin under heaps that fall and that sleep" },
    { "physics-remove", "physics", "removing bodies at once or one by one from 12 worlds" },
    { "physics-resting", "physics", "the contacts of what sleeps, over 400 steps of changes" },
    { "physics-storing", "physics",
      "heaps saved and loaded, falling and asleep, whole and in parts" },
    { "physics-seams", "physics", "six bodies at five speeds over ground in pieces, both solvers" },
    { "physics-trees", "physics", "the broad phase's trees over 100 steps of random changes" },
    { "physics-wall", "physics", "the momentum of a wall that a ball hits, at four places" },
    { "physics-turns", "physics",
      "a pyramid, a stack and a chain for a minute, the solver changing every second" },
    { "physics-threads", "physics",
      "200 steps on 4 threads the same as on one, both solvers at 4 and 8 lanes" },
    { "threads-pool", "threads",
      "the thread pool under random work, 2,000 rounds on 1 thread up to more than there are "
      "CPUs" },
    { "threads-asleep", "threads", "a million jobs to a thread that is about to fall asleep" },
    { "vecmath-mat", "vecmath", "mat2, mat3 and their float twins on 20,000 inputs" },
    { "vecmath-vec", "vecmath", "the vectors and quaternions on 20,000 inputs" },
  };
  const int validation_count = int( sizeof( validations ) / sizeof( validations[0] ) );

  void print_list() {
    printf( "Validations (run by name, by group or all):\n" );
    const char *group = "";
    for( int k = 0; k < validation_count; ++k ) {
      const validation &v = validations[k];
      if( std::strcmp( v.group, group ) != 0 ) {
        group = v.group;
        printf( "\n  %s\n", group );
      }
      printf( "    %-26s %s\n", v.name, v.what );
    }
  }

  bool known( const char *name ) {
    if( std::strcmp( name, "all" ) == 0 ) {
      return true;
    }
    for( int k = 0; k < validation_count; ++k ) {
      if(
        std::strcmp( validations[k].name, name ) == 0 ||
        std::strcmp( validations[k].group, name ) == 0
      ) {
        return true;
      }
    }
    return false;
  }
} // namespace

int TEST_MAIN_CC main( int argc, char *argv[] ) {
  // The names, each a tag: the group's and each validation's tags are their names.
  static char filter[4096];
  usize       at       = 0;
  bool        list     = false;
  bool        unknown  = false;
  int         names    = 0;
  int         catch_at = argc;
  for( int i = 1; i < argc && catch_at == argc; ++i ) {
    if( std::strcmp( argv[i], "-l" ) == 0 || std::strcmp( argv[i], "--list" ) == 0 ) {
      list = true;
      continue;
    }
    if( argv[i][0] == '-' ) {
      catch_at = i;
      continue;
    }
    // names separated by commas, spaces round them not counting
    char *s = argv[i];
    while( *s != 0 ) {
      while( *s == ',' || *s == ' ' ) {
        ++s;
      }
      char *e = s;
      while( *e != 0 && *e != ',' ) {
        ++e;
      }
      char *end = e;
      while( end > s && end[-1] == ' ' ) {
        --end;
      }
      if( end > s ) {
        const char saved = *end;
        *end             = 0;
        if( !known( s ) ) {
          printf( "No validation or group named %s\n", s );
          unknown = true;
        } else {
          const char *tag = std::strcmp( s, "all" ) == 0 ? "validation" : s;
          at += usize(
            snprintf( filter + at, sizeof( filter ) - at, "%s[%s]", names > 0 ? "," : "", tag )
          );
          ++names;
        }
        *end = saved;
      }
      s = *e == ',' ? e + 1 : e;
    }
  }
  if( list || names == 0 || unknown ) {
    if( !list && names == 0 && !unknown ) {
      printf( "Name the validations to run (validations run only when named).\n\n" );
    }
    print_list();
    return list && !unknown && names == 0 ? 0 : 1;
  }
  // Catch: the program, the tag filter, a failure if a name matched no case, then the rest.
  static char  no_tests[] = "NoTests";
  static char  warn[]     = "-w";
  static char *args[256];
  int          n = 0;
  args[n++]      = argv[0];
  args[n++]      = filter;
  args[n++]      = warn;
  args[n++]      = no_tests;
  for( int i = catch_at; i < argc && n < 256; ++i ) {
    args[n++] = argv[i];
  }
  return run_catch( n, args );
}
