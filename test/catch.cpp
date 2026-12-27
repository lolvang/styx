// Catch itself, compiled apart from the tests: it is half of what a test program takes to compile
// and never changes, so zig keeps the object. Built with STYX_TEST_CATCH_APART defined for the
// tests (build.zig); without it setup.h compiles Catch along with them.
#define CATCH_CONFIG_RUNNER
#include "./catch.hpp"

int catch_session( int argc, char* argv[] ) { return Catch::Session().run( argc, argv ); }
