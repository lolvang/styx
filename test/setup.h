#pragma once
// What every test program starts with: the options the tests build styx with, styx, printing for
// its types, Catch, and run_catch. Several objects of one program may include it, so its functions
// are inline.
#define _USE_MATH_DEFINES
// styx includes the real <windows.h> first, so a name in styx that one of its macros would break
// (near, far, small, min, max, ...) fails here as it would for code that includes windows.h
// before styx.
#define STYX_INCLUDE_WINDOWS_H
// The tests run with styx's opt-in alignment check on, so the check is compiled and exercised.
#define VECMATH_ALIGN_CHECK
// ... and with the arenas' opt-in index check on (STYX_MEM_POISON comes from the build:
// -Dmem-poison, with MSVC also -Dasan).
#define STYX_MEM_CHECK
// A full arena throws in the tests instead of printing and aborting, so a test can check that a
// push fails (the hook never returns, so the arena's abort after it isn't reached).
#include <cstring>
#include <string>
struct styx_test_mem_fail {
  std::string msg;
};
#define STYX_MEM_FAIL( msg ) \
  throw styx_test_mem_fail { msg }
// The solvers tell of steps that gave bodies far too much energy (physics/helpers/hooks.inl): the
// tests count them, and keep the last.
struct styx_test_rise {
  unsigned times, count;
  double   had, has, moved;
};
inline styx_test_rise styx_test_energy = {};
#define STYX_HOOK_ENERGY_RISE( w, body, count, had, has, moved ) \
  styx_test_energy = { styx_test_energy.times + 1, count, had, has, moved }
// CPU level under test: the build may define one (VECMATH_SCALAR, VECMATH_V1, VECMATH_V2,
// VECMATH_AVX, VECMATH_V3, VECMATH_V4); otherwise vecmath.h uses the level the compiler targets.
// STYX_TESTS_FROM_SRC is for editors (tools/compile_commands.py): clangd then sees src/, so a
// jump to a definition lands in the source rather than the generated single header.
#if defined( STYX_TESTS_FROM_SRC )
#include "../src/styx.h"
#else
#include "../single_headers/styx.h"
#endif

#include <iostream>

using namespace styx;
inline std::ostream& operator<<( std::ostream& os, quat const& v ) {
  os.precision( 16 );
  os << "quat(" << v.x << "," << v.y << "," << v.z << "," << v.w << ")";
  return os;
}
inline std::ostream& operator<<( std::ostream& os, quatf const& v ) {
  os.precision( 16 );
  os << "quatf(" << v.x << "," << v.y << "," << v.z << "," << v.w << ")";
  return os;
}

inline std::ostream& operator<<( std::ostream& os, vec4 const& v ) {
  os.precision( 16 );
  os << "vec4(" << v.x << "," << v.y << "," << v.z << "," << v.w << ")";
  return os;
}
inline std::ostream& operator<<( std::ostream& os, vec4f const& v ) {
  os.precision( 16 );
  os << "vec4f(" << v.x << "," << v.y << "," << v.z << "," << v.w << ")";
  return os;
}

inline std::ostream& operator<<( std::ostream& os, vec3 const& v ) {
  os.precision( 16 );
  os << "vec3(" << v.x << "," << v.y << "," << v.z << ")";
  return os;
}
inline std::ostream& operator<<( std::ostream& os, vec3f const& v ) {
  os.precision( 16 );
  os << "vec3(" << v.x << "," << v.y << "," << v.z << ")";
  return os;
}

inline std::ostream& operator<<( std::ostream& os, vec2 const& v ) {
  os.precision( 16 );
  os << "vec2(" << v.x << "," << v.y << ")";
  return os;
}
inline std::ostream& operator<<( std::ostream& os, vec2f const& v ) {
  os.precision( 16 );
  os << "vec2f(" << v.x << "," << v.y << ")";
  return os;
}

inline std::ostream& operator<<( std::ostream& os, mat4 const& v ) {
  os.precision( 16 );
  os << "mat4(\n"
     << v._r[0].x << "," << v._r[0].y << "," << v._r[0].z << "," << v._r[0].w << ",\n"
     << v._r[1].x << "," << v._r[1].y << "," << v._r[1].z << "," << v._r[1].w << ",\n"
     << v._r[2].x << "," << v._r[2].y << "," << v._r[2].z << "," << v._r[2].w << ",\n"
     << v._r[3].x << "," << v._r[3].y << "," << v._r[3].z << "," << v._r[3].w << "\n)";
  return os;
}
inline std::ostream& operator<<( std::ostream& os, mat4f const& v ) {
  os.precision( 16 );
  os << "mat4f(\n"
     << v._r[0].x << "," << v._r[0].y << "," << v._r[0].z << "," << v._r[0].w << ",\n"
     << v._r[1].x << "," << v._r[1].y << "," << v._r[1].z << "," << v._r[1].w << ",\n"
     << v._r[2].x << "," << v._r[2].y << "," << v._r[2].z << "," << v._r[2].w << ",\n"
     << v._r[3].x << "," << v._r[3].y << "," << v._r[3].z << "," << v._r[3].w << "\n)";
  return os;
}

inline std::ostream& operator<<( std::ostream& os, mat3 const& v ) {
  os.precision( 16 );
  os << "mat3(\n"
     << v._r[0].x << "," << v._r[0].y << "," << v._r[0].z << ",\n"
     << v._r[1].x << "," << v._r[1].y << "," << v._r[1].z << ",\n"
     << v._r[2].x << "," << v._r[2].y << "," << v._r[2].z << "\n)";
  return os;
}
inline std::ostream& operator<<( std::ostream& os, mat3f const& v ) {
  os.precision( 16 );
  os << "mat3f(\n"
     << v._r[0].x << "," << v._r[0].y << "," << v._r[0].z << ",\n"
     << v._r[1].x << "," << v._r[1].y << "," << v._r[1].z << ",\n"
     << v._r[2].x << "," << v._r[2].y << "," << v._r[2].z << "\n)";
  return os;
}

inline std::ostream& operator<<( std::ostream& os, mat2 const& v ) {
  os.precision( 16 );
  os << "mat2(\n"
     << v( 0, 0 ) << "," << v( 0, 1 ) << ",\n"
     << v( 1, 0 ) << "," << v( 1, 1 ) << "\n)";
  return os;
}
inline std::ostream& operator<<( std::ostream& os, mat2f const& v ) {
  os.precision( 16 );
  os << "matf2(\n"
     << v( 0, 0 ) << "," << v( 0, 1 ) << ",\n"
     << v( 1, 0 ) << "," << v( 1, 1 ) << "\n)";
  return os;
}

#if defined( STYX_TEST_CATCH_APART )
#include "catch.hpp"
int catch_session( int argc, char* argv[] ); // in catch.cpp
#else
#define CATCH_CONFIG_RUNNER
#include "catch.hpp"
inline int catch_session( int argc, char* argv[] ) { return Catch::Session().run( argc, argv ); }
#endif


// The instruction sets the build may use, against what the CPU has.
inline bool check_compat() {
  styx::cpuinfo d;
  bool          ok = true;
#if defined( VECMATH_HAS_SSE2 )
  if( !d.SSE2 ) {
    printf( "Tests built with SSE2 but cpu does not support this\n" );
    ok = false;
  }
#endif
#if defined( VECMATH_HAS_SSE4 )
  if( !d.SSE3 || !d.SSSE3 || !d.SSE41 || !d.SSE42 ) {
    printf( "Tests built with SSE4.2 but cpu does not support this\n" );
    ok = false;
  }
#endif
#if defined( VECMATH_HAS_AVX )
  if( !d.AVX ) {
    printf( "Tests built with AVX but cpu does not support this\n" );
    ok = false;
  }
#endif
#if defined( VECMATH_HAS_AVX2 )
  if( !d.AVX2 || !d.FMA3 ) {
    printf( "Tests built with AVX2 and FMA but cpu does not support this\n" );
    ok = false;
  }
#endif
#if defined( VECMATH_HAS_AVX512 )
  if( !d.AVX512F || !d.AVX512BW || !d.AVX512CD || !d.AVX512DQ || !d.AVX512VL ) {
    printf( "Tests built with AVX-512 but cpu does not support this\n" );
    ok = false;
  }
#endif
#if defined( VECMATH_HAS_NEON )
  if( !d.NEON ) {
    printf( "Tests built with NEON but cpu does not support this\n" );
    ok = false;
  }
#endif
  return ok;
}


// MSVC builds use another default calling convention, and main must be __cdecl; gcc has no
// __cdecl on x86-64.
#if defined( _MSC_VER )
#define TEST_MAIN_CC __cdecl
#else
#define TEST_MAIN_CC
#endif
// Prints the build's configuration, checks the CPU has its instructions, and runs Catch with
// the arguments. The tests' main, and the validations' (validations/validations.cpp) after it
// has turned their names into Catch's.
inline int run_catch( int argc, char* argv[] ) {
#if defined( VECMATH_FAST_TRIG_ON )
  const char* trig = "fast";
#else
  const char* trig = "quality";
#endif
#if defined( VECMATH_FAST_SIMD_ON )
  const char* simd_mode = "fast";
#else
  const char* simd_mode = "exact";
#endif
#if defined( VECMATH_V4 )
  const char* level = "v4";
#elif defined( VECMATH_V3 )
  const char* level = "v3";
#elif defined( VECMATH_AVX )
  const char* level = "avx";
#elif defined( VECMATH_V2 )
  const char* level = "v2";
#elif defined( VECMATH_V1 )
  const char* level = "v1";
#elif defined( VECMATH_NEON )
  const char* level = "neon";
#else
  const char* level = "scalar";
#endif
#if defined( VECMATH_HAS_AVX )
  const char* float_code = "avx";
#elif defined( VECMATH_HAS_SSE2 )
  const char* float_code = "sse";
#elif defined( VECMATH_HAS_NEON )
  const char* float_code = "neon";
#else
  const char* float_code = "float";
#endif
#if defined( VECMATH_HAS_AVX )
  const char* double_code = "avx";
#elif defined( VECMATH_HAS_SSE2 )
  const char* double_code = "sse";
#elif defined( VECMATH_HAS_NEON )
  const char* double_code = "neon";
#else
  const char* double_code = "double";
#endif
#if defined( VECMATH_HAS_FMA )
  const char* fma_mode = "yes";
#else
  const char* fma_mode = "no";
#endif
  printf(
    "CPU level: %s (float types: %s, double types: %s), fma=%s, trig=%s, simd=%s\n", level,
    float_code, double_code, fma_mode, trig, simd_mode
  );
  if( check_compat() ) {
    styx::xor_shift::Rng64 rng( (uint64)time( NULL ) );
    using styx::timer::Timer;
    Timer t      = Timer();
    fp64  tick   = t.tick();
    int   result = catch_session( argc, argv );
    tick         = t.tick();
    printf( "Completed in %fs \n", tick );
    return result;
  } else {
    printf( "Failed compatability test, exiting\n" );
    return 1;
  }
}
