#define _USE_MATH_DEFINES
// SIMD paths under test. The build may pass one float set (VECMATH_SSE4, VECMATH_SSE2 or
// VECMATH_FLOAT) and one double set (VECMATH_AVX2, VECMATH_AVX or VECMATH_DOUBLE);
// otherwise the fastest ones are used.
#if !defined( VECMATH_SSE4 ) && !defined( VECMATH_SSE2 ) && !defined( VECMATH_FLOAT )
#define VECMATH_SSE4
#endif
#if !defined( VECMATH_AVX2 ) && !defined( VECMATH_AVX ) && !defined( VECMATH_DOUBLE )
#define VECMATH_AVX2
#endif

#if defined( VECMATH_SSE4 )
#define VECMATH_FLOAT_SET "sse4"
#elif defined( VECMATH_SSE2 )
#define VECMATH_FLOAT_SET "sse2"
#else
#define VECMATH_FLOAT_SET "float"
#endif
#if defined( VECMATH_AVX2 )
#define VECMATH_DOUBLE_SET "avx2"
#elif defined( VECMATH_AVX )
#define VECMATH_DOUBLE_SET "avx"
#else
#define VECMATH_DOUBLE_SET "double"
#endif
//#include "../src/styx.h"
#include "../single_headers/styx.h"

#include <iostream>

using namespace styx;
std::ostream& operator<<( std::ostream& os, quat const& v ) {
  os.precision( 16 );
  os << "quat(" << v.x << "," << v.y << "," << v.z << "," << v.w << ")";
  return os;
}
std::ostream& operator<<( std::ostream& os, quatf const& v ) {
  os.precision( 16 );
  os << "quatf(" << v.x << "," << v.y << "," << v.z << "," << v.w << ")";
  return os;
}

std::ostream& operator<<( std::ostream& os, vec4 const& v ) {
  os.precision( 16 );
  os << "vec4(" << v.x << "," << v.y << "," << v.z << "," << v.w << ")";
  return os;
}
std::ostream& operator<<( std::ostream& os, vec4f const& v ) {
  os.precision( 16 );
  os << "vec4f(" << v.x << "," << v.y << "," << v.z << "," << v.w << ")";
  return os;
}

std::ostream& operator<<( std::ostream& os, vec3 const& v ) {
  os.precision( 16 );
  os << "vec3(" << v.x << "," << v.y << "," << v.z << ")";
  return os;
}
std::ostream& operator<<( std::ostream& os, vec3f const& v ) {
  os.precision( 16 );
  os << "vec3(" << v.x << "," << v.y << "," << v.z << ")";
  return os;
}

std::ostream& operator<<( std::ostream& os, vec2 const& v ) {
  os.precision( 16 );
  os << "vec2(" << v.x << "," << v.y << ")";
  return os;
}
std::ostream& operator<<( std::ostream& os, vec2f const& v ) {
  os.precision( 16 );
  os << "vec2f(" << v.x << "," << v.y << ")";
  return os;
}

std::ostream& operator<<( std::ostream& os, mat4 const& v ) {
  os.precision( 16 );
  os << "mat4(\n"
     << v._r[0].x << "," << v._r[0].y << "," << v._r[0].z << "," << v._r[0].w << ",\n"
     << v._r[1].x << "," << v._r[1].y << "," << v._r[1].z << "," << v._r[1].w << ",\n"
     << v._r[2].x << "," << v._r[2].y << "," << v._r[2].z << "," << v._r[2].w << ",\n"
     << v._r[3].x << "," << v._r[3].y << "," << v._r[3].z << "," << v._r[3].w << "\n)";
  return os;
}
std::ostream& operator<<( std::ostream& os, mat4f const& v ) {
  os.precision( 16 );
  os << "mat4f(\n"
     << v._r[0].x << "," << v._r[0].y << "," << v._r[0].z << "," << v._r[0].w << ",\n"
     << v._r[1].x << "," << v._r[1].y << "," << v._r[1].z << "," << v._r[1].w << ",\n"
     << v._r[2].x << "," << v._r[2].y << "," << v._r[2].z << "," << v._r[2].w << ",\n"
     << v._r[3].x << "," << v._r[3].y << "," << v._r[3].z << "," << v._r[3].w << "\n)";
  return os;
}

std::ostream& operator<<( std::ostream& os, mat3 const& v ) {
  os.precision( 16 );
  os << "mat3(\n"
     << v._r[0].x << "," << v._r[0].y << "," << v._r[0].z << ",\n"
     << v._r[1].x << "," << v._r[1].y << "," << v._r[1].z << ",\n"
     << v._r[2].x << "," << v._r[2].y << "," << v._r[2].z << "\n)";
  return os;
}
std::ostream& operator<<( std::ostream& os, mat3f const& v ) {
  os.precision( 16 );
  os << "mat3f(\n"
     << v._r[0].x << "," << v._r[0].y << "," << v._r[0].z << ",\n"
     << v._r[1].x << "," << v._r[1].y << "," << v._r[1].z << ",\n"
     << v._r[2].x << "," << v._r[2].y << "," << v._r[2].z << "\n)";
  return os;
}

std::ostream& operator<<( std::ostream& os, mat2 const& v ) {
  os.precision( 16 );
  os << "mat2(\n"
     << v._r[0].x << "," << v._r[0].y << ",\n"
     << v._r[1].x << "," << v._r[1].y << "\n)";
  return os;
}
std::ostream& operator<<( std::ostream& os, mat2f const& v ) {
  os.precision( 16 );
  os << "matf2(\n"
     << v._r[0].x << "," << v._r[0].y << ",\n"
     << v._r[1].x << "," << v._r[1].y << "\n)";
  return os;
}

#define CATCH_CONFIG_RUNNER
#include "catch.hpp"

#include "./math_test.h"
#include "./trig_test.h"
#include "./utils_test.h"
#include "./vecmath/mat2_test.h"
#include "./vecmath/mat2f_test.h"
#include "./vecmath/mat3_test.h"
#include "./vecmath/mat3f_test.h"
#include "./vecmath/mat4_test.h"
#include "./vecmath/mat4f_test.h"
#include "./vecmath/quat_test.h"
#include "./vecmath/quatf_test.h"
#include "./vecmath/vec2_test.h"
#include "./vecmath/vec2f_test.h"
#include "./vecmath/vec3_test.h"
#include "./vecmath/vec3f_test.h"
#include "./vecmath/vec4_test.h"
#include "./vecmath/vec4f_test.h"


bool check_compat() {
#if defined( VECMATH_SSE2 )
  bool bsse2 = true;
#else
  bool bsse2 = false;
#endif

#if defined( VECMATH_SSE4 )
  bool bsse4 = true;
#else
  bool bsse4 = false;
#endif

#if defined( VECMATH_AVX )
  bool bavx = true;
#else
  bool bavx  = false;
#endif

#if defined( VECMATH_AVX2 )
  bool bavx2 = true;
#else
  bool bavx2 = false;
#endif
  cpuinfo d;
  if( bavx && !d.AVX ) {
    printf( "Tests built with AVX but cpu does not support this\n" );
    return false;
  }
  if( bavx2 && !d.AVX2 ) {
    printf( "Tests built with AVX2 but cpu does not support this\n" );
    return false;
  }
  if( bsse2 && !d.SSE2 ) {
    printf( "Tests built with SSE2 but cpu does not support this\n" );
    return false;
  }
  if( bsse4 && !d.SSE42 ) {
    printf( "Tests built with SSE4.2 but cpu does not support this\n" );
    return false;
  }
  return true;
}


int __cdecl main( int argc, char* argv[] ) {
#if defined( VECMATH_FAST_TRIG )
  const char* trig = "fast";
#else
  const char* trig = "quality";
#endif
#if defined( VECMATH_FAST_NORM )
  const char* norm_mode = "fast";
#else
  const char* norm_mode = "exact";
#endif
  printf( "SIMD paths: float=%s double=%s, trig=%s, norm=%s\n", VECMATH_FLOAT_SET,
          VECMATH_DOUBLE_SET, trig, norm_mode );
  if( check_compat() ) {
    styx::xor_shift::Rng64 rng( (uint64)time( NULL ) );
    using styx::timer::Timer;
    Timer t      = Timer();
    fp64  tick   = t.tick();
    int   result = Catch::Session().run( argc, argv );
    tick         = t.tick();
    printf( "Tests completed in %fs \n", tick );
    return result;
  } else {
    printf( "Failed compatability test, exiting\n" );
    return 1;
  }
}
