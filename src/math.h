#pragma once
#include "../util/types.h"
#include <stdio.h>
// define FEPS and DEPS as 4*machine_epsilon for binary32 and binary64
#define FEPS ( fp32( 4 * 1.19e-07 ) )
#define DEPS ( fp64( 4 * 2.22e-16 ) )
namespace styx {
  namespace math {

    inline fp32 reps( fp32 a ) {
      int  e;
      auto b = frexp( a, &e );
      return ( e > 0 ) ? ( FEPS * fp32( 1 << ( e ) ) ) : FEPS;
    }

    inline fp64 reps( fp64 a ) {
      int  e;
      auto b = frexp( a, &e );
      return ( e > 0 ) ? ( DEPS * fp64( 1ull << ( e ) ) ) : DEPS;
    }

    inline bool close( fp32 a, fp32 b ) { return abs_def( ( a - b ) ) < reps( a ); }

    inline bool close( fp64 a, fp64 b ) { return abs_def( ( a - b ) ) < reps( a ); }


    inline fp32  sgn( fp32 val ) { return std::copysign( 1.f, val ); }
    inline fp64  sgn( fp64 val ) { return std::copysign( 1.0, val ); }
    inline int64 sgn( int64 val ) { return int64( ( 0LL <= val ) - ( val < 0LL ) ); }
    inline int32 sgn( int32 val ) { return int32( ( 0 <= val ) - ( val < 0 ) ); }


    /*
    inline bool leq(const scalar a, const scalar b)     { return close(a, b)   || a<b;  }
    inline bool geq(const scalar a, const scalar b)     { return close(a, b)   || a>b;  }
    inline bool less(const scalar a, const scalar b)    { return !(close(a, b) || a>b); }
    inline bool greater(const scalar a, const scalar b) { return !(close(a, b) || a<b); }
    inline bool close(const vec3 &a, const vec3 &b) {
      return close(a.x, b.x) && close(a.y, b.y) && close(a.z, b.z);
    }
    inline bool operator < (const vec3 &a, const vec3 &b) {
      return a.x<b.x && a.y < b.y && a.z < b.z;
    }
    inline bool operator > (const vec3 &a, const vec3 &b) {
      return a.x > b.x && a.y > b.y && a.z > b.z;
    }
    inline bool operator <= (const vec3 &a, const vec3 &b) {
      return a.x <= b.x && a.y <= b.y && a.z <= b.z;
    }
    inline bool operator >= (const vec3 &a, const vec3 &b) {
      return a.x >= b.x && a.y >= b.y && a.z >= b.z;
    }
    */
  } // namespace math
} // namespace styx
