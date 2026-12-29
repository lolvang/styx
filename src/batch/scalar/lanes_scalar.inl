#pragma once

// The batch code's lanes in the scalar build: one double (namespace styx::batch::scalar, not
// part of the API).

namespace styx {
  namespace batch {
    namespace scalar {

      struct lanes {
        static constexpr usize width = 1;
        using reg                    = fp64;

        static STYX_FORCE_INLINE reg add( reg a, reg b ) { return a + b; }
        static STYX_FORCE_INLINE reg sub( reg a, reg b ) { return a - b; }
        static STYX_FORCE_INLINE reg emax( reg a, reg b ) { return a > b ? a : b; }
        static STYX_FORCE_INLINE reg emin( reg a, reg b ) { return a < b ? a : b; }
        static STYX_FORCE_INLINE reg mul( reg a, reg b ) { return a * b; }
        static STYX_FORCE_INLINE reg div( reg a, reg b ) { return a / b; }
        static STYX_FORCE_INLINE reg sqrt( reg a ) { return ::sqrt( a ); }
        static STYX_FORCE_INLINE reg zero() { return 0; }
        static STYX_FORCE_INLINE reg set1( fp64 a ) { return a; }
        static STYX_FORCE_INLINE reg fmadd( reg a, reg b, reg c ) {
          return styx::helpers::fmadd( a, b, c );
        }
        static STYX_FORCE_INLINE reg fmsub( reg a, reg b, reg c ) {
          return styx::helpers::fmsub( a, b, c );
        }

        using mask = bool;
        static STYX_FORCE_INLINE mask   gt( reg a, reg b ) { return a > b; }
        static STYX_FORCE_INLINE mask   lt( reg a, reg b ) { return a < b; }
        static STYX_FORCE_INLINE mask   eq( reg a, reg b ) { return a == b; }
        static STYX_FORCE_INLINE reg    hmax( reg a ) { return a; }
        static STYX_FORCE_INLINE reg    hmin( reg a ) { return a; }
        static STYX_FORCE_INLINE fp64   first( reg a ) { return a; }
        static STYX_FORCE_INLINE uint32 bits( mask m ) { return m ? 1u : 0u; }
        static STYX_FORCE_INLINE bool   any( mask m ) { return m; }
        static STYX_FORCE_INLINE reg    select( mask m, reg a, reg b ) { return m ? a : b; }
        static STYX_FORCE_INLINE void   store( fp64 *out, reg a ) { *out = a; }
        static STYX_FORCE_INLINE reg    indices( usize i, usize ) { return fp64( i ); }

        static STYX_FORCE_INLINE void load_aos(
          const vec3 *p, usize i, usize, reg &x, reg &y, reg &z
        ) {
          x = p[i].x;
          y = p[i].y;
          z = p[i].z;
        }

        static STYX_FORCE_INLINE void load_aos_full(
          const vec3 *p, usize i, reg &x, reg &y, reg &z
        ) {
          x = p[i].x;
          y = p[i].y;
          z = p[i].z;
        }

        // The same of vec3f, widened.
        static STYX_FORCE_INLINE void load_aos(
          const vec3f *p, usize i, usize, reg &x, reg &y, reg &z
        ) {
          load_aos_full( p, i, x, y, z );
        }
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3f *p, usize i, reg &x, reg &y, reg &z
        ) {
          x = fp64( p[i].x );
          y = fp64( p[i].y );
          z = fp64( p[i].z );
        }

        static STYX_FORCE_INLINE void gather_aos_full(
          const vec3 *p, const uint32 *idx, usize, reg &x, reg &y, reg &z
        ) {
          x = p[idx[0]].x;
          y = p[idx[0]].y;
          z = p[idx[0]].z;
        }
        static STYX_FORCE_INLINE void store_aos( vec3 *out, usize, reg x, reg y, reg z ) {
          out[0] = vec3( x, y, z );
        }
        static STYX_FORCE_INLINE void store( fp64 *out, usize, reg a ) { out[0] = a; }

        static STYX_FORCE_INLINE void load_strided(
          const fp64 *p, usize stride, usize i, usize, reg &x, reg &y, reg &z
        ) {
          x = p[i * stride];
          y = p[i * stride + 1];
          z = p[i * stride + 2];
        }
        static STYX_FORCE_INLINE void store_u32( uint32 *out, usize, reg a ) {
          out[0] = uint32( a );
        }

        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) { return a[0]; }
        static STYX_FORCE_INLINE reg load( const fp64 *a, usize i, usize ) { return a[i]; }
        // The same from floats, widened to doubles (exact).
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) { return fp64( a[0] ); }
        static STYX_FORCE_INLINE reg load( const fp32 *a, usize i, usize ) { return fp64( a[i] ); }
      };
      // fp32 lanes: one float, for scans that compute in fp32 (the float-shapes plan's mixed
      // precision). Only what those scans use.
      struct lanes_f {
        static constexpr usize width = 1;
        using reg                    = fp32;

        static STYX_FORCE_INLINE reg    set1( fp32 a ) { return a; }
        static STYX_FORCE_INLINE reg    add( reg a, reg b ) { return a + b; }
        static STYX_FORCE_INLINE reg    mul( reg a, reg b ) { return a * b; }
        static STYX_FORCE_INLINE reg    emax( reg a, reg b ) { return a > b ? a : b; }
        static STYX_FORCE_INLINE uint32 ge_bits( reg a, reg b ) { return a >= b ? 1u : 0u; }
        static STYX_FORCE_INLINE fp32   hmax( reg a ) { return a; }
        using mask = bool;
        static STYX_FORCE_INLINE mask gt( reg a, reg b ) { return a > b; }
        static STYX_FORCE_INLINE mask eq( reg a, reg b ) { return a == b; }
        static STYX_FORCE_INLINE reg  select( mask m, reg a, reg b ) { return m ? a : b; }
        static STYX_FORCE_INLINE reg  emin( reg a, reg b ) { return a < b ? a : b; }
        static STYX_FORCE_INLINE fp32 hmin( reg a ) { return a; }
        static STYX_FORCE_INLINE reg  indices( usize i, usize ) { return fp32( i ); }
        static STYX_FORCE_INLINE reg  iota() { return 0; }
        static STYX_FORCE_INLINE reg  loadu( const fp32 *a ) { return a[0]; }
        static STYX_FORCE_INLINE reg  load( const fp32 *a, usize i, usize ) { return a[i]; }
        static STYX_FORCE_INLINE reg  loadu( const fp64 *a ) { return fp32( a[0] ); }
        static STYX_FORCE_INLINE reg  load( const fp64 *a, usize i, usize ) { return fp32( a[i] ); }
      };
    } // namespace scalar

    namespace helpers {
      using lanes   = scalar::lanes;
      using lanes_f = scalar::lanes_f;
    } // namespace helpers
  } // namespace batch
} // namespace styx
