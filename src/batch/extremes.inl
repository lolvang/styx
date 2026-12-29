#pragma once

#include "helpers/lanes.inl"

#include "helpers/extremes_level.inl"

#include "helpers/extremes_helpers.inl"

namespace styx {
  namespace batch {

    inline vec3 direction_of_pair( uint32 k ) {
      const vec3 d[direction_pairs] = { vec3( 0, 0, 1 ),   vec3( 0, 1, 0 ),  vec3( 1, 0, 0 ),
                                        vec3( 1, -1, -1 ), vec3( 1, -1, 1 ), vec3( 1, 1, -1 ),
                                        vec3( 1, 1, 1 ),   vec3( 0, 1, -1 ), vec3( 0, 1, 1 ),
                                        vec3( 1, -1, 0 ),  vec3( 1, 0, -1 ), vec3( 1, 0, 1 ),
                                        vec3( 1, 1, 0 ) };
      return d[k < direction_pairs ? k : 0];
    }

    inline direction_extremes_res direction_extremes( const vec3 *points, usize n, uint32 pairs ) {
      const helpers::points_aos p = { points };
      return helpers::direction_extremes( p, n, pairs );
    }

    inline direction_extremes_res direction_extremes(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, uint32 pairs
    ) {
      const helpers::points_soa p = { x, y, z };
      return helpers::direction_extremes( p, n, pairs );
    }

    STYX_FORCE_INLINE uint32
      furthest_along( const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &d ) {
      return helpers::furthest_along( x, y, z, n, d );
    }

    STYX_FORCE_INLINE uint32
      furthest_along( const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d ) {
      return helpers::furthest_along( x, y, z, n, d );
    }

    STYX_FORCE_INLINE uint32 furthest_along(
      const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d, fp32 bound
    ) {
      return helpers::furthest_along( x, y, z, n, d, bound );
    }

    STYX_FORCE_INLINE uint32 furthest_along_in_fp32(
      const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d, fp32 bound
    ) {
      return helpers::furthest_along_in_fp32( x, y, z, n, d, bound );
    }

    STYX_FORCE_INLINE uint32 furthest_along( const vec3 *points, usize n, const vec3 &d ) {
      return helpers::furthest_along( points, n, d );
    }

    inline extents_res extents_along(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const mat3 &m
    ) {
      const helpers::along_soa a = { x, y, z };
      return helpers::extents_along( a, n, m );
    }

    inline extents_res extents_along(
      const fp32 *x, const fp32 *y, const fp32 *z, usize n, const mat3 &m
    ) {
      const helpers::along_soa_f a = { x, y, z };
      return helpers::extents_along( a, n, m );
    }

    inline extents_res extents_along( const vec3 *points, usize n, const mat3 &m ) {
#if defined( VECMATH_HAS_AVX512 )
      const helpers::along_aos_wide a = { points };
#else
      const helpers::along_aos a = { points };
#endif
      return helpers::extents_along( a, n, m );
    }

    inline extents_res extents_along( const vec3f *points, usize n, const mat3 &m ) {
      const helpers::along_aos_f a = { points };
      return helpers::extents_along( a, n, m );
    }
  } // namespace batch
} // namespace styx
