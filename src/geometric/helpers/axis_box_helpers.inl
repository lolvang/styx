#pragma once
#include <cmath>

// Internals of axis_box.inl (namespace styx::geometric::helpers, not part of the API).

namespace styx {
  namespace geometric {
    namespace helpers {
      inline vec3 sizes_of( const vec3 &a ) { return emax( a, -a ); }
      inline vec3 roots_of( const vec3 &a ) {
        return vec3( std::sqrt( a.x ), std::sqrt( a.y ), std::sqrt( a.z ) );
      }

      // Of a core that is the same seen from the opposite side of its origin.
      inline batch::extents_res even_extents( const vec3 &most ) {
        return batch::extents_res{ -most, most };
      }

      // How far a turned hull reaches along the world's axes, by climbing to its corners. The same
      // to the bit as one pass over them, as the furthest corner's value is.
      template <class Hull>
      inline batch::extents_res climbed_extents( const Hull &h, const mat3 &m ) {
        batch::extents_res r;
        for( uint32 k = 0; k < 3; ++k ) {
          const vec3 u = m( k );
          r.most.a[k]  = hull_dot( h, hull_support_from( h, u, hull_no_warm ).vertex, u );
          r.least.a[k] = hull_dot( h, hull_support_from( h, -u, hull_no_warm ).vertex, u );
        }
        return r;
      }

      // From how many vertices six climbs are faster than one pass over all of them. Timed with
      // turned hulls of points on a sphere, each level built for its oldest CPU but v4, on Zen 5
      // with clang (2026-12-29).
#if defined( VECMATH_HAS_AVX )
      constexpr uint32 extents_climb_vertices = 4500;
#elif defined( VECMATH_HAS_SSE2 ) || defined( VECMATH_HAS_NEON )
      constexpr uint32 extents_climb_vertices = 1100;
#else
      constexpr uint32 extents_climb_vertices = 110;
#endif

      template <class Hull> inline batch::extents_res hull_extents( const Hull &h, const mat3 &m ) {
        return h.vertex_count >= extents_climb_vertices && hull_climbs( h ) ?
                 climbed_extents( h, m ) :
                 batch::extents_along( h.x, h.y, h.z, h.padded_count, m );
      }

      // How far the turned core reaches from its origin along the world's axes, without its radius.
      // For all but hulls each is a sum over the core's own axes, whose directions in the world are
      // the rows of the matrix that turns back.
      inline batch::extents_res extents_of( const quat &rotation, const shape_core &core ) {
        const shape_params &p = core.params;
        switch( core.type ) {
          case shape_point: {
            return even_extents( vec3( 0, 0, 0 ) );
          } break;
          case shape_hull: {
            return hull_extents( *p.hull.data, mat3( rotation ) );
          } break;
          case shape_hullf: {
            return hull_extents( *p.hullf.data, mat3( rotation ) );
          } break;
          case shape_polygon_hull: {
            const polygon_hull &h = *p.polygon_hull.data;
            return batch::extents_along( h.x, h.y, h.z, h.padded_count, mat3( rotation ) );
          } break;
          case shape_polygon_hullf: {
            const polygon_hullf &h = *p.polygon_hullf.data;
            return batch::extents_along( h.x, h.y, h.z, h.padded_count, mat3( rotation ) );
          } break;
          default: {
          } break;
        }
        const mat3 back( conj( rotation ) );
        const vec3 x = back( 0 ), y = back( 1 ), z = back( 2 );
        switch( core.type ) {
          case shape_segment: {
            return even_extents( sizes_of( y ) * p.segment.half_length );
          } break;
          case shape_rectangle: {
            return even_extents(
              sizes_of( x ) * p.rectangle.half_x + sizes_of( z ) * p.rectangle.half_z
            );
          } break;
          case shape_box: {
            return even_extents(
              sizes_of( x ) * p.box.half_x + sizes_of( y ) * p.box.half_y +
              sizes_of( z ) * p.box.half_z
            );
          } break;
          case shape_disc: {
            return even_extents( roots_of( x * x + z * z ) * p.disc.radius );
          } break;
          case shape_ellipse: {
            const vec3 ex = x * p.ellipse.radius_x, ez = z * p.ellipse.radius_z;
            return even_extents( roots_of( ex * ex + ez * ez ) );
          } break;
          case shape_ellipsoid: {
            const vec3 ex = x * p.ellipsoid.radius_x, ey = y * p.ellipsoid.radius_y,
                       ez = z * p.ellipsoid.radius_z;
            return even_extents( roots_of( ex * ex + ey * ey + ez * ez ) );
          } break;
          case shape_cylinder: {
            return even_extents(
              roots_of( x * x + z * z ) * p.cylinder.radius + sizes_of( y ) * p.cylinder.half_height
            );
          } break;
          case shape_frustum: { // one rim or the other
            const vec3 rim    = roots_of( x * x + z * z );
            const vec3 top    = rim * p.frustum.top_radius;
            const vec3 bottom = rim * p.frustum.bottom_radius;
            const vec3 up = y * p.frustum.top_y, down = y * p.frustum.bottom_y;
            return batch::extents_res{
              emin( up - top, down - bottom ), emax( up + top, down + bottom )
            };
          } break;
          default: {
            return even_extents( vec3( 0, 0, 0 ) );
          } break;
        }
      }

      // Larger than any box: what an empty place has, so that it meets nothing and adds nothing.
      constexpr fp32 beyond_all = 1e30f;

      // To floats, outwards. Anything further out than this is moved in to it, which keeps the
      // order of any two numbers, so boxes that met still do; and no area is more than a float
      // holds.
      constexpr fp64 furthest_box = 1e18;

      // One or two floats below x. Not std::nextafter, which is a call and ten times as slow.
      inline fp32 stepped_down( fp32 x ) { return x - ( std::fabs( x ) * 1.2e-7f + 1e-37f ); }

      inline vec3f rounded_down( const vec3 &x ) {
        return float_below( emin( vec3( furthest_box ), emax( vec3( -furthest_box ), x ) ) );
      }
      inline vec3f rounded_up( const vec3 &x ) { return -rounded_down( -x ); }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
