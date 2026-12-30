#pragma once

#include "helpers/shape_helpers.inl"
#include "helpers/shape_helpersf.inl"

namespace styx {
  namespace geometric {

    // generator functions

    inline shape make_point( const vec3 &position, fp64 radius ) {
      shape_params p = {};
      return shape{ position, quat::identity(), { shape_point, radius, p } };
    }

    inline shape make_sphere( const vec3 &position, fp64 radius ) {
      return make_point( position, radius );
    }

    inline shape make_segment(
      const vec3 &position, const quat &rotation, fp64 half_length, fp64 radius
    ) {
      shape_params p = {};
      p.segment      = { half_length };
      return shape{ position, rotation, { shape_segment, radius, p } };
    }

    inline shape make_rectangle(
      const vec3 &position, const quat &rotation, fp64 half_x, fp64 half_z, fp64 radius
    ) {
      shape_params p = {};
      p.rectangle    = { half_x, half_z };
      return shape{ position, rotation, { shape_rectangle, radius, p } };
    }

    inline shape make_disc(
      const vec3 &position, const quat &rotation, fp64 disc_radius, fp64 radius
    ) {
      shape_params p = {};
      p.disc         = { disc_radius };
      return shape{ position, rotation, { shape_disc, radius, p } };
    }

    inline shape make_ellipse(
      const vec3 &position, const quat &rotation, fp64 radius_x, fp64 radius_z, fp64 radius
    ) {
      shape_params p = {};
      p.ellipse      = { radius_x, radius_z, helpers::ellipse_mean_width( radius_x, radius_z ) };
      return shape{ position, rotation, { shape_ellipse, radius, p } };
    }

    inline shape make_box(
      const vec3 &position, const quat &rotation, const vec3 &half_extents, fp64 radius
    ) {
      shape_params p = {};
      p.box          = { half_extents.x, half_extents.y, half_extents.z };
      return shape{ position, rotation, { shape_box, radius, p } };
    }

    inline shape make_ellipsoid(
      const vec3 &position, const quat &rotation, const vec3 &radii, fp64 radius
    ) {
      shape_params p = {};
      p.ellipsoid =
        { radii.x, radii.y, radii.z, helpers::ellipsoid_area( radii.x, radii.y, radii.z ),
          helpers::ellipsoid_mean_width( radii.x, radii.y, radii.z ) };
      return shape{ position, rotation, { shape_ellipsoid, radius, p } };
    }

    inline shape make_cylinder(
      const vec3 &position, const quat &rotation, fp64 half_height, fp64 cylinder_radius,
      fp64 radius
    ) {
      shape_params p = {};
      p.cylinder     = { half_height, cylinder_radius };
      return shape{ position, rotation, { shape_cylinder, radius, p } };
    }

    inline shape make_frustum(
      const vec3 &position, const quat &rotation, fp64 height, fp64 bottom_radius, fp64 top_radius,
      fp64 radius
    ) {
      // c: the centre of mass's height above the bottom cap. The core's origin goes there, and
      // the placed position moves by the same amount along the turned axis.
      fp64 c = helpers::frustum_centroid_height( height, bottom_radius, top_radius, radius );
      shape_params p = {};
      p.frustum      = { -c, height - c, bottom_radius, top_radius };
      vec3 offset    = rotate( vec3( 0, c - height / 2, 0 ), rotation );
      return shape{ position + offset, rotation, { shape_frustum, radius, p } };
    }

    // support mappings

    inline shape make_hull(
      const vec3 &position, const quat &rotation, const hull_data *hull, fp64 radius
    ) {
      shape_params p = {};
      p.hull         = { hull };
      return shape{ position, rotation, { shape_hull, radius, p } };
    }

    inline shape make_hull(
      const vec3 &position, const quat &rotation, const polygon_hull *hull, fp64 radius
    ) {
      shape_params p = {};
      p.polygon_hull = { hull };
      return shape{ position, rotation, { shape_polygon_hull, radius, p } };
    }

    inline shape make_hull(
      const vec3 &position, const quat &rotation, const hull_dataf *hull, fp64 radius
    ) {
      shape_params p = {};
      p.hullf        = { hull };
      return shape{ position, rotation, { shape_hullf, radius, p } };
    }

    inline shape make_hull(
      const vec3 &position, const quat &rotation, const polygon_hullf *hull, fp64 radius
    ) {
      shape_params p  = {};
      p.polygon_hullf = { hull };
      return shape{ position, rotation, { shape_polygon_hullf, radius, p } };
    }

    inline bool is_combined( const shape_core &core ) { return core.type == shape_combined; }

    inline vec3 support( const shape_core &core, const vec3 &d ) {
      const shape_params &p = core.params;
      vec3                res( 0, 0, 0 );
      switch( core.type ) {
        case shape_point: {
        } break;
        case shape_segment: {
          res = vec3( 0, sgn( d.y ) * p.segment.half_length, 0 );
        } break;
        case shape_rectangle: {
          res = vec3( sgn( d.x ) * p.rectangle.half_x, 0, sgn( d.z ) * p.rectangle.half_z );
        } break;
        case shape_disc: {
          res = helpers::xz_unit( d ) * p.disc.radius;
        } break;
        case shape_ellipse: {
          vec3 r( p.ellipse.radius_x, 0, p.ellipse.radius_z );
          res = helpers::ellipsoid_support( r, d );
        } break;
        case shape_box: {
          res = sgn( d ) * vec3( p.box.half_x, p.box.half_y, p.box.half_z );
        } break;
        case shape_ellipsoid: {
          vec3 r( p.ellipsoid.radius_x, p.ellipsoid.radius_y, p.ellipsoid.radius_z );
          res = helpers::ellipsoid_support( r, d );
        } break;
        case shape_cylinder: {
          res   = helpers::xz_unit( d ) * p.cylinder.radius;
          res.y = sgn( d.y ) * p.cylinder.half_height;
        } break;
        case shape_frustum: {
          // The furthest point is on one of the two rims: compare them.
          vec3 u       = helpers::xz_unit( d );
          fp64 ud      = u.x * d.x + u.z * d.z; // |d| in the xz-plane
          fp64 bottom  = p.frustum.bottom_radius * ud + p.frustum.bottom_y * d.y;
          fp64 top     = p.frustum.top_radius * ud + p.frustum.top_y * d.y;
          bool use_top = top >= bottom;
          res          = u * ( use_top ? p.frustum.top_radius : p.frustum.bottom_radius );
          res.y        = use_top ? p.frustum.top_y : p.frustum.bottom_y;
        } break;
        case shape_hull: {
#if defined( STYX_HULL_SUPPORT_TRACE )
          // An optional hook, called with the hull's data and the direction in its own frame
          // before each support query: explorations/hull_warm defines it to record them.
          STYX_HULL_SUPPORT_TRACE( p.hull.data, d );
#endif
          res = helpers::hull_support( *p.hull.data, d );
        } break;
        case shape_polygon_hull: {
          const polygon_hull &h = *p.polygon_hull.data;
          const uint32        v = batch::furthest_along( h.x, h.y, h.z, h.padded_count, d );
          res                   = vec3( h.x[v], h.y[v], h.z[v] );
        } break;
        case shape_hullf: {
          res = helpers::hull_support( *p.hullf.data, d );
        } break;
        case shape_polygon_hullf: {
          const polygon_hullf &h = *p.polygon_hullf.data;
          const uint32 v = batch::furthest_along( h.x, h.y, h.z, h.padded_count, d, h.bound );
          res            = vec3( h.x[v], h.y[v], h.z[v] );
        } break;
        case shape_combined: {
          return helpers::combined_support( core, d );
        } break;
      }
      fp64 r = core.radius;
      if( r != 0 ) {
        fp64 l = len( d );
        if( l > 0 ) {
          res += d * ( r / l );
        }
      }
      return res;
    }

    inline vec3 support( const shape &s, const vec3 &d ) {
      vec3 local = rotate( d, conj( s.rotation ) );
      return s.position + rotate( support( s.core, local ), s.rotation );
    }

    inline fp64 shape_volume( const shape_core &core ) {
      const helpers::core_measures m = helpers::measures_of( core );
      const fp64                   r = core.radius;
      return m.volume +
             r * ( m.area + r * ( 2 * helpers::pi * m.mean_width + 4 * helpers::pi / 3 * r ) );
    }

    inline fp64 shape_volume( const shape &s ) { return shape_volume( s.core ); }

    inline fp64 shape_volume_unrounded( const shape_core &core ) {
      return helpers::measures_of( core ).volume;
    }

    inline fp64 shape_volume_unrounded( const shape &s ) {
      return shape_volume_unrounded( s.core );
    }

    inline mass_properties shape_mass_properties( const shape_core &core, mem::arena_ref scratch ) {
      if( is_combined( core ) ) {
        return helpers::combined_mass( core );
      }
      return helpers::mass_of( helpers::core_moments( core, core.radius, scratch ) );
    }
    inline mass_properties shape_mass_properties( const shape &s, mem::arena_ref scratch ) {
      return shape_mass_properties( s.core, scratch );
    }
    inline mass_properties shape_mass_properties_unrounded(
      const shape_core &core, mem::arena_ref scratch
    ) {
      if( is_combined( core ) ) {
        return helpers::combined_mass( core );
      }
      return helpers::mass_of( helpers::core_moments( core, 0, scratch ) );
    }
    inline mass_properties shape_mass_properties_unrounded(
      const shape &s, mem::arena_ref scratch
    ) {
      return shape_mass_properties_unrounded( s.core, scratch );
    }

    inline mass_properties shape_mass_estimate( const shape_core &core, mem::arena_ref scratch ) {
      if( is_combined( core ) ) {
        return helpers::combined_mass( core );
      }
      const helpers::hull_solid h = helpers::hull_solid_of( core );
      if( h.solid.xx + h.solid.yy + h.solid.zz <= 0 ) { // no solid hull, or one filled by hand
        return shape_mass_properties( core, scratch );
      }
      return helpers::hull_mass_estimate( h, core.radius, shape_volume( core ) );
    }
    inline mass_properties shape_mass_estimate( const shape &s, mem::arena_ref scratch ) {
      return shape_mass_estimate( s.core, scratch );
    }

    inline fp64 bound_of( const shape_core &core ) {
      if( is_combined( core ) ) {
        return helpers::combined_bound( core );
      }
      return ( helpers::core_reach( core ) + core.radius ) * ( 1 + 1e-12 );
    }

    inline bool is_round( shape_type type ) {
      return type == shape_segment || type == shape_disc || type == shape_cylinder ||
             type == shape_frustum;
    }

  } // namespace geometric
} // namespace styx
