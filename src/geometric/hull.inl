#pragma once

#include "helpers/hull_helpers.inl"

namespace styx {
  namespace geometric {

    inline const convex_hull *make_convex_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior
    ) {
      quickhull_options options;
      options.interior = interior;
      return make_convex_hull( points, count, out, scratch, options ).hull;
    }

    inline const hull_data *make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior, fp64 tolerance
    ) {
      quickhull_options options;
      options.interior  = interior;
      options.tolerance = tolerance;
      return make_hull_data( points, count, out, scratch, options ).hull;
    }

    inline convex_hull_build make_convex_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      convex_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      const helpers::qh_build b = helpers::quickhull( points, count, out, true, options, scratch );
      r.hull                    = b.hull.full;
      r.report.budget_reached   = b.hull.budget_reached;
      r.report.build_points     = b.build_points;
      r.report.vertex_count     = r.hull->vertex_count;
      r.report.face_count       = r.hull->face_count;
      r.report.dimension        = r.hull->dimension;
      if( options.measure_error ) {
        r.report.error = helpers::hull_error_full( *r.hull, points, count, scratch );
      }
      return r;
    }

    inline hull_data_build make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      hull_data_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      const helpers::qh_build b = helpers::quickhull( points, count, out, false, options, scratch );
      r.hull                    = b.hull.lean;
      r.report.budget_reached   = b.hull.budget_reached;
      r.report.build_points     = b.build_points;
      r.report.vertex_count     = r.hull->vertex_count;
      r.report.face_count       = r.hull->face_count;
      r.report.dimension        = r.hull->dimension;
      if( options.measure_error ) {
        r.report.error = helpers::hull_error_lean( *r.hull, points, count, scratch );
      }
      return r;
    }

    inline polygon_hull_build make_polygon_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      polygon_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The lean build up to the shared form, in scratch, then the layout into out.
      const std::size_t       mark = scratch.pos();
      const helpers::qh_build b =
        helpers::quickhull( points, count, out, false, options, scratch, true );
      // The angle merge, if asked, on the form; the error is measured on the form before it,
      // since the merge changes only the faces, not the hull.
      const helpers::hull_form merged =
        options.merge_angle > 0 ?
          helpers::hull_form_merge(
            b.hull.form, options.merge_angle,
            options.merge_distance * helpers::hull_form_half_diagonal( b.hull.form ), scratch
          ) :
          b.hull.form;
      r.hull = helpers::hull_form_polygons( merged, out );
      if( options.measure_error ) {
        r.report.error = helpers::hull_error_form( b.hull.form, points, count, scratch );
      }
      r.report.build_points   = b.build_points;
      r.report.budget_reached = b.hull.budget_reached;
      r.report.vertex_count   = r.hull->vertex_count;
      r.report.face_count     = r.hull->face_count;
      r.report.dimension      = r.hull->dimension;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // the form; in one arena the hull lies above it
      }
      return r;
    }

    inline bundled_hull_build make_bundled_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      bundled_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The lean build up to the shared form, in scratch, then the layout into out.
      const std::size_t       mark = scratch.pos();
      const helpers::qh_build b =
        helpers::quickhull( points, count, out, false, options, scratch, true );
      // The angle merge, if asked, on the form; the error is measured on the form before it,
      // since the merge changes only the faces, not the hull.
      const helpers::hull_form merged =
        options.merge_angle > 0 ?
          helpers::hull_form_merge(
            b.hull.form, options.merge_angle,
            options.merge_distance * helpers::hull_form_half_diagonal( b.hull.form ), scratch
          ) :
          b.hull.form;
      r.hull = helpers::hull_form_bundled( merged, out );
      if( options.measure_error ) {
        r.report.error = helpers::hull_error_form( b.hull.form, points, count, scratch );
      }
      r.report.build_points   = b.build_points;
      r.report.budget_reached = b.hull.budget_reached;
      r.report.vertex_count   = r.hull->vertex_count;
      r.report.face_count     = r.hull->face_count;
      r.report.dimension      = r.hull->dimension;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // the form; in one arena the hull lies above it
      }
      return r;
    }

    inline half_edge_hull_build make_half_edge_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      half_edge_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The lean build up to the shared form, in scratch, then the layout into out; the error
      // is measured on the form, which has the same faces.
      const std::size_t       mark = scratch.pos();
      const helpers::qh_build b =
        helpers::quickhull( points, count, out, false, options, scratch, true );
      r.hull                  = helpers::hull_form_half_edges( b.hull.form, out, scratch );
      r.report.build_points   = b.build_points;
      r.report.budget_reached = b.hull.budget_reached;
      r.report.vertex_count   = r.hull->vertex_count;
      r.report.face_count     = r.hull->face_count;
      r.report.dimension      = r.hull->dimension;
      if( options.measure_error ) {
        r.report.error = helpers::hull_error_form( b.hull.form, points, count, scratch );
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // the form; in one arena the hull lies above it
      }
      return r;
    }

  } // namespace geometric
} // namespace styx
