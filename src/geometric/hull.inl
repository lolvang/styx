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
      if( helpers::hull_covers( options ) ) {
        // a covering hull: the exact hull of its points, built as this layout
        const std::size_t                mark = scratch.pos();
        const helpers::hull_cover_points c = helpers::hull_cover( points, count, options, scratch );
        if( c.count > 0 ) {
          r = make_convex_hull(
            c.points, c.count, out, scratch, helpers::hull_cover_build_options( options )
          );
          r.report.input_points   = count;
          r.report.build_points   = c.build_points;
          r.report.budget_reached = c.budget_reached;
          if( options.measure_error ) {
            const helpers::hull_cover_measures m =
              helpers::hull_cover_measure( c, points, count, scratch );
            r.report.error     = m.error;
            r.report.overshoot = m.overshoot;
          }
          if( !out.same_arena( scratch ) ) {
            scratch.pop( scratch.pos() - mark );
          }
          return r;
        }
        scratch.pop( scratch.pos() - mark );
      }
      const helpers::qh_build b = helpers::quickhull( points, count, out, true, options, scratch );
      r.hull                    = b.hull.full;
      r.report.budget_reached   = b.hull.budget_reached;
      r.report.build_points     = b.build_points;
      r.report.vertex_count     = r.hull->vertex_count;
      r.report.face_count       = r.hull->face_count;
      r.report.dimension        = r.hull->dimension;
      if( options.measure_error ) {
        r.report.error     = helpers::hull_error_full( *r.hull, points, count, scratch );
        r.report.overshoot = 0; // its vertices are input points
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
      if( helpers::hull_covers( options ) ) {
        // a covering hull: the exact hull of its points, built as this layout
        const std::size_t                mark = scratch.pos();
        const helpers::hull_cover_points c = helpers::hull_cover( points, count, options, scratch );
        if( c.count > 0 ) {
          r = make_hull_data(
            c.points, c.count, out, scratch, helpers::hull_cover_build_options( options )
          );
          r.report.input_points   = count;
          r.report.build_points   = c.build_points;
          r.report.budget_reached = c.budget_reached;
          if( options.measure_error ) {
            const helpers::hull_cover_measures m =
              helpers::hull_cover_measure( c, points, count, scratch );
            r.report.error     = m.error;
            r.report.overshoot = m.overshoot;
          }
          if( !out.same_arena( scratch ) ) {
            scratch.pop( scratch.pos() - mark );
          }
          return r;
        }
        scratch.pop( scratch.pos() - mark );
      }
      const helpers::qh_build b = helpers::quickhull( points, count, out, false, options, scratch );
      r.hull                    = b.hull.lean;
      r.report.budget_reached   = b.hull.budget_reached;
      r.report.build_points     = b.build_points;
      r.report.vertex_count     = r.hull->vertex_count;
      r.report.face_count       = r.hull->face_count;
      r.report.dimension        = r.hull->dimension;
      if( options.measure_error ) {
        r.report.error     = helpers::hull_error_lean( *r.hull, points, count, scratch );
        r.report.overshoot = 0; // its vertices are input points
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
      if( helpers::hull_covers( options ) ) {
        // a covering hull: the exact hull of its points, built as this layout
        const std::size_t                mark = scratch.pos();
        const helpers::hull_cover_points c = helpers::hull_cover( points, count, options, scratch );
        if( c.count > 0 ) {
          r = make_polygon_hull(
            c.points, c.count, out, scratch, helpers::hull_cover_build_options( options )
          );
          r.report.input_points   = count;
          r.report.build_points   = c.build_points;
          r.report.budget_reached = c.budget_reached;
          if( options.measure_error ) {
            const helpers::hull_cover_measures m =
              helpers::hull_cover_measure( c, points, count, scratch );
            r.report.error     = m.error;
            r.report.overshoot = m.overshoot;
          }
          if( !out.same_arena( scratch ) ) {
            scratch.pop( scratch.pos() - mark );
          }
          return r;
        }
        scratch.pop( scratch.pos() - mark );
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
        r.report.error     = helpers::hull_error_form( b.hull.form, points, count, scratch );
        r.report.overshoot = 0; // its vertices are input points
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
      if( helpers::hull_covers( options ) ) {
        // a covering hull: the exact hull of its points, built as this layout
        const std::size_t                mark = scratch.pos();
        const helpers::hull_cover_points c = helpers::hull_cover( points, count, options, scratch );
        if( c.count > 0 ) {
          r = make_bundled_hull(
            c.points, c.count, out, scratch, helpers::hull_cover_build_options( options )
          );
          r.report.input_points   = count;
          r.report.build_points   = c.build_points;
          r.report.budget_reached = c.budget_reached;
          if( options.measure_error ) {
            const helpers::hull_cover_measures m =
              helpers::hull_cover_measure( c, points, count, scratch );
            r.report.error     = m.error;
            r.report.overshoot = m.overshoot;
          }
          if( !out.same_arena( scratch ) ) {
            scratch.pop( scratch.pos() - mark );
          }
          return r;
        }
        scratch.pop( scratch.pos() - mark );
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
        r.report.error     = helpers::hull_error_form( b.hull.form, points, count, scratch );
        r.report.overshoot = 0; // its vertices are input points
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
      if( helpers::hull_covers( options ) ) {
        // a covering hull: the exact hull of its points, built as this layout
        const std::size_t                mark = scratch.pos();
        const helpers::hull_cover_points c = helpers::hull_cover( points, count, options, scratch );
        if( c.count > 0 ) {
          r = make_half_edge_hull(
            c.points, c.count, out, scratch, helpers::hull_cover_build_options( options )
          );
          r.report.input_points   = count;
          r.report.build_points   = c.build_points;
          r.report.budget_reached = c.budget_reached;
          if( options.measure_error ) {
            const helpers::hull_cover_measures m =
              helpers::hull_cover_measure( c, points, count, scratch );
            r.report.error     = m.error;
            r.report.overshoot = m.overshoot;
          }
          if( !out.same_arena( scratch ) ) {
            scratch.pop( scratch.pos() - mark );
          }
          return r;
        }
        scratch.pop( scratch.pos() - mark );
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
        r.report.error     = helpers::hull_error_form( b.hull.form, points, count, scratch );
        r.report.overshoot = 0; // its vertices are input points
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // the form; in one arena the hull lies above it
      }
      return r;
    }

    // ---- Gift wrapping ---------------------------------------------------------------------

    inline convex_hull_build make_convex_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const gift_wrap_options &options
    ) {
      convex_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      const helpers::gw_build g = helpers::gift_wrap_build( points, count, out, true, scratch );
      r.hull                    = g.build.hull.full;
      r.report.build_points     = g.build.build_points;
      r.report.fallback         = g.fallback;
      r.report.vertex_count     = r.hull->vertex_count;
      r.report.face_count       = r.hull->face_count;
      r.report.dimension        = r.hull->dimension;
      if( options.measure_error ) {
        r.report.error     = helpers::hull_error_full( *r.hull, points, count, scratch );
        r.report.overshoot = 0; // its vertices are input points
      }
      return r;
    }

    inline hull_data_build make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const gift_wrap_options &options
    ) {
      hull_data_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      const helpers::gw_build g = helpers::gift_wrap_build( points, count, out, false, scratch );
      r.hull                    = g.build.hull.lean;
      r.report.build_points     = g.build.build_points;
      r.report.fallback         = g.fallback;
      r.report.vertex_count     = r.hull->vertex_count;
      r.report.face_count       = r.hull->face_count;
      r.report.dimension        = r.hull->dimension;
      if( options.measure_error ) {
        r.report.error     = helpers::hull_error_lean( *r.hull, points, count, scratch );
        r.report.overshoot = 0; // its vertices are input points
      }
      return r;
    }

    inline polygon_hull_build make_polygon_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const gift_wrap_options &options
    ) {
      polygon_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The build up to the shared form, in scratch, then the layout into out.
      const std::size_t       mark = scratch.pos();
      const helpers::gw_build g =
        helpers::gift_wrap_build( points, count, out, false, scratch, true );
      r.hull                = helpers::hull_form_polygons( g.build.hull.form, out );
      r.report.build_points = g.build.build_points;
      r.report.fallback     = g.fallback;
      r.report.vertex_count = r.hull->vertex_count;
      r.report.face_count   = r.hull->face_count;
      r.report.dimension    = r.hull->dimension;
      if( options.measure_error ) {
        r.report.error     = helpers::hull_error_form( g.build.hull.form, points, count, scratch );
        r.report.overshoot = 0; // its vertices are input points
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // the form; in one arena the hull lies above it
      }
      return r;
    }

    inline bundled_hull_build make_bundled_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const gift_wrap_options &options
    ) {
      bundled_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The build up to the shared form, in scratch, then the layout into out.
      const std::size_t       mark = scratch.pos();
      const helpers::gw_build g =
        helpers::gift_wrap_build( points, count, out, false, scratch, true );
      r.hull                = helpers::hull_form_bundled( g.build.hull.form, out );
      r.report.build_points = g.build.build_points;
      r.report.fallback     = g.fallback;
      r.report.vertex_count = r.hull->vertex_count;
      r.report.face_count   = r.hull->face_count;
      r.report.dimension    = r.hull->dimension;
      if( options.measure_error ) {
        r.report.error     = helpers::hull_error_form( g.build.hull.form, points, count, scratch );
        r.report.overshoot = 0; // its vertices are input points
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // the form; in one arena the hull lies above it
      }
      return r;
    }

    inline half_edge_hull_build make_half_edge_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const gift_wrap_options &options
    ) {
      half_edge_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The build up to the shared form, in scratch, then the layout into out.
      const std::size_t       mark = scratch.pos();
      const helpers::gw_build g =
        helpers::gift_wrap_build( points, count, out, false, scratch, true );
      r.hull                = helpers::hull_form_half_edges( g.build.hull.form, out, scratch );
      r.report.build_points = g.build.build_points;
      r.report.fallback     = g.fallback;
      r.report.vertex_count = r.hull->vertex_count;
      r.report.face_count   = r.hull->face_count;
      r.report.dimension    = r.hull->dimension;
      if( options.measure_error ) {
        r.report.error     = helpers::hull_error_form( g.build.hull.form, points, count, scratch );
        r.report.overshoot = 0; // its vertices are input points
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // the form; in one arena the hull lies above it
      }
      return r;
    }

    // ---- The exact grid hull ----------------------------------------------------------------

    inline convex_hull_build make_convex_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      convex_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The build up to the shared form, in scratch, then the layout into out.
      const std::size_t       mark = scratch.pos();
      const helpers::gh_built g    = helpers::grid_hull_form(
        points, count, options.resolution, options.measure_error, scratch
      );
      r.hull                = helpers::hull_form_full( g.form, out, scratch );
      r.report.build_points = g.build_points;
      r.report.vertex_count = r.hull->vertex_count;
      r.report.face_count   = r.hull->face_count;
      r.report.dimension    = r.hull->dimension;
      r.report.error        = g.error;
      r.report.overshoot    = g.overshoot;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // the form; in one arena the hull lies above it
      }
      return r;
    }

    inline hull_data_build make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      hull_data_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The build up to the shared form, in scratch, then the layout into out.
      const std::size_t       mark = scratch.pos();
      const helpers::gh_built g    = helpers::grid_hull_form(
        points, count, options.resolution, options.measure_error, scratch
      );
      r.hull                = helpers::hull_form_lean( g.form, out, scratch );
      r.report.build_points = g.build_points;
      r.report.vertex_count = r.hull->vertex_count;
      r.report.face_count   = r.hull->face_count;
      r.report.dimension    = r.hull->dimension;
      r.report.error        = g.error;
      r.report.overshoot    = g.overshoot;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // the form; in one arena the hull lies above it
      }
      return r;
    }

    inline polygon_hull_build make_polygon_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      polygon_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The build up to the shared form, in scratch, then the layout into out.
      const std::size_t       mark = scratch.pos();
      const helpers::gh_built g    = helpers::grid_hull_form(
        points, count, options.resolution, options.measure_error, scratch
      );
      r.hull                = helpers::hull_form_polygons( g.form, out );
      r.report.build_points = g.build_points;
      r.report.vertex_count = r.hull->vertex_count;
      r.report.face_count   = r.hull->face_count;
      r.report.dimension    = r.hull->dimension;
      r.report.error        = g.error;
      r.report.overshoot    = g.overshoot;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // the form; in one arena the hull lies above it
      }
      return r;
    }

    inline bundled_hull_build make_bundled_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      bundled_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The build up to the shared form, in scratch, then the layout into out.
      const std::size_t       mark = scratch.pos();
      const helpers::gh_built g    = helpers::grid_hull_form(
        points, count, options.resolution, options.measure_error, scratch
      );
      r.hull                = helpers::hull_form_bundled( g.form, out );
      r.report.build_points = g.build_points;
      r.report.vertex_count = r.hull->vertex_count;
      r.report.face_count   = r.hull->face_count;
      r.report.dimension    = r.hull->dimension;
      r.report.error        = g.error;
      r.report.overshoot    = g.overshoot;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // the form; in one arena the hull lies above it
      }
      return r;
    }

    inline half_edge_hull_build make_half_edge_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      half_edge_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The build up to the shared form, in scratch, then the layout into out.
      const std::size_t       mark = scratch.pos();
      const helpers::gh_built g    = helpers::grid_hull_form(
        points, count, options.resolution, options.measure_error, scratch
      );
      r.hull                = helpers::hull_form_half_edges( g.form, out, scratch );
      r.report.build_points = g.build_points;
      r.report.vertex_count = r.hull->vertex_count;
      r.report.face_count   = r.hull->face_count;
      r.report.dimension    = r.hull->dimension;
      r.report.error        = g.error;
      r.report.overshoot    = g.overshoot;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // the form; in one arena the hull lies above it
      }
      return r;
    }

    inline hull_thin_report hull_thin_faces( const convex_hull &hull, fp64 width ) {
      const helpers::hull_face_lists l = { hull.x,
                                           hull.y,
                                           hull.z,
                                           hull.face_first,
                                           hull.face_vertices,
                                           hull.vertex_count,
                                           hull.face_count,
                                           hull.dimension };
      return helpers::hull_thin( l, width );
    }

    inline hull_thin_report hull_thin_faces( const polygon_hull &hull, fp64 width ) {
      const helpers::hull_face_lists l = { hull.x,
                                           hull.y,
                                           hull.z,
                                           hull.face_first,
                                           hull.face_vertices,
                                           hull.vertex_count,
                                           hull.face_count,
                                           hull.dimension };
      return helpers::hull_thin( l, width );
    }

    inline hull_thin_report hull_thin_faces( const bundled_hull &hull, fp64 width ) {
      const helpers::hull_face_lists l = { hull.x,
                                           hull.y,
                                           hull.z,
                                           hull.face_first,
                                           hull.face_vertices,
                                           hull.vertex_count,
                                           hull.face_count,
                                           hull.dimension };
      return helpers::hull_thin( l, width );
    }

    inline hull_thin_report hull_thin_faces(
      const hull_data &hull, fp64 width, mem::arena_ref scratch
    ) {
      const std::size_t mark    = scratch.pos();
      uint32           *first   = scratch.push_array<uint32>( std::size_t( hull.face_count ) + 1 );
      uint32           *corners = scratch.push_array<uint32>(
        std::size_t( helpers::hull_face_corners( hull ) ) + std::size_t( hull.vertex_count )
      );
      first[0] = 0;
      for( uint32 f = 0; f < hull.face_count; ++f ) {
        first[f + 1] = first[f] + helpers::hull_face( hull, f, corners + first[f] );
      }
      const helpers::hull_face_lists l = { hull.x,          hull.y,        hull.z,
                                           first,           corners,       hull.vertex_count,
                                           hull.face_count, hull.dimension };
      const hull_thin_report         r = helpers::hull_thin( l, width );
      scratch.pop( scratch.pos() - mark );
      return r;
    }

    inline hull_thin_report hull_thin_faces(
      const half_edge_hull &hull, fp64 width, mem::arena_ref scratch
    ) {
      const std::size_t mark    = scratch.pos();
      uint32           *first   = scratch.push_array<uint32>( std::size_t( hull.face_count ) + 1 );
      uint32           *corners = scratch.push_array<uint32>( hull.edge_count );
      uint32            at      = 0;
      for( uint32 f = 0; f < hull.face_count; ++f ) {
        // the face's loop, from its first corner's half-edge
        first[f]           = at;
        const uint32 start = hull.face_edge[f];
        uint32       e     = start;
        do {
          corners[at++] = hull.edge_origin[e];
          e             = hull.edge_next[e];
        } while( e != start && at < hull.edge_count );
      }
      first[hull.face_count]           = at;
      const helpers::hull_face_lists l = { hull.x,          hull.y,        hull.z,
                                           first,           corners,       hull.vertex_count,
                                           hull.face_count, hull.dimension };
      const hull_thin_report         r = helpers::hull_thin( l, width );
      scratch.pop( scratch.pos() - mark );
      return r;
    }

    // ---- Support sampling -------------------------------------------------------------------

    inline convex_hull_build make_convex_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    ) {
      convex_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The support points in scratch, then Quickhull's build of them into out.
      const std::size_t        mark = scratch.pos();
      const helpers::ss_points s    = helpers::ss_sample( points, count, sample.steps, scratch );
      r = make_convex_hull( s.points, s.count, out, scratch, helpers::ss_build_options( sample ) );
      helpers::ss_report( r.report, count, s, sample );
      if( sample.measure_error ) {
        r.report.error = helpers::hull_error_full( *r.hull, points, count, scratch );
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above them
      }
      return r;
    }

    inline hull_data_build make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    ) {
      hull_data_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The support points in scratch, then Quickhull's build of them into out.
      const std::size_t        mark = scratch.pos();
      const helpers::ss_points s    = helpers::ss_sample( points, count, sample.steps, scratch );
      r = make_hull_data( s.points, s.count, out, scratch, helpers::ss_build_options( sample ) );
      helpers::ss_report( r.report, count, s, sample );
      if( sample.measure_error ) {
        r.report.error = helpers::hull_error_lean( *r.hull, points, count, scratch );
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above them
      }
      return r;
    }

    inline polygon_hull_build make_polygon_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    ) {
      polygon_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The support points in scratch, then Quickhull's build of them into out.
      const std::size_t        mark = scratch.pos();
      const helpers::ss_points s    = helpers::ss_sample( points, count, sample.steps, scratch );
      r = make_polygon_hull( s.points, s.count, out, scratch, helpers::ss_build_options( sample ) );
      helpers::ss_report( r.report, count, s, sample );
      if( sample.measure_error ) {
        r.report.error = helpers::hull_error_polygons( *r.hull, points, count, scratch );
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above them
      }
      return r;
    }

    inline bundled_hull_build make_bundled_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    ) {
      bundled_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The support points in scratch, then Quickhull's build of them into out.
      const std::size_t        mark = scratch.pos();
      const helpers::ss_points s    = helpers::ss_sample( points, count, sample.steps, scratch );
      r = make_bundled_hull( s.points, s.count, out, scratch, helpers::ss_build_options( sample ) );
      helpers::ss_report( r.report, count, s, sample );
      if( sample.measure_error ) {
        r.report.error = helpers::hull_error_bundled( *r.hull, points, count, scratch );
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above them
      }
      return r;
    }

    inline half_edge_hull_build make_half_edge_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    ) {
      half_edge_hull_build r = { nullptr, { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The support points in scratch, then Quickhull's build of them into out.
      const std::size_t        mark = scratch.pos();
      const helpers::ss_points s    = helpers::ss_sample( points, count, sample.steps, scratch );
      r =
        make_half_edge_hull( s.points, s.count, out, scratch, helpers::ss_build_options( sample ) );
      helpers::ss_report( r.report, count, s, sample );
      if( sample.measure_error ) {
        r.report.error = helpers::hull_error_half_edges( *r.hull, points, count, scratch );
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above them
      }
      return r;
    }

  } // namespace geometric
} // namespace styx
