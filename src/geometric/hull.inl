#pragma once

#include "helpers/hull_cover_helpers.inl"

namespace styx {
  namespace geometric {

    inline convex_hull_placed make_convex_hull(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior
    ) {
      quickhull_options options;
      options.interior = interior;
      return make_convex_hull( points, count, out, scratch, options );
    }

    inline hull_data_placed make_hull_data(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior, fp64 tolerance
    ) {
      quickhull_options options;
      options.interior  = interior;
      options.tolerance = tolerance;
      return make_hull_data( points, count, out, scratch, options );
    }

    // The plain names: the reported build without measuring, its hull and centroid.
    inline quickhull_options hull_unmeasured( const quickhull_options &options ) {
      quickhull_options o = options;
      o.measure_error     = false;
      return o;
    }
    inline grid_hull_options hull_unmeasured( const grid_hull_options &options ) {
      grid_hull_options o = options;
      o.measure_error     = false;
      return o;
    }
    inline support_sample_options hull_unmeasured( const support_sample_options &options ) {
      support_sample_options o = options;
      o.measure_error          = false;
      return o;
    }

    inline convex_hull_reported make_convex_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      convex_hull_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      if( helpers::hull_covers( options ) ) {
        // a covering hull: the exact hull of its points, built as this layout
        const usize                      mark = scratch.pos();
        const helpers::hull_cover_points c = helpers::hull_cover( points, count, options, scratch );
        if( c.count > 0 ) {
          r = make_convex_hull_reported(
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
      r.centroid                = b.hull.form.centroid;
      r.report.budget_reached   = b.hull.budget_reached;
      r.report.build_points     = b.build_points;
      r.report.vertex_count     = r.hull->vertex_count;
      r.report.face_count       = r.hull->face_count;
      r.report.dimension        = r.hull->dimension;
      if( options.measure_error ) {
        r.report.error = helpers::hull_error_full( *r.hull, r.centroid, points, count, scratch );
        r.report.overshoot = 0; // its vertices are input points
      }
      return r;
    }

    namespace helpers {
      // A lean build in either precision. For fp64 lean is the hull and leanf null; for fp32
      // leanf is the hull and lean its fp64 copy in scratch (the vertices, normals and start
      // table; the adjacency is the fp32 hull's), there for the error measures until the caller
      // gives the scratch back. The builds below leave their scratch to the caller.
      struct hull_lean_built {
        const hull_data  *lean;
        const hull_dataf *leanf;
        vec3              centroid;
        hull_build_report report;
      };

      struct hull_polygons_built {
        const polygon_hull  *polygons;
        const polygon_hullf *polygonsf;
        vec3                 centroid;
        hull_build_report    report;
      };

      inline hull_lean_built hull_lean_quickhull(
        const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
        const quickhull_options &options, bool narrow
      ) {
        hull_lean_built r = { nullptr, nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
        if( count == 0 ) {
          return r;
        }
        if( hull_covers( options ) ) {
          // a covering hull: the exact hull of its points, built as this layout
          const usize             mark = scratch.pos();
          const hull_cover_points c    = hull_cover( points, count, options, scratch );
          if( c.count > 0 ) {
            r = hull_lean_quickhull(
              c.points, c.count, out, scratch, hull_cover_build_options( options ), narrow
            );
            r.report.input_points   = count;
            r.report.build_points   = c.build_points;
            r.report.budget_reached = c.budget_reached;
            if( options.measure_error ) {
              const hull_cover_measures m = hull_cover_measure( c, points, count, scratch );
              r.report.error              = m.error;
              r.report.overshoot          = m.overshoot;
            }
            return r;
          }
          scratch.pop( scratch.pos() - mark );
        }
        if( narrow ) {
          // the shared form in scratch, then the fp32 layout from it
          const qh_build b = quickhull( points, count, out, false, options, scratch, true );
          const hull_leanf_written w = hull_form_leanf( b.hull.form, out, scratch );
          r.lean                     = w.wide;
          r.leanf                    = w.hull;
          r.centroid                 = b.hull.form.centroid;
          r.report.budget_reached    = b.hull.budget_reached;
          r.report.build_points      = b.build_points;
        } else {
          const qh_build b        = quickhull( points, count, out, false, options, scratch );
          r.lean                  = b.hull.lean;
          r.centroid              = b.hull.form.centroid;
          r.report.budget_reached = b.hull.budget_reached;
          r.report.build_points   = b.build_points;
        }
        r.report.vertex_count = r.lean->vertex_count;
        r.report.face_count   = r.lean->face_count;
        r.report.dimension    = r.lean->dimension;
        if( options.measure_error ) {
          r.report.error     = hull_error_lean( *r.lean, r.centroid, points, count, scratch );
          r.report.overshoot = 0; // its vertices are input points
        }
        return r;
      }

      inline hull_lean_built hull_lean_grid(
        const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
        const grid_hull_options &options, bool narrow
      ) {
        hull_lean_built r = { nullptr, nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
        if( count == 0 ) {
          return r;
        }
        // the build up to the shared form, in scratch, then the layout into out
        const gh_built g = grid_hull_form( points, count, options, scratch );
        if( narrow ) {
          const hull_leanf_written w = hull_form_leanf( g.form, out, scratch );
          r.lean                     = w.wide;
          r.leanf                    = w.hull;
        } else {
          r.lean = hull_form_lean( g.form, out, scratch );
        }
        r.centroid            = g.form.centroid;
        r.report.build_points = g.build_points;
        r.report.vertex_count = r.lean->vertex_count;
        r.report.face_count   = r.lean->face_count;
        r.report.dimension    = r.lean->dimension;
        r.report.error        = g.error;
        r.report.overshoot    = g.overshoot;
        return r;
      }

      inline hull_lean_built hull_lean_sample(
        const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
        const support_sample_options &sample, bool narrow
      ) {
        hull_lean_built r = { nullptr, nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
        if( count == 0 ) {
          return r;
        }
        // the support points in scratch, then Quickhull's build of them
        const ss_points s = ss_sample( points, count, sample.steps, scratch );
        r                 = hull_lean_quickhull(
          s.points, s.count, out, scratch, ss_build_options( sample ), narrow
        );
        ss_report( r.report, count, s, sample );
        if( sample.measure_error ) {
          r.report.error = hull_error_lean( *r.lean, r.centroid, points, count, scratch );
        }
        return r;
      }

      inline hull_polygons_built hull_polygons_quickhull(
        const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
        const quickhull_options &options, bool narrow
      ) {
        hull_polygons_built r =
          { nullptr, nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
        if( count == 0 ) {
          return r;
        }
        if( hull_covers( options ) ) {
          // a covering hull: the exact hull of its points, built as this layout
          const usize             mark = scratch.pos();
          const hull_cover_points c    = hull_cover( points, count, options, scratch );
          if( c.count > 0 ) {
            r = hull_polygons_quickhull(
              c.points, c.count, out, scratch, hull_cover_build_options( options ), narrow
            );
            r.report.input_points   = count;
            r.report.build_points   = c.build_points;
            r.report.budget_reached = c.budget_reached;
            if( options.measure_error ) {
              const hull_cover_measures m = hull_cover_measure( c, points, count, scratch );
              r.report.error              = m.error;
              r.report.overshoot          = m.overshoot;
            }
            return r;
          }
          scratch.pop( scratch.pos() - mark );
        }
        // The lean build up to the shared form, in scratch, then the layout into out.
        const qh_build b = quickhull( points, count, out, false, options, scratch, true );
        // The angle merge, if asked, on the form; the error is measured on the form before it,
        // since the merge changes only the faces, not the hull.
        const hull_form merged =
          options.merge_angle > 0 ?
            hull_form_merge(
              b.hull.form, options.merge_angle,
              options.merge_distance * hull_form_half_diagonal( b.hull.form ), scratch
            ) :
            b.hull.form;
        if( narrow ) {
          const hull_polygonsf_written w = hull_form_polygonsf( merged, out, scratch );
          r.polygons                     = w.wide;
          r.polygonsf                    = w.hull;
        } else {
          r.polygons = hull_form_polygons( merged, out, scratch );
        }
        r.centroid = merged.centroid;
        if( options.measure_error ) {
          r.report.error     = hull_error_form( b.hull.form, points, count, scratch );
          r.report.overshoot = 0; // its vertices are input points
        }
        r.report.build_points   = b.build_points;
        r.report.budget_reached = b.hull.budget_reached;
        r.report.vertex_count   = r.polygons->vertex_count;
        r.report.face_count     = r.polygons->face_count;
        r.report.dimension      = r.polygons->dimension;
        return r;
      }

      inline hull_polygons_built hull_polygons_grid(
        const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
        const grid_hull_options &options, bool narrow
      ) {
        hull_polygons_built r =
          { nullptr, nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
        if( count == 0 ) {
          return r;
        }
        // the build up to the shared form, in scratch, then the layout into out
        const gh_built g = grid_hull_form( points, count, options, scratch );
        if( narrow ) {
          const hull_polygonsf_written w = hull_form_polygonsf( g.form, out, scratch );
          r.polygons                     = w.wide;
          r.polygonsf                    = w.hull;
        } else {
          r.polygons = hull_form_polygons( g.form, out, scratch );
        }
        r.centroid            = g.form.centroid;
        r.report.build_points = g.build_points;
        r.report.vertex_count = r.polygons->vertex_count;
        r.report.face_count   = r.polygons->face_count;
        r.report.dimension    = r.polygons->dimension;
        r.report.error        = g.error;
        r.report.overshoot    = g.overshoot;
        return r;
      }

      inline hull_polygons_built hull_polygons_sample(
        const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
        const support_sample_options &sample, bool narrow
      ) {
        hull_polygons_built r =
          { nullptr, nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
        if( count == 0 ) {
          return r;
        }
        // the support points in scratch, then Quickhull's build of them
        const ss_points s = ss_sample( points, count, sample.steps, scratch );
        r                 = hull_polygons_quickhull(
          s.points, s.count, out, scratch, ss_build_options( sample ), narrow
        );
        ss_report( r.report, count, s, sample );
        if( sample.measure_error ) {
          r.report.error = hull_error_polygons( *r.polygons, r.centroid, points, count, scratch );
        }
        return r;
      }
    } // namespace helpers

    inline hull_data_reported make_hull_data_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      const usize                    mark = scratch.pos();
      const helpers::hull_lean_built b =
        helpers::hull_lean_quickhull( points, count, out, scratch, options, false );
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above it
      }
      return { b.lean, b.centroid, b.report };
    }

    inline polygon_hull_reported make_polygon_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      const usize                        mark = scratch.pos();
      const helpers::hull_polygons_built b =
        helpers::hull_polygons_quickhull( points, count, out, scratch, options, false );
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above it
      }
      return { b.polygons, b.centroid, b.report };
    }

    // ---- The exact grid hull ----------------------------------------------------------------

    inline convex_hull_reported make_convex_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      convex_hull_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The build up to the shared form, in scratch, then the layout into out.
      const usize             mark = scratch.pos();
      const helpers::gh_built g    = helpers::grid_hull_form( points, count, options, scratch );
      r.hull                       = helpers::hull_form_full( g.form, out, scratch );
      r.centroid                   = g.form.centroid;
      r.report.build_points        = g.build_points;
      r.report.vertex_count        = r.hull->vertex_count;
      r.report.face_count          = r.hull->face_count;
      r.report.dimension           = r.hull->dimension;
      r.report.error               = g.error;
      r.report.overshoot           = g.overshoot;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // the form; in one arena the hull lies above it
      }
      return r;
    }

    inline hull_data_reported make_hull_data_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      const usize                    mark = scratch.pos();
      const helpers::hull_lean_built b =
        helpers::hull_lean_grid( points, count, out, scratch, options, false );
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above it
      }
      return { b.lean, b.centroid, b.report };
    }

    inline polygon_hull_reported make_polygon_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      const usize                        mark = scratch.pos();
      const helpers::hull_polygons_built b =
        helpers::hull_polygons_grid( points, count, out, scratch, options, false );
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above it
      }
      return { b.polygons, b.centroid, b.report };
    }

    inline const hull_dataf *convert_hull_dataf( const hull_data &h, mem::arena_ref out ) {
      return helpers::hull_round_lean( h, out, true );
    }

    inline const polygon_hullf *convert_polygon_hullf( const polygon_hull &h, mem::arena_ref out ) {
      return helpers::hull_round_polygons( h, out );
    }

    inline const hull_data *convert_hull_data( const hull_dataf &h, mem::arena_ref out ) {
      hull_data   *r   = out.push<hull_data>();
      fp64        *x   = out.push_array<fp64>( h.padded_count );
      fp64        *y   = out.push_array<fp64>( h.padded_count );
      fp64        *z   = out.push_array<fp64>( h.padded_count );
      vec3        *n   = out.push_array<vec3>( h.face_count );
      const uint32 nbs = h.vertex_count > 0 ? h.vertex_first[h.vertex_count] : 0;
      for( uint32 v = 0; v < h.padded_count; ++v ) {
        x[v] = h.x[v];
        y[v] = h.y[v];
        z[v] = h.z[v];
      }
      for( uint32 f = 0; f < h.face_count; ++f ) {
        n[f] = norm( vec3( h.nx[f], h.ny[f], h.nz[f] ) );
      }
      r->x                 = x;
      r->y                 = y;
      r->z                 = z;
      r->normals           = n;
      r->face_edges        = out.push_array<uint32>( h.face_edges, 2 * usize( h.face_count ) );
      r->vertex_first      = out.push_array<uint32>( h.vertex_first, h.vertex_count + 1 );
      r->vertex_neighbours = out.push_array<uint32>( h.vertex_neighbours, nbs );
      r->vertex_across =
        h.vertex_across != nullptr ? out.push_array<uint32>( h.vertex_across, nbs ) : nullptr;
      r->face_gap     = helpers::hull_copy_gaps( h.face_gap, h.face_count, out );
      r->vertex_count = h.vertex_count;
      r->padded_count = h.padded_count;
      r->face_count   = h.face_count;
      r->dimension    = h.dimension;
      for( int k = 0; k < 27; ++k ) {
        r->starts[k] = h.starts[k];
      }
      r->volume      = h.volume;
      r->area        = h.area;
      r->mean_width  = h.mean_width;
      r->solid       = h.solid;
      r->surface     = h.surface;
      r->piece_first = h.piece_first;
      return r;
    }

    inline const polygon_hull *convert_polygon_hull( const polygon_hullf &h, mem::arena_ref out ) {
      polygon_hull *r       = out.push<polygon_hull>();
      fp64         *x       = out.push_array<fp64>( h.padded_count );
      fp64         *y       = out.push_array<fp64>( h.padded_count );
      fp64         *z       = out.push_array<fp64>( h.padded_count );
      fp64         *nx      = out.push_array<fp64>( h.face_padded_count );
      fp64         *ny      = out.push_array<fp64>( h.face_padded_count );
      fp64         *nz      = out.push_array<fp64>( h.face_padded_count );
      fp64         *offsets = out.push_array<fp64>( h.face_count );
      for( uint32 v = 0; v < h.padded_count; ++v ) {
        x[v] = h.x[v];
        y[v] = h.y[v];
        z[v] = h.z[v];
      }
      for( uint32 f = 0; f < h.face_padded_count; ++f ) {
        const vec3 m = norm( vec3( h.nx[f], h.ny[f], h.nz[f] ) );
        nx[f]        = m.x;
        ny[f]        = m.y;
        nz[f]        = m.z;
      }
      for( uint32 f = 0; f < h.face_count; ++f ) {
        // the corners' largest distance along the normal, as the double builds' planes
        const vec3 m( nx[f], ny[f], nz[f] );
        fp64       o = -DBL_MAX;
        for( uint32 k = h.face_first[f]; k < h.face_first[f + 1]; ++k ) {
          const uint32 v = h.face_vertices[k];
          const fp64   d = dot( m, vec3( x[v], y[v], z[v] ) );
          o              = d > o ? d : o;
        }
        offsets[f] = o;
      }
      const uint32 corners = h.face_first[h.face_count];
      r->x                 = x;
      r->y                 = y;
      r->z                 = z;
      r->nx                = nx;
      r->ny                = ny;
      r->nz                = nz;
      r->offsets           = offsets;
      r->face_first        = out.push_array<uint32>( h.face_first, h.face_count + 1 );
      r->face_vertices     = out.push_array<uint32>( h.face_vertices, corners );
      r->face_gap          = helpers::hull_copy_gaps( h.face_gap, h.face_count, out );
      r->vertex_count      = h.vertex_count;
      r->padded_count      = h.padded_count;
      r->face_count        = h.face_count;
      r->face_padded_count = h.face_padded_count;
      r->dimension         = h.dimension;
      r->volume            = h.volume;
      r->area              = h.area;
      r->mean_width        = h.mean_width;
      r->solid             = h.solid;
      r->surface           = h.surface;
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

    inline hull_thin_report hull_thin_faces(
      const hull_data &hull, fp64 width, mem::arena_ref scratch
    ) {
      const usize mark    = scratch.pos();
      uint32     *first   = scratch.push_array<uint32>( usize( hull.face_count ) + 1 );
      uint32     *corners = scratch.push_array<uint32>(
        usize( helpers::hull_face_corners( hull ) ) + usize( hull.vertex_count )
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

    // ---- Mean width ---------------------------------------------------------------------------

    inline void refine_mean_width( convex_hull &hull, mem::arena_ref scratch ) {
      if( hull.dimension != 3 ) {
        return;
      }
      const usize  mark = scratch.pos();
      const uint32 nf   = hull.face_count;
      fp64        *n    = scratch.push_array<fp64>( 3 * usize( nf ) );
      for( uint32 f = 0; f < nf; ++f ) {
        n[f]          = hull.normals[f].x;
        n[nf + f]     = hull.normals[f].y;
        n[2 * nf + f] = hull.normals[f].z;
      }
      hull.mean_width = helpers::hull_faces_mean_width(
        hull.x, hull.y, hull.z, hull.vertex_count, hull.face_first, hull.face_vertices, nf, n,
        n + nf, n + 2 * nf, scratch
      );
      scratch.pop( scratch.pos() - mark );
    }

    inline void refine_mean_width( polygon_hull &hull, mem::arena_ref scratch ) {
      if( hull.dimension != 3 ) {
        return;
      }
      hull.mean_width = helpers::hull_faces_mean_width(
        hull.x, hull.y, hull.z, hull.vertex_count, hull.face_first, hull.face_vertices,
        hull.face_count, hull.nx, hull.ny, hull.nz, scratch
      );
    }

    inline void refine_mean_width( hull_data &hull, mem::arena_ref scratch ) {
      if( hull.dimension != 3 ) {
        return;
      }
      const usize  mark    = scratch.pos();
      const uint32 nf      = hull.face_count;
      uint32      *first   = scratch.push_array<uint32>( usize( nf ) + 1 );
      uint32      *corners = scratch.push_array<uint32>(
        usize( helpers::hull_face_corners( hull ) ) + usize( hull.vertex_count )
      );
      fp64 *n  = scratch.push_array<fp64>( 3 * usize( nf ) );
      first[0] = 0;
      for( uint32 f = 0; f < nf; ++f ) {
        first[f + 1]  = first[f] + helpers::hull_face( hull, f, corners + first[f] );
        n[f]          = hull.normals[f].x;
        n[nf + f]     = hull.normals[f].y;
        n[2 * nf + f] = hull.normals[f].z;
      }
      hull.mean_width = helpers::hull_faces_mean_width(
        hull.x, hull.y, hull.z, hull.vertex_count, first, corners, nf, n, n + nf, n + 2 * nf,
        scratch
      );
      scratch.pop( scratch.pos() - mark );
    }

    inline void refine_mean_width( hull_dataf &hull, mem::arena_ref scratch ) {
      if( hull.dimension != 3 ) {
        return;
      }
      const usize  mark  = scratch.pos();
      const uint32 nv    = hull.vertex_count;
      const uint32 nf    = hull.face_count;
      uint32      *first = scratch.push_array<uint32>( usize( nf ) + 1 );
      uint32      *corners =
        scratch.push_array<uint32>( usize( helpers::hull_face_corners( hull ) ) + usize( nv ) );
      fp64 *v  = scratch.push_array<fp64>( 3 * usize( nv ) );
      fp64 *n  = scratch.push_array<fp64>( 3 * usize( nf ) );
      first[0] = 0;
      for( uint32 i = 0; i < nv; ++i ) {
        v[i]          = hull.x[i];
        v[nv + i]     = hull.y[i];
        v[2 * nv + i] = hull.z[i];
      }
      for( uint32 f = 0; f < nf; ++f ) {
        first[f + 1]  = first[f] + helpers::hull_face( hull, f, corners + first[f] );
        n[f]          = hull.nx[f];
        n[nf + f]     = hull.ny[f];
        n[2 * nf + f] = hull.nz[f];
      }
      hull.mean_width = helpers::hull_faces_mean_width(
        v, v + nv, v + 2 * nv, nv, first, corners, nf, n, n + nf, n + 2 * nf, scratch
      );
      scratch.pop( scratch.pos() - mark );
    }

    inline void refine_mean_width( polygon_hullf &hull, mem::arena_ref scratch ) {
      if( hull.dimension != 3 ) {
        return;
      }
      const usize  mark = scratch.pos();
      const uint32 nv   = hull.vertex_count;
      const uint32 nf   = hull.face_count;
      fp64        *v    = scratch.push_array<fp64>( 3 * usize( nv ) );
      fp64        *n    = scratch.push_array<fp64>( 3 * usize( nf ) );
      for( uint32 i = 0; i < nv; ++i ) {
        v[i]          = hull.x[i];
        v[nv + i]     = hull.y[i];
        v[2 * nv + i] = hull.z[i];
      }
      for( uint32 f = 0; f < nf; ++f ) {
        n[f]          = hull.nx[f];
        n[nf + f]     = hull.ny[f];
        n[2 * nf + f] = hull.nz[f];
      }
      hull.mean_width = helpers::hull_faces_mean_width(
        v, v + nv, v + 2 * nv, nv, hull.face_first, hull.face_vertices, nf, n, n + nf, n + 2 * nf,
        scratch
      );
      scratch.pop( scratch.pos() - mark );
    }

    inline void refine_mean_width( const shape &s, mem::arena_ref scratch ) {
      const shape_params &p = s.core.params;
      switch( s.core.type ) {
        case shape_hull: {
          refine_mean_width( *const_cast<hull_data *>( p.hull.data ), scratch );
        } break;
        case shape_polygon_hull: {
          refine_mean_width( *const_cast<polygon_hull *>( p.polygon_hull.data ), scratch );
        } break;
        case shape_hullf: {
          refine_mean_width( *const_cast<hull_dataf *>( p.hullf.data ), scratch );
        } break;
        case shape_polygon_hullf: {
          refine_mean_width( *const_cast<polygon_hullf *>( p.polygon_hullf.data ), scratch );
        } break;
        default: {
        } break;
      }
    }

    // ---- Support sampling -------------------------------------------------------------------

    inline convex_hull_reported make_convex_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    ) {
      convex_hull_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The support points in scratch, then Quickhull's build of them into out.
      const usize              mark = scratch.pos();
      const helpers::ss_points s    = helpers::ss_sample( points, count, sample.steps, scratch );
      r                             = make_convex_hull_reported(
        s.points, s.count, out, scratch, helpers::ss_build_options( sample )
      );
      helpers::ss_report( r.report, count, s, sample );
      if( sample.measure_error ) {
        r.report.error = helpers::hull_error_full( *r.hull, r.centroid, points, count, scratch );
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above them
      }
      return r;
    }

    inline hull_data_reported make_hull_data_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      const usize                    mark = scratch.pos();
      const helpers::hull_lean_built b =
        helpers::hull_lean_sample( points, count, out, scratch, options, false );
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above it
      }
      return { b.lean, b.centroid, b.report };
    }

    inline polygon_hull_reported make_polygon_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      const usize                        mark = scratch.pos();
      const helpers::hull_polygons_built b =
        helpers::hull_polygons_sample( points, count, out, scratch, options, false );
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above it
      }
      return { b.polygons, b.centroid, b.report };
    }

    // ---- The plain names ---------------------------------------------------------------------

    inline convex_hull_placed make_convex_hull(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      const convex_hull_reported r =
        make_convex_hull_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline hull_data_placed make_hull_data(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      const hull_data_reported r =
        make_hull_data_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline polygon_hull_placed make_polygon_hull(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      const polygon_hull_reported r =
        make_polygon_hull_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline convex_hull_placed make_convex_hull(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      const convex_hull_reported r =
        make_convex_hull_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline hull_data_placed make_hull_data(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      const hull_data_reported r =
        make_hull_data_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline polygon_hull_placed make_polygon_hull(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      const polygon_hull_reported r =
        make_polygon_hull_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline convex_hull_placed make_convex_hull(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      const convex_hull_reported r =
        make_convex_hull_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline hull_data_placed make_hull_data(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      const hull_data_reported r =
        make_hull_data_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline polygon_hull_placed make_polygon_hull(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      const polygon_hull_reported r =
        make_polygon_hull_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    // ---- Float hulls of fp32 points ----------------------------------------------------------

    namespace helpers {
      inline const vec3 *hull_widened( const vec3f *points, usize count, mem::arena_ref scratch ) {
        vec3 *w = scratch.push_array<vec3>( count );
        for( usize i = 0; i < count; ++i ) {
          w[i] = vec3( points[i].x, points[i].y, points[i].z );
        }
        return w;
      }
    } // namespace helpers

    inline hull_dataf_placed make_hull_dataf(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior, fp64 tolerance
    ) {
      quickhull_options options;
      options.interior  = interior;
      options.tolerance = tolerance;
      return make_hull_dataf( points, count, out, scratch, options );
    }

    inline hull_dataf_reported make_hull_dataf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      const usize                    mark = scratch.pos();
      const vec3                    *w    = helpers::hull_widened( points, count, scratch );
      const helpers::hull_lean_built b =
        helpers::hull_lean_quickhull( w, count, out, scratch, options, true );
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above it
      }
      return { b.leanf, b.centroid, b.report };
    }

    inline polygon_hullf_reported make_polygon_hullf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      const usize                        mark = scratch.pos();
      const vec3                        *w    = helpers::hull_widened( points, count, scratch );
      const helpers::hull_polygons_built b =
        helpers::hull_polygons_quickhull( w, count, out, scratch, options, true );
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above it
      }
      return { b.polygonsf, b.centroid, b.report };
    }

    inline hull_dataf_placed make_hull_dataf(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      const hull_dataf_reported r =
        make_hull_dataf_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline polygon_hullf_placed make_polygon_hullf(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      const polygon_hullf_reported r =
        make_polygon_hullf_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline hull_dataf_reported make_hull_dataf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      const usize                    mark = scratch.pos();
      const vec3                    *w    = helpers::hull_widened( points, count, scratch );
      const helpers::hull_lean_built b =
        helpers::hull_lean_grid( w, count, out, scratch, options, true );
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above it
      }
      return { b.leanf, b.centroid, b.report };
    }

    inline polygon_hullf_reported make_polygon_hullf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      const usize                        mark = scratch.pos();
      const vec3                        *w    = helpers::hull_widened( points, count, scratch );
      const helpers::hull_polygons_built b =
        helpers::hull_polygons_grid( w, count, out, scratch, options, true );
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above it
      }
      return { b.polygonsf, b.centroid, b.report };
    }

    inline hull_dataf_placed make_hull_dataf(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      const hull_dataf_reported r =
        make_hull_dataf_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline polygon_hullf_placed make_polygon_hullf(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      const polygon_hullf_reported r =
        make_polygon_hullf_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline hull_dataf_reported make_hull_dataf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      const usize                    mark = scratch.pos();
      const vec3                    *w    = helpers::hull_widened( points, count, scratch );
      const helpers::hull_lean_built b =
        helpers::hull_lean_sample( w, count, out, scratch, options, true );
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above it
      }
      return { b.leanf, b.centroid, b.report };
    }

    inline polygon_hullf_reported make_polygon_hullf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      const usize                        mark = scratch.pos();
      const vec3                        *w    = helpers::hull_widened( points, count, scratch );
      const helpers::hull_polygons_built b =
        helpers::hull_polygons_sample( w, count, out, scratch, options, true );
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above it
      }
      return { b.polygonsf, b.centroid, b.report };
    }

    inline hull_dataf_placed make_hull_dataf(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      const hull_dataf_reported r =
        make_hull_dataf_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline polygon_hullf_placed make_polygon_hullf(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      const polygon_hullf_reported r =
        make_polygon_hullf_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    // ---- Rounded copies ---------------------------------------------------------------------

    namespace helpers {
      // The shift a rounded copy applies: the hull rounded by r's centre of mass, 0 without
      // volume; and from the same walk the exact mean width, and the second moments about there.
      struct rounded_shift {
        vec3           s;
        fp64           mean_width;
        second_moments solid, surface;
      };

      // `solid` and `surface` are the hull's own, about its origin. They stay 0 in a hull filled by
      // hand, whose mass is then worked out in full.
      inline rounded_shift shift_from(
        const hull_moments_res &m, const second_moments &solid, const second_moments &surface
      ) {
        const fp64 v = m.moments.volume;
        const vec3 s = v > 0 ? m.moments.first / v : vec3( 0, 0, 0 );
        if( solid.xx + solid.yy + solid.zz <= 0 ) {
          return { s, m.mean_width, solid, surface };
        }
        return {
          s, m.mean_width, second_about( solid, m.solid, s ), second_about( surface, m.surface, s )
        };
      }
      inline rounded_shift rounded_shift_of( const hull_data &h, fp64 r, mem::arena_ref scratch ) {
        return shift_from( hull_data_moments( h, r, false, scratch ), h.solid, h.surface );
      }
      inline rounded_shift rounded_shift_of(
        const polygon_hull &h, fp64 r, mem::arena_ref scratch
      ) {
        return shift_from( hull_data_moments( h, r, false, scratch ), h.solid, h.surface );
      }
      inline rounded_shift rounded_shift_of( const hull_dataf &h, fp64 r, mem::arena_ref scratch ) {
        return shift_from( hull_data_moments( h, r, false, scratch ), h.solid, h.surface );
      }
      inline rounded_shift rounded_shift_of(
        const polygon_hullf &h, fp64 r, mem::arena_ref scratch
      ) {
        return shift_from( hull_data_moments( h, r, false, scratch ), h.solid, h.surface );
      }

      // The vertices less s, padding included, in out.
      inline fp64 *shifted_coords( const fp64 *c, uint32 count, fp64 s, mem::arena_ref out ) {
        fp64 *res = out.push_array<fp64>( count );
        for( uint32 i = 0; i < count; ++i ) {
          res[i] = c[i] - s;
        }
        return res;
      }

      inline fp32 *shifted_coords( const fp32 *c, uint32 count, fp64 s, mem::arena_ref out ) {
        fp32 *res = out.push_array<fp32>( count );
        for( uint32 i = 0; i < count; ++i ) {
          res[i] = fp32( fp64( c[i] ) - s );
        }
        return res;
      }

      // A float hull's bound: the largest |x|, |y| or |z|.
      inline fp32 coords_bound( const fp32 *x, const fp32 *y, const fp32 *z, uint32 count ) {
        fp32 b = 0;
        for( uint32 i = 0; i < count; ++i ) {
          b = std::fmax(
            b, std::fmax( std::fabs( x[i] ), std::fmax( std::fabs( y[i] ), std::fabs( z[i] ) ) )
          );
        }
        return b;
      }
    } // namespace helpers

    inline hull_data_placed hull_rounded_copy(
      const hull_data_placed &base, fp64 radius, mem::arena_ref out, mem::arena_ref scratch
    ) {
      if( !base.hull ) {
        return base;
      }
      const hull_data             &h = *base.hull;
      const helpers::rounded_shift t = helpers::rounded_shift_of( h, radius, scratch );
      hull_data                   *c = out.push<hull_data>();
      *c                             = h;
      fp64 *x                        = helpers::shifted_coords( h.x, h.padded_count, t.s.x, out );
      fp64 *y                        = helpers::shifted_coords( h.y, h.padded_count, t.s.y, out );
      fp64 *z                        = helpers::shifted_coords( h.z, h.padded_count, t.s.z, out );
      if( h.piece_first != 0 ) {
        helpers::hull_lower_corners( h, x, y, z ); // the move rounded them anew
      }
      c->x = x;
      c->y = y;
      c->z = z;
      if( h.dimension == 3 ) {
        c->mean_width = t.mean_width;
        c->solid      = t.solid;
        c->surface    = t.surface;
      }
      return { c, base.centroid + t.s };
    }

    inline polygon_hull_placed hull_rounded_copy(
      const polygon_hull_placed &base, fp64 radius, mem::arena_ref out, mem::arena_ref scratch
    ) {
      if( !base.hull ) {
        return base;
      }
      const polygon_hull          &h = *base.hull;
      const helpers::rounded_shift t = helpers::rounded_shift_of( h, radius, scratch );
      polygon_hull                *c = out.push<polygon_hull>();
      *c                             = h;
      c->x                           = helpers::shifted_coords( h.x, h.padded_count, t.s.x, out );
      c->y                           = helpers::shifted_coords( h.y, h.padded_count, t.s.y, out );
      c->z                           = helpers::shifted_coords( h.z, h.padded_count, t.s.z, out );
      fp64 *offsets                  = out.push_array<fp64>( h.face_count );
      for( uint32 f = 0; f < h.face_count; ++f ) {
        offsets[f] = h.offsets[f] - ( h.nx[f] * t.s.x + h.ny[f] * t.s.y + h.nz[f] * t.s.z );
      }
      c->offsets = offsets;
      if( h.dimension == 3 ) {
        c->mean_width = t.mean_width;
        c->solid      = t.solid;
        c->surface    = t.surface;
      }
      return { c, base.centroid + t.s };
    }

    inline hull_dataf_placed hull_rounded_copy(
      const hull_dataf_placed &base, fp64 radius, mem::arena_ref out, mem::arena_ref scratch
    ) {
      if( !base.hull ) {
        return base;
      }
      const hull_dataf            &h = *base.hull;
      const helpers::rounded_shift t = helpers::rounded_shift_of( h, radius, scratch );
      hull_dataf                  *c = out.push<hull_dataf>();
      *c                             = h;
      fp32 *x                        = helpers::shifted_coords( h.x, h.padded_count, t.s.x, out );
      fp32 *y                        = helpers::shifted_coords( h.y, h.padded_count, t.s.y, out );
      fp32 *z                        = helpers::shifted_coords( h.z, h.padded_count, t.s.z, out );
      if( h.piece_first != 0 ) {
        helpers::hull_lower_corners( h, x, y, z ); // the move rounded them anew
      }
      c->x     = x;
      c->y     = y;
      c->z     = z;
      c->bound = helpers::coords_bound( c->x, c->y, c->z, h.padded_count );
      if( h.dimension == 3 ) {
        c->mean_width = t.mean_width;
        c->solid      = t.solid;
        c->surface    = t.surface;
      }
      return { c, base.centroid + t.s };
    }

    inline polygon_hullf_placed hull_rounded_copy(
      const polygon_hullf_placed &base, fp64 radius, mem::arena_ref out, mem::arena_ref scratch
    ) {
      if( !base.hull ) {
        return base;
      }
      const polygon_hullf         &h = *base.hull;
      const helpers::rounded_shift t = helpers::rounded_shift_of( h, radius, scratch );
      polygon_hullf               *c = out.push<polygon_hullf>();
      *c                             = h;
      c->x                           = helpers::shifted_coords( h.x, h.padded_count, t.s.x, out );
      c->y                           = helpers::shifted_coords( h.y, h.padded_count, t.s.y, out );
      c->z                           = helpers::shifted_coords( h.z, h.padded_count, t.s.z, out );
      c->bound                       = helpers::coords_bound( c->x, c->y, c->z, h.padded_count );
      c->offsets                     = helpers::hull_rounded_offsets( *c, out );
      if( h.dimension == 3 ) {
        c->mean_width = t.mean_width;
        c->solid      = t.solid;
        c->surface    = t.surface;
      }
      return { c, base.centroid + t.s };
    }

  } // namespace geometric
} // namespace styx
