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

    namespace helpers {
      // ---- The builds, up to the shared form ----

      inline hull_built hull_build(
        const vec3 *points, usize count, const quickhull_options &options, mem::arena_ref scratch,
        bool exact = false
      ) {
        hull_build_input in  = hull_choose_input( points, count, options, scratch );
        in.options.tolerance = exact ? 0 : in.options.tolerance; // after the cover, which reads it
        const qh_build b     = quickhull( in.points, in.count, in.options, scratch );
        hull_built     r     = { b.form, { count, b.build_points, 0, 0, 0, -1, b.budget_reached } };
        if( options.measure_error ) {
          r.report.error     = hull_error_form( r.form, points, count, scratch );
          r.report.overshoot = 0; // without a cover its vertices are input points
        }
        hull_cover_report( r.report, in.cover, options.measure_error, scratch );
        return r;
      }

      // Quickhull's build of the support points.
      inline hull_built hull_build(
        const vec3 *points, usize count, const support_sample_options &sample,
        mem::arena_ref scratch, bool exact = false
      ) {
        const ss_points s = ss_sample( points, count, sample.steps, scratch );
        hull_built r = hull_build( s.points, s.count, ss_build_options( sample ), scratch, exact );
        ss_report( r.report, count, s, sample );
        if( sample.measure_error ) {
          r.report.error = hull_error_form( r.form, points, count, scratch );
        }
        return r;
      }

      // The grid's is exact as it is.
      inline hull_built hull_build(
        const vec3 *points, usize count, const grid_hull_options &options, mem::arena_ref scratch,
        bool
      ) {
        return hull_build( points, count, options, scratch );
      }

      // The form with its faces merged by their angle, where the options ask for it.
      inline hull_form hull_merged(
        const hull_form &h, const quickhull_options &options, mem::arena_ref scratch
      ) {
        if( options.merge_angle <= 0 ) {
          return h;
        }
        const fp64 distance = options.merge_distance * hull_form_half_diagonal( h );
        return hull_form_merge( h, options.merge_angle, distance, scratch );
      }
      inline hull_form hull_merged(
        const hull_form &h, const support_sample_options &options, mem::arena_ref scratch
      ) {
        return hull_merged( h, options.quickhull, scratch );
      }
      inline hull_form hull_merged(
        const hull_form &h, const grid_hull_options &, mem::arena_ref
      ) {
        return h;
      }

      // ---- Build and write, one for each layout: O is a build's options ----

      // Gives the hull's counts to the report, and the scratch back from `mark` on, unless the hull
      // lies above it in the same arena.
      template <class H>
      inline void hull_end_build(
        hull_build_report &report, const H &h, mem::arena_ref out, mem::arena_ref scratch,
        usize mark
      ) {
        report.vertex_count = h.vertex_count;
        report.face_count   = h.face_count;
        report.dimension    = h.dimension;
        if( !out.same_arena( scratch ) ) {
          scratch.pop( scratch.pos() - mark );
        }
      }

      inline const vec3 *hull_widened( const vec3f *points, usize count, mem::arena_ref scratch ) {
        vec3 *w = scratch.push_array<vec3>( count );
        for( usize i = 0; i < count; ++i ) {
          w[i] = vec3( points[i].x, points[i].y, points[i].z );
        }
        return w;
      }

      template <class O>
      inline convex_hull_reported convex_hull_of(
        const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
        const O &options
      ) {
        if( count == 0 ) {
          return { nullptr, vec3( 0, 0, 0 ), { 0, 0, 0, 0, 0, -1, false } };
        }
        const usize        mark = scratch.pos();
        hull_built         b    = hull_build( points, count, options, scratch, true );
        const convex_hull *h    = hull_form_full( b.form, out, scratch );
        hull_end_build( b.report, *h, out, scratch, mark );
        return { h, b.form.centroid, b.report };
      }

      template <class O>
      inline hull_data_reported hull_data_of(
        const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
        const O &options
      ) {
        if( count == 0 ) {
          return { nullptr, vec3( 0, 0, 0 ), { 0, 0, 0, 0, 0, -1, false } };
        }
        const usize      mark = scratch.pos();
        hull_built       b    = hull_build( points, count, options, scratch );
        const hull_data *h    = hull_form_lean( b.form, out, scratch );
        hull_end_build( b.report, *h, out, scratch, mark );
        return { h, b.form.centroid, b.report };
      }

      template <class O>
      inline polygon_hull_reported polygon_hull_of(
        const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
        const O &options
      ) {
        if( count == 0 ) {
          return { nullptr, vec3( 0, 0, 0 ), { 0, 0, 0, 0, 0, -1, false } };
        }
        const usize         mark = scratch.pos();
        hull_built          b    = hull_build( points, count, options, scratch );
        const polygon_hull *h =
          hull_form_polygons( hull_merged( b.form, options, scratch ), out, scratch );
        hull_end_build( b.report, *h, out, scratch, mark );
        return { h, b.form.centroid, b.report };
      }

      template <class O>
      inline hull_dataf_reported hull_dataf_of(
        const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
        const O &options
      ) {
        if( count == 0 ) {
          return { nullptr, vec3( 0, 0, 0 ), { 0, 0, 0, 0, 0, -1, false } };
        }
        const usize       mark = scratch.pos();
        const vec3       *w    = hull_widened( points, count, scratch );
        hull_built        b    = hull_build( w, count, options, scratch );
        const hull_dataf *h    = hull_form_leanf( b.form, out, scratch );
        hull_end_build( b.report, *h, out, scratch, mark );
        return { h, b.form.centroid, b.report };
      }

      template <class O>
      inline polygon_hullf_reported polygon_hullf_of(
        const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
        const O &options
      ) {
        if( count == 0 ) {
          return { nullptr, vec3( 0, 0, 0 ), { 0, 0, 0, 0, 0, -1, false } };
        }
        const usize          mark = scratch.pos();
        const vec3          *w    = hull_widened( points, count, scratch );
        hull_built           b    = hull_build( w, count, options, scratch );
        const polygon_hullf *h =
          hull_form_polygonsf( hull_merged( b.form, options, scratch ), out, scratch );
        hull_end_build( b.report, *h, out, scratch, mark );
        return { h, b.form.centroid, b.report };
      }
    } // namespace helpers

    inline convex_hull_reported make_convex_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      return helpers::convex_hull_of( points, count, out, scratch, options );
    }

    inline hull_data_reported make_hull_data_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      return helpers::hull_data_of( points, count, out, scratch, options );
    }

    inline polygon_hull_reported make_polygon_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      return helpers::polygon_hull_of( points, count, out, scratch, options );
    }

    inline convex_hull_reported make_convex_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      return helpers::convex_hull_of( points, count, out, scratch, options );
    }

    inline hull_data_reported make_hull_data_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      return helpers::hull_data_of( points, count, out, scratch, options );
    }

    inline polygon_hull_reported make_polygon_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      return helpers::polygon_hull_of( points, count, out, scratch, options );
    }

    inline convex_hull_reported make_convex_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      return helpers::convex_hull_of( points, count, out, scratch, options );
    }

    inline hull_data_reported make_hull_data_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      return helpers::hull_data_of( points, count, out, scratch, options );
    }

    inline polygon_hull_reported make_polygon_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      return helpers::polygon_hull_of( points, count, out, scratch, options );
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
      r->face_gap = helpers::hull_copy_gaps( h.face_gap, h.face_count, out );
      helpers::hull_copy_numbers( *r, h );
      for( int k = 0; k < 27; ++k ) {
        r->starts[k] = h.starts[k];
      }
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
      r->face_padded_count = h.face_padded_count;
      helpers::hull_copy_numbers( *r, h );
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
      return helpers::hull_dataf_of( points, count, out, scratch, options );
    }

    inline polygon_hullf_reported make_polygon_hullf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      return helpers::polygon_hullf_of( points, count, out, scratch, options );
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
      return helpers::hull_dataf_of( points, count, out, scratch, options );
    }

    inline polygon_hullf_reported make_polygon_hullf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      return helpers::polygon_hullf_of( points, count, out, scratch, options );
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
      return helpers::hull_dataf_of( points, count, out, scratch, options );
    }

    inline polygon_hullf_reported make_polygon_hullf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      return helpers::polygon_hullf_of( points, count, out, scratch, options );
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

      // A solid's measures change with the move; a flat hull's stay.
      template <class H> inline void hull_set_moved( H &h, const rounded_shift &t ) {
        if( h.dimension == 3 ) {
          h.mean_width = t.mean_width;
          h.solid      = t.solid;
          h.surface    = t.surface;
        }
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
      helpers::hull_set_moved( *c, t );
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
      helpers::hull_set_moved( *c, t );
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
      helpers::hull_set_moved( *c, t );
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
      helpers::hull_set_moved( *c, t );
      return { c, base.centroid + t.s };
    }

  } // namespace geometric
} // namespace styx
