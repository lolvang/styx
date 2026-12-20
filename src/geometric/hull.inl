#pragma once

#include "helpers/hull_helpers.inl"

namespace styx {
  namespace geometric {

    inline convex_hull_placed make_convex_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior
    ) {
      quickhull_options options;
      options.interior = interior;
      return make_convex_hull( points, count, out, scratch, options );
    }

    inline hull_data_placed make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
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
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      convex_hull_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      if( helpers::hull_covers( options ) ) {
        // a covering hull: the exact hull of its points, built as this layout
        const std::size_t                mark = scratch.pos();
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

    inline hull_data_reported make_hull_data_reported(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      hull_data_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      if( helpers::hull_covers( options ) ) {
        // a covering hull: the exact hull of its points, built as this layout
        const std::size_t                mark = scratch.pos();
        const helpers::hull_cover_points c = helpers::hull_cover( points, count, options, scratch );
        if( c.count > 0 ) {
          r = make_hull_data_reported(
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
      r.centroid                = b.hull.form.centroid;
      r.report.budget_reached   = b.hull.budget_reached;
      r.report.build_points     = b.build_points;
      r.report.vertex_count     = r.hull->vertex_count;
      r.report.face_count       = r.hull->face_count;
      r.report.dimension        = r.hull->dimension;
      if( options.measure_error ) {
        r.report.error = helpers::hull_error_lean( *r.hull, r.centroid, points, count, scratch );
        r.report.overshoot = 0; // its vertices are input points
      }
      return r;
    }

    inline polygon_hull_reported make_polygon_hull_reported(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      polygon_hull_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      if( helpers::hull_covers( options ) ) {
        // a covering hull: the exact hull of its points, built as this layout
        const std::size_t                mark = scratch.pos();
        const helpers::hull_cover_points c = helpers::hull_cover( points, count, options, scratch );
        if( c.count > 0 ) {
          r = make_polygon_hull_reported(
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
      r.hull     = helpers::hull_form_polygons( merged, out );
      r.centroid = merged.centroid;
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

    // ---- The exact grid hull ----------------------------------------------------------------

    inline convex_hull_reported make_convex_hull_reported(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      convex_hull_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The build up to the shared form, in scratch, then the layout into out.
      const std::size_t       mark = scratch.pos();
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
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      hull_data_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The build up to the shared form, in scratch, then the layout into out.
      const std::size_t       mark = scratch.pos();
      const helpers::gh_built g    = helpers::grid_hull_form( points, count, options, scratch );
      r.hull                       = helpers::hull_form_lean( g.form, out, scratch );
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

    inline polygon_hull_reported make_polygon_hull_reported(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      polygon_hull_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The build up to the shared form, in scratch, then the layout into out.
      const std::size_t       mark = scratch.pos();
      const helpers::gh_built g    = helpers::grid_hull_form( points, count, options, scratch );
      r.hull                       = helpers::hull_form_polygons( g.form, out );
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

    inline const hull_dataf *convert_hull_dataf( const hull_data &h, mem::arena_ref out ) {
      hull_dataf *r     = out.push<hull_dataf>();
      fp32       *x     = out.push_array<fp32>( h.padded_count );
      fp32       *y     = out.push_array<fp32>( h.padded_count );
      fp32       *z     = out.push_array<fp32>( h.padded_count );
      fp32       *nx    = out.push_array<fp32>( h.face_count );
      fp32       *ny    = out.push_array<fp32>( h.face_count );
      fp32       *nz    = out.push_array<fp32>( h.face_count );
      uint32      nbs   = h.vertex_count > 0 ? h.vertex_first[h.vertex_count] : 0;
      fp32        bound = 0;
      for( uint32 v = 0; v < h.padded_count; ++v ) {
        x[v]            = fp32( h.x[v] );
        y[v]            = fp32( h.y[v] );
        z[v]            = fp32( h.z[v] );
        const fp32 c[3] = { std::fabs( x[v] ), std::fabs( y[v] ), std::fabs( z[v] ) };
        for( int k = 0; k < 3; ++k ) {
          bound = c[k] > bound ? c[k] : bound;
        }
      }
      for( uint32 f = 0; f < h.face_count; ++f ) {
        nx[f] = fp32( h.normals[f].x );
        ny[f] = fp32( h.normals[f].y );
        nz[f] = fp32( h.normals[f].z );
      }
      const int64 tl = os::ticks();
      if( h.piece_first != 0 ) {
        // The pieces' own corners lowered again in fp32's rounding, parents first, as the
        // double build did (helpers::hull_split_form); the pieces keep their face's normal.
        // A piece has 3 or 4 corners (helpers::hull_piece_most). From its first edge u -> v: the
        // third corner is the neighbour after u round v, and the last the neighbour before v round
        // u, which is the third on a triangle. Its parent lies across the chord u -> last, so its
        // corners run u, last, the neighbour after u round last, ..., the neighbour before last
        // round u: on a triangle parent the same corner twice. Each pair of scans is independent.
        static_assert( helpers::hull_piece_most == 4, "a piece's corners are found directly" );
        uint32 ring[4], par[4];
        vec3   others[2];
        for( uint32 q = h.piece_first; q < h.face_count; ++q ) {
          ring[0]         = h.face_edges[2 * q];
          ring[1]         = h.face_edges[2 * q + 1];
          ring[2]         = helpers::hull_after( h, ring[1], ring[0] );
          const uint32 l  = helpers::hull_before( h, ring[0], ring[1] );
          const uint32 n  = l == ring[2] ? 3 : 4;
          ring[3]         = l;
          par[0]          = ring[0];
          par[1]          = l;
          par[2]          = helpers::hull_after( h, l, ring[0] );
          par[3]          = helpers::hull_before( h, ring[0], l );
          const uint32 pn = par[3] == par[2] ? 3 : 4;
          const uint32 ia = ring[0], ib = ring[n - 1];
          const vec3   a( x[ia], y[ia], z[ia] ), b( x[ib], y[ib], z[ib] );
          uint32       no = 0;
          for( uint32 i = 0; i < pn; ++i ) {
            if( par[i] != ia && par[i] != ib ) {
              others[no++] = vec3( x[par[i]], y[par[i]], z[par[i]] );
            }
          }
          const helpers::hull_chord_planes cp =
            helpers::hull_chord_planes_of( a, b, others, no, h.normals[q] );
          for( uint32 i = 1; i + 1 < n; ++i ) {
            const uint32 c = ring[i];
            const vec3   p =
              helpers::hull_lower_point( vec3( x[c], y[c], z[c] ), cp, h.normals[q], true );
            x[c] = fp32( p.x );
            y[c] = fp32( p.y );
            z[c] = fp32( p.z );
          }
        }
        bound = 0;
        for( uint32 k = 0; k < h.padded_count; ++k ) {
          const uint32 w  = k < h.vertex_count ? k : 0;
          x[k]            = x[w];
          y[k]            = y[w];
          z[k]            = z[w];
          const fp32 c[3] = { std::fabs( x[k] ), std::fabs( y[k] ), std::fabs( z[k] ) };
          for( int j = 0; j < 3; ++j ) {
            bound = c[j] > bound ? c[j] : bound;
          }
        }
      }
      helpers::temp_split_ticks[5] += os::ticks() - tl;
      r->x            = x;
      r->y            = y;
      r->z            = z;
      r->nx           = nx;
      r->ny           = ny;
      r->nz           = nz;
      r->face_edges   = out.push_array<uint32>( h.face_edges, 2 * std::size_t( h.face_count ) );
      r->vertex_first = out.push_array<uint32>( h.vertex_first, h.vertex_count + 1 );
      r->vertex_neighbours = out.push_array<uint32>( h.vertex_neighbours, nbs );
      r->vertex_across =
        h.vertex_across != nullptr ? out.push_array<uint32>( h.vertex_across, nbs ) : nullptr;
      r->vertex_count = h.vertex_count;
      r->padded_count = h.padded_count;
      r->face_count   = h.face_count;
      r->dimension    = h.dimension;
      for( int k = 0; k < 27; ++k ) {
        r->starts[k] = h.starts[k];
      }
      r->bound       = bound;
      r->volume      = h.volume;
      r->piece_first = h.piece_first;
      return r;
    }

    inline const polygon_hullf *convert_polygon_hullf( const polygon_hull &h, mem::arena_ref out ) {
      polygon_hullf *r       = out.push<polygon_hullf>();
      fp32          *x       = out.push_array<fp32>( h.padded_count );
      fp32          *y       = out.push_array<fp32>( h.padded_count );
      fp32          *z       = out.push_array<fp32>( h.padded_count );
      fp32          *nx      = out.push_array<fp32>( h.face_padded_count );
      fp32          *ny      = out.push_array<fp32>( h.face_padded_count );
      fp32          *nz      = out.push_array<fp32>( h.face_padded_count );
      fp32          *offsets = out.push_array<fp32>( h.face_count );
      fp32           bound   = 0;
      for( uint32 v = 0; v < h.padded_count; ++v ) {
        x[v]            = fp32( h.x[v] );
        y[v]            = fp32( h.y[v] );
        z[v]            = fp32( h.z[v] );
        const fp32 c[3] = { std::fabs( x[v] ), std::fabs( y[v] ), std::fabs( z[v] ) };
        for( int k = 0; k < 3; ++k ) {
          bound = c[k] > bound ? c[k] : bound;
        }
      }
      for( uint32 f = 0; f < h.face_padded_count; ++f ) {
        nx[f] = fp32( h.nx[f] );
        ny[f] = fp32( h.ny[f] );
        nz[f] = fp32( h.nz[f] );
      }
      for( uint32 f = 0; f < h.face_count; ++f ) {
        // The plane through the rounded first corner along the rounded normal, so the stored
        // plane goes through the stored corners rather than the double ones.
        uint32 v   = h.face_vertices[h.face_first[f]];
        offsets[f] = fp32(
          fp64( nx[f] ) * fp64( x[v] ) + fp64( ny[f] ) * fp64( y[v] ) + fp64( nz[f] ) * fp64( z[v] )
        );
      }
      uint32 corners       = h.face_first[h.face_count];
      r->x                 = x;
      r->y                 = y;
      r->z                 = z;
      r->nx                = nx;
      r->ny                = ny;
      r->nz                = nz;
      r->offsets           = offsets;
      r->face_first        = out.push_array<uint32>( h.face_first, h.face_count + 1 );
      r->face_vertices     = out.push_array<uint32>( h.face_vertices, corners );
      r->vertex_count      = h.vertex_count;
      r->padded_count      = h.padded_count;
      r->face_count        = h.face_count;
      r->face_padded_count = h.face_padded_count;
      r->dimension         = h.dimension;
      r->bound             = bound;
      r->volume            = h.volume;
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

    // ---- Support sampling -------------------------------------------------------------------

    inline convex_hull_reported make_convex_hull_reported(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    ) {
      convex_hull_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The support points in scratch, then Quickhull's build of them into out.
      const std::size_t        mark = scratch.pos();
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
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    ) {
      hull_data_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The support points in scratch, then Quickhull's build of them into out.
      const std::size_t        mark = scratch.pos();
      const helpers::ss_points s    = helpers::ss_sample( points, count, sample.steps, scratch );
      r                             = make_hull_data_reported(
        s.points, s.count, out, scratch, helpers::ss_build_options( sample )
      );
      helpers::ss_report( r.report, count, s, sample );
      if( sample.measure_error ) {
        r.report.error = helpers::hull_error_lean( *r.hull, r.centroid, points, count, scratch );
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above them
      }
      return r;
    }

    inline polygon_hull_reported make_polygon_hull_reported(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    ) {
      polygon_hull_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      // The support points in scratch, then Quickhull's build of them into out.
      const std::size_t        mark = scratch.pos();
      const helpers::ss_points s    = helpers::ss_sample( points, count, sample.steps, scratch );
      r                             = make_polygon_hull_reported(
        s.points, s.count, out, scratch, helpers::ss_build_options( sample )
      );
      helpers::ss_report( r.report, count, s, sample );
      if( sample.measure_error ) {
        r.report.error =
          helpers::hull_error_polygons( *r.hull, r.centroid, points, count, scratch );
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above them
      }
      return r;
    }

    // ---- The plain names ---------------------------------------------------------------------

    inline convex_hull_placed make_convex_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      const convex_hull_reported r =
        make_convex_hull_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline hull_data_placed make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      const hull_data_reported r =
        make_hull_data_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline polygon_hull_placed make_polygon_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      const polygon_hull_reported r =
        make_polygon_hull_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline convex_hull_placed make_convex_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      const convex_hull_reported r =
        make_convex_hull_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline hull_data_placed make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      const hull_data_reported r =
        make_hull_data_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline polygon_hull_placed make_polygon_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      const polygon_hull_reported r =
        make_polygon_hull_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline convex_hull_placed make_convex_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      const convex_hull_reported r =
        make_convex_hull_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline hull_data_placed make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      const hull_data_reported r =
        make_hull_data_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline polygon_hull_placed make_polygon_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      const polygon_hull_reported r =
        make_polygon_hull_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    // ---- Float hulls of fp32 points ----------------------------------------------------------

    namespace helpers {
      inline const vec3 *hull_widened(
        const vec3f *points, std::size_t count, mem::arena_ref scratch
      ) {
        vec3 *w = scratch.push_array<vec3>( count );
        for( std::size_t i = 0; i < count; ++i ) {
          w[i] = vec3( points[i].x, points[i].y, points[i].z );
        }
        return w;
      }
    } // namespace helpers

    inline hull_dataf_placed make_hull_dataf(
      const vec3f *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior, fp64 tolerance
    ) {
      quickhull_options options;
      options.interior  = interior;
      options.tolerance = tolerance;
      return make_hull_dataf( points, count, out, scratch, options );
    }

    inline hull_dataf_reported make_hull_dataf_reported(
      const vec3f *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      hull_dataf_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      const std::size_t        mark = scratch.pos();
      const vec3              *w    = helpers::hull_widened( points, count, scratch );
      const hull_data_reported d = make_hull_data_reported( w, count, scratch, scratch, options );
      r.hull                     = convert_hull_dataf( *d.hull, out );
      r.centroid                 = d.centroid;
      r.report                   = d.report;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark );
      }
      return r;
    }

    inline polygon_hullf_reported make_polygon_hullf_reported(
      const vec3f *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      polygon_hullf_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      const std::size_t           mark = scratch.pos();
      const vec3                 *w    = helpers::hull_widened( points, count, scratch );
      const polygon_hull_reported d =
        make_polygon_hull_reported( w, count, scratch, scratch, options );
      r.hull     = convert_polygon_hullf( *d.hull, out );
      r.centroid = d.centroid;
      r.report   = d.report;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark );
      }
      return r;
    }

    inline hull_dataf_placed make_hull_dataf(
      const vec3f *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      const hull_dataf_reported r =
        make_hull_dataf_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline polygon_hullf_placed make_polygon_hullf(
      const vec3f *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    ) {
      const polygon_hullf_reported r =
        make_polygon_hullf_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline hull_dataf_reported make_hull_dataf_reported(
      const vec3f *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      hull_dataf_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      const std::size_t        mark = scratch.pos();
      const vec3              *w    = helpers::hull_widened( points, count, scratch );
      const hull_data_reported d = make_hull_data_reported( w, count, scratch, scratch, options );
      r.hull                     = convert_hull_dataf( *d.hull, out );
      r.centroid                 = d.centroid;
      r.report                   = d.report;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark );
      }
      return r;
    }

    inline polygon_hullf_reported make_polygon_hullf_reported(
      const vec3f *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      polygon_hullf_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      const std::size_t           mark = scratch.pos();
      const vec3                 *w    = helpers::hull_widened( points, count, scratch );
      const polygon_hull_reported d =
        make_polygon_hull_reported( w, count, scratch, scratch, options );
      r.hull     = convert_polygon_hullf( *d.hull, out );
      r.centroid = d.centroid;
      r.report   = d.report;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark );
      }
      return r;
    }

    inline hull_dataf_placed make_hull_dataf(
      const vec3f *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      const hull_dataf_reported r =
        make_hull_dataf_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline polygon_hullf_placed make_polygon_hullf(
      const vec3f *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    ) {
      const polygon_hullf_reported r =
        make_polygon_hullf_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline hull_dataf_reported make_hull_dataf_reported(
      const vec3f *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      hull_dataf_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      const std::size_t        mark = scratch.pos();
      const vec3              *w    = helpers::hull_widened( points, count, scratch );
      const hull_data_reported d = make_hull_data_reported( w, count, scratch, scratch, options );
      r.hull                     = convert_hull_dataf( *d.hull, out );
      r.centroid                 = d.centroid;
      r.report                   = d.report;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark );
      }
      return r;
    }

    inline polygon_hullf_reported make_polygon_hullf_reported(
      const vec3f *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      polygon_hullf_reported r = { nullptr, vec3( 0, 0, 0 ), { count, 0, 0, 0, 0, -1, false } };
      if( count == 0 ) {
        return r;
      }
      const std::size_t           mark = scratch.pos();
      const vec3                 *w    = helpers::hull_widened( points, count, scratch );
      const polygon_hull_reported d =
        make_polygon_hull_reported( w, count, scratch, scratch, options );
      r.hull     = convert_polygon_hullf( *d.hull, out );
      r.centroid = d.centroid;
      r.report   = d.report;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark );
      }
      return r;
    }

    inline hull_dataf_placed make_hull_dataf(
      const vec3f *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      const hull_dataf_reported r =
        make_hull_dataf_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

    inline polygon_hullf_placed make_polygon_hullf(
      const vec3f *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    ) {
      const polygon_hullf_reported r =
        make_polygon_hullf_reported( points, count, out, scratch, hull_unmeasured( options ) );
      return { r.hull, r.centroid };
    }

  } // namespace geometric
} // namespace styx
