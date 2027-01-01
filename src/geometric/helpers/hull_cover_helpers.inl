#pragma once

#include "hull_helpers.inl"

namespace styx {
  namespace geometric {
    namespace helpers {

      // ---- Covering hulls (quickhull_options::cover) ------------------------------------------

      // The points whose hull is the covering hull, in scratch; count 0 when there is none (no
      // cover or budget, or the budget hull isn't a solid), and the build goes on as usual.
      struct hull_cover_points {
        const vec3 *points;
        uint32      count;
        usize build_points;   // the budget build's
        bool        budget_reached; // the budget build's
      };

      // The options for the covering hull's own build: the exact hull of its points.
      inline quickhull_options hull_cover_build_options( const quickhull_options &options ) {
        quickhull_options o = options;
        o.tolerance         = 0;
        o.vertex_limit      = 0;
        o.face_limit        = 0;
        o.cover             = hull_cover_none;
        o.coplanar_list     = false;
        o.measure_error     = false;
        return o;
      }

      // The corners of the region planes n.(x - centre) <= o enclose (each o > 0: the centre
      // inside), into out (room for `room`): through the polar dual about the centre, where a
      // plane is the point n / o, the planes' hull's faces are the corners. Returns the count,
      // or a count above room when they don't fit or bound no solid (out then holds nothing
      // useful).
      inline uint32 hull_plane_corners(
        const vec3 *normals, const fp64 *offsets, uint32 count, const vec3 &centre, vec3 *out,
        uint32 room, mem::arena_ref scratch
      ) {
        const usize mark = scratch.pos();
        vec3             *dual = scratch.push_array<vec3>( count );
        for( uint32 f = 0; f < count; ++f ) {
          dual[f] = normals[f] / offsets[f];
        }
        quickhull_options exact;
        exact.tolerance    = 0;
        exact.interior     = hull_interior_none;
        const qh_build   d = quickhull( dual, count, scratch, false, exact, scratch, true );
        const hull_form &g = d.hull.form;
        uint32           r = g.face_count;
        if( g.dimension == 3 && r <= room ) {
          for( uint32 f = 0; f < r; ++f ) {
            // the dual face's plane m.y = q, about the origin of the dual points
            const vec3   m = g.normals[f];
            const uint32 c = g.corners[g.face_first[f]];
            const fp64   q = dot( m, vec3( g.x[c], g.y[c], g.z[c] ) ) + dot( m, g.centroid );
            out[f]         = centre + m / q;
          }
        } else if( g.dimension != 3 ) {
          r = room + 1;
        }
        scratch.pop( scratch.pos() - mark );
        return r;
      }

      // How far the corners stand beyond the plane n.(x - centre) <= offset.
      inline fp64 hull_crop_depth(
        const vec3 &n, fp64 offset, const vec3 *corners, uint32 count, const vec3 &centre
      ) {
        fp64 d = -DBL_MAX;
        for( uint32 k = 0; k < count; ++k ) {
          const fp64 t = dot( n, corners[k] - centre );
          d            = t > d ? t : d;
        }
        return d - offset;
      }

      // Planes, the one with the largest depth first.
      struct hull_deepest {
        const fp64 *depth;

        bool before( uint32 a, uint32 b ) const { return depth[a] > depth[b]; }
      };

      // The principal axes of the form's vertices (about its centroid): the eigenvectors of
      // their covariance, by cyclic Jacobi rotations. Columns of the returned basis; any
      // orthonormal basis when the vertices give none.
      struct hull_axes {
        vec3 axis[3];
      };

      inline hull_axes hull_principal_axes( const hull_form &h ) {
        fp64 c[3][3] = { { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 } };
        for( uint32 v = 0; v < h.vertex_count; ++v ) {
          const fp64 p[3] = { h.x[v], h.y[v], h.z[v] };
          for( int i = 0; i < 3; ++i ) {
            for( int j = 0; j < 3; ++j ) {
              c[i][j] += p[i] * p[j];
            }
          }
        }
        fp64 e[3][3] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } }; // rows: the axes so far
        for( int sweep = 0; sweep < 16; ++sweep ) {
          const fp64 off = c[0][1] * c[0][1] + c[0][2] * c[0][2] + c[1][2] * c[1][2];
          const fp64 on  = c[0][0] * c[0][0] + c[1][1] * c[1][1] + c[2][2] * c[2][2];
          if( off <= 1e-30 * on ) {
            break;
          }
          for( int p = 0; p < 2; ++p ) {
            for( int q = p + 1; q < 3; ++q ) {
              if( c[p][q] == 0 ) {
                continue;
              }
              // the rotation in the p, q plane that zeroes c[p][q]
              const fp64 theta = ( c[q][q] - c[p][p] ) / ( 2 * c[p][q] );
              const fp64 t     = ( theta >= 0 ? 1.0 : -1.0 ) /
                                 ( ( theta >= 0 ? theta : -theta ) + sqrt( theta * theta + 1 ) );
              const fp64 cs = 1 / sqrt( t * t + 1 ), sn = t * cs;
              for( int k = 0; k < 3; ++k ) {
                const fp64 a = c[k][p], b = c[k][q];
                c[k][p] = cs * a - sn * b;
                c[k][q] = sn * a + cs * b;
              }
              for( int k = 0; k < 3; ++k ) {
                const fp64 a = c[p][k], b = c[q][k];
                c[p][k] = cs * a - sn * b;
                c[q][k] = sn * a + cs * b;
              }
              for( int k = 0; k < 3; ++k ) {
                const fp64 a = e[p][k], b = e[q][k];
                e[p][k] = cs * a - sn * b;
                e[q][k] = sn * a + cs * b;
              }
            }
          }
        }
        hull_axes r;
        for( int i = 0; i < 3; ++i ) {
          r.axis[i] = vec3( e[i][0], e[i][1], e[i][2] );
        }
        return r;
      }

      // Crop (hull_cover_crop, PhysX's default): the box round the input on the exact hull's
      // principal axes, cut each time by the exact hull's plane it stands furthest beyond,
      // until the next cut would take it over the budget or none stands out. In scratch.
      inline hull_cover_points hull_crop(
        const vec3 *points, usize n, const quickhull_options &options, mem::arena_ref scratch
      ) {
        hull_cover_points r     = { nullptr, 0, 0, false };
        quickhull_options exact = options;
        exact.tolerance         = 0;
        exact.vertex_limit      = 0;
        exact.face_limit        = 0;
        exact.cover             = hull_cover_none;
        exact.measure_error     = false;
        const qh_build   b      = quickhull( points, n, scratch, false, exact, scratch, true );
        const hull_form &h      = b.hull.form;
        if( h.dimension != 3 ) {
          return r;
        }
        const uint32 nf      = h.face_count;
        fp64        *offsets = scratch.push_array<fp64>( nf ); // about h's centroid
        for( uint32 f = 0; f < nf; ++f ) {
          fp64 o = -DBL_MAX;
          for( uint32 k = h.face_first[f]; k < h.face_first[f + 1]; ++k ) {
            const uint32 v = h.corners[k];
            const fp64   d = dot( h.normals[f], vec3( h.x[v], h.y[v], h.z[v] ) );
            o              = d > o ? d : o;
          }
          offsets[f] = o;
        }
        // The vertex budget, at least a box's 8; a face budget counts the cut planes.
        uint32 room = options.vertex_limit != 0 ? options.vertex_limit : 0xffffffffu;
        room        = room < 8 ? 8 : room;
        const uint32 plane_room =
          options.face_limit != 0 ? ( options.face_limit < 6 ? 6 : options.face_limit ) : nf + 6;
        // The planes so far: the box's six, then the cuts.
        vec3           *normals = scratch.push_array<vec3>( usize( nf ) + 6 );
        fp64           *planes  = scratch.push_array<fp64>( usize( nf ) + 6 );
        const hull_axes axes    = hull_principal_axes( h );
        fp64            scale   = 0;
        for( int i = 0; i < 3; ++i ) {
          fp64 hi = -DBL_MAX, lo = DBL_MAX;
          for( uint32 v = 0; v < h.vertex_count; ++v ) {
            const fp64 d = dot( axes.axis[i], vec3( h.x[v], h.y[v], h.z[v] ) );
            hi           = d > hi ? d : hi;
            lo           = d < lo ? d : lo;
          }
          normals[2 * i]     = axes.axis[i];
          planes[2 * i]      = hi;
          normals[2 * i + 1] = -axes.axis[i];
          planes[2 * i + 1]  = -lo;
          scale              = hi - lo > scale ? hi - lo : scale;
        }
        uint32 count    = 6;
        uint32 room_out = room < 0x7fffffffu ? room : 2 * nf + 16;
        vec3  *corners  = scratch.push_array<vec3>( room_out );
        vec3  *next     = scratch.push_array<vec3>( room_out );
        uint32 ncorners =
          hull_plane_corners( normals, planes, count, h.centroid, corners, room_out, scratch );
        if( ncorners > room_out ) {
          return r;
        }
        // A max-heap of the planes by how far the corners stood beyond each when last
        // measured. Cuts only shrink the shape, so a measure is an upper bound: the top is
        // measured again, and taken when it still stands out at least as far as the next.
        // Below this a plane no longer cuts: the tolerance, as for the lean build (relative to
        // half the vertices' bounding box diagonal), and rounding.
        vec3 lo( h.x[0], h.y[0], h.z[0] ), hi = lo;
        for( uint32 v = 1; v < h.vertex_count; ++v ) {
          const vec3 p( h.x[v], h.y[v], h.z[v] );
          lo = vec3( p.x < lo.x ? p.x : lo.x, p.y < lo.y ? p.y : lo.y, p.z < lo.z ? p.z : lo.z );
          hi = vec3( p.x > hi.x ? p.x : hi.x, p.y > hi.y ? p.y : hi.y, p.z > hi.z ? p.z : hi.z );
        }
        const fp64 within = options.tolerance * 0.5 * len( hi - lo );
        const fp64 flat   = within > 1e-12 * scale ? within : 1e-12 * scale;
        bool       full   = false; // a cut was refused for the budget
        fp64      *depth  = scratch.push_array<fp64>( nf );
        typedef col::fixed_array<uint32> planes_left;
        col::heap<uint32, hull_deepest, planes_left> heap(
          planes_left( scratch, nf ), hull_deepest{ depth }
        );
        for( uint32 f = 0; f < nf; ++f ) {
          const fp64 d = hull_crop_depth( h.normals[f], offsets[f], corners, ncorners, h.centroid );
          if( d > flat ) {
            depth[f] = d;
            heap.items.push( f );
          }
        }
        heap.settle();
        while( count < plane_room && heap.count() > 0 ) {
          const uint32 top = heap.top();
          const fp64   d =
            hull_crop_depth( h.normals[top], offsets[top], corners, ncorners, h.centroid );
          if( d <= flat ) {
            heap.pop();
            continue;
          }
          // the next largest bound: the larger of the top's children
          fp64 next_bound = -DBL_MAX;
          if( heap.count() > 1 ) {
            next_bound = depth[heap.items[1]];
          }
          if( heap.count() > 2 && depth[heap.items[2]] > next_bound ) {
            next_bound = depth[heap.items[2]];
          }
          if( d < next_bound ) {
            depth[top] = d;
            heap.settle_top();
            continue;
          }
          normals[count] = h.normals[top];
          planes[count]  = offsets[top];
          const uint32 c =
            hull_plane_corners( normals, planes, count + 1, h.centroid, next, room_out, scratch );
          if( c > room ) {
            full = true;
            break;
          }
          heap.pop();
          ++count;
          ncorners = c;
          vec3 *t  = corners;
          corners  = next;
          next     = t;
        }
        r.points         = corners;
        r.count          = ncorners;
        r.build_points   = b.build_points;
        r.budget_reached = full || ( options.face_limit != 0 && count >= plane_room );
        return r;
      }

      // The covering hull's points (hull_cover), in scratch.
      inline hull_cover_points hull_cover(
        const vec3 *points, usize n, const quickhull_options &options, mem::arena_ref scratch
      ) {
        hull_cover_points r = { nullptr, 0, 0, false };
        if( !hull_covers( options ) || n == 0 || n > 0xffffffffu ) {
          return r;
        }
        return hull_crop( points, n, options, scratch );
      }

      // A covering hull's error (the input outside it) and overshoot (it outside the input):
      // the error pass of the input against the exact hull of the covering points, and of the
      // covering points against the input's exact hull (about one more build).
      struct hull_cover_measures {
        fp64 error;
        fp64 overshoot;
      };

      inline hull_cover_measures hull_cover_measure(
        const hull_cover_points &c, const vec3 *points, usize n, mem::arena_ref scratch
      ) {
        const usize mark = scratch.pos();
        quickhull_options exact;
        exact.tolerance       = 0;
        hull_cover_measures r = { 0, 0 };
        const qh_build own   = quickhull( c.points, c.count, scratch, false, exact, scratch, true );
        r.error              = hull_error_form( own.hull.form, points, n, scratch );
        const qh_build input = quickhull( points, n, scratch, false, exact, scratch, true );
        r.overshoot          = hull_error_form( input.hull.form, c.points, c.count, scratch );
        scratch.pop( scratch.pos() - mark );
        return r;
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
