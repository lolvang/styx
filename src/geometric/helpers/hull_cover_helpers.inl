#pragma once

#include "hull_clip_helpers.inl"

namespace styx {
  namespace geometric {
    namespace helpers {

      // ---- Covering hulls (quickhull_options::cover) ------------------------------------------

      // The points whose hull is the covering hull, in scratch; count 0 when there is none (no
      // cover or budget, or the budget hull isn't a solid), and the build goes on as usual.
      struct hull_cover_points {
        const vec3 *points         = nullptr;
        uint32      count          = 0;
        usize       build_points   = 0;     // the exact hull's build
        bool        budget_reached = false; // a cut was left out for the budget
        hull_form   exact;                  // the input's exact hull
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

      // How far the corners stand beyond the plane.
      inline fp64 hull_crop_depth( const hull_plane &p, const vec3 *corners, uint32 count ) {
        fp64 d = -DBL_MAX;
        for( uint32 k = 0; k < count; ++k ) {
          const fp64 t = dot( p.normal, corners[k] );
          d            = t > d ? t : d;
        }
        return d - p.offset;
      }

      // Room for the cropped shape's faces. Three faces or more meet in each of its corners, so F
      // faces have at most 2 F corners, and 6 F with each counted in all of its faces.
      struct hull_crop_room {
        vec3   *points;  // 2 F
        uint32 *first;   // F + 1
        uint32 *corners; // 6 F
        vec3   *normals; // F
        uint32 *source;  // F
      };

      inline hull_crop_room hull_make_crop_room( uint32 faces, mem::arena_ref scratch ) {
        hull_crop_room r;
        r.points  = scratch.push_array<vec3>( 2 * usize( faces ) );
        r.first   = scratch.push_array<uint32>( usize( faces ) + 1 );
        r.corners = scratch.push_array<uint32>( 6 * usize( faces ) );
        r.normals = scratch.push_array<vec3>( faces );
        r.source  = scratch.push_array<uint32>( faces );
        return r;
      }

      // The box with its middle at `middle`, `half` to each side along the axes.
      inline cut_faces hull_crop_box(
        const hull_crop_room &to, const vec3 *axis, const vec3 &middle, const fp64 *half
      ) {
        // corner k is on the upper side of axis i when bit i of k is set
        constexpr uint32 sides[6][4] = { { 1, 3, 7, 5 }, { 0, 4, 6, 2 }, { 2, 6, 7, 3 },
                                         { 0, 1, 5, 4 }, { 4, 5, 7, 6 }, { 0, 2, 3, 1 } };
        for( uint32 k = 0; k < 8; ++k ) {
          to.points[k] = middle + axis[0] * ( k & 1 ? half[0] : -half[0] ) +
                         axis[1] * ( k & 2 ? half[1] : -half[1] ) +
                         axis[2] * ( k & 4 ? half[2] : -half[2] );
        }
        for( uint32 f = 0; f < 6; ++f ) {
          to.first[f]   = 4 * f;
          to.normals[f] = f % 2 == 0 ? axis[f / 2] : -axis[f / 2];
          to.source[f]  = f;
          for( uint32 k = 0; k < 4; ++k ) {
            to.corners[4 * f + k] = sides[f][k];
          }
        }
        to.first[6] = 24;
        return { to.points, to.first, to.corners, to.normals, to.source, 8, 6 };
      }

      // The corners that are left: those that three faces or more meet in. Cutting along a corner
      // can leave one on an edge, and points that no face has stay in the list.
      struct hull_crop_corners {
        uint32 *place; // per point: its number among them, or qh_none
        uint32  count;
      };

      inline hull_crop_corners hull_count_corners( const cut_faces &c, mem::arena_ref scratch ) {
        uint32 *meet = scratch.push_array_zeroed<uint32>( c.point_count );
        for( uint32 k = 0; k < c.first[c.face_count]; ++k ) {
          ++meet[c.corners[k]];
        }
        uint32 count = 0;
        for( uint32 p = 0; p < c.point_count; ++p ) {
          meet[p] = meet[p] > 2 ? count++ : qh_none;
        }
        return { meet, count };
      }

      // Copies the faces, with those corners alone.
      inline cut_faces hull_keep_crop(
        const hull_crop_room &to, const cut_faces &c, const hull_crop_corners &left
      ) {
        uint32 n = 0;
        for( uint32 p = 0; p < c.point_count; ++p ) {
          if( left.place[p] != qh_none ) {
            to.points[left.place[p]] = c.points[p];
          }
        }
        to.first[0] = 0;
        for( uint32 f = 0; f < c.face_count; ++f ) {
          for( uint32 k = c.first[f]; k < c.first[f + 1]; ++k ) {
            const uint32 at = left.place[c.corners[k]];
            if( at != qh_none ) {
              to.corners[n++] = at;
            }
          }
          to.first[f + 1] = n;
          to.normals[f]   = c.normals[f];
          to.source[f]    = c.source[f];
        }
        return { to.points, to.first, to.corners, to.normals, to.source, left.count, c.face_count };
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

      // The planes of the form's faces, about its centroid: each through the corner that is
      // furthest out along the normal.
      inline hull_plane *hull_form_planes( const hull_form &h, mem::arena_ref scratch ) {
        hull_plane *planes = scratch.push_array<hull_plane>( h.face_count );
        for( uint32 f = 0; f < h.face_count; ++f ) {
          fp64 o = -DBL_MAX;
          for( uint32 k = h.face_first[f]; k < h.face_first[f + 1]; ++k ) {
            const fp64 d = dot( h.normals[f], hull_form_vertex( h, h.corners[k] ) );
            o            = d > o ? d : o;
          }
          planes[f] = { h.normals[f], o };
        }
        return planes;
      }

      // How many faces and corners the cropped box may have: at least the 6 and 8 it starts with.
      struct hull_crop_budget {
        uint32 faces;
        uint32 corners;
      };

      inline hull_crop_budget hull_choose_crop_budget(
        uint32 exact_faces, const quickhull_options &options
      ) {
        hull_crop_budget r;
        r.faces = exact_faces + 6;
        if( options.face_limit != 0 && options.face_limit < r.faces ) {
          r.faces = options.face_limit < 6 ? 6 : options.face_limit;
        }
        r.corners = 2 * r.faces;
        if( options.vertex_limit != 0 && options.vertex_limit < r.corners ) {
          r.corners = options.vertex_limit < 8 ? 8 : options.vertex_limit;
        }
        return r;
      }

      // The box round the form on those axes, about its centroid.
      struct hull_axis_box {
        vec3 middle;
        fp64 half[3];
        fp64 longest; // its longest side
      };

      inline hull_axis_box hull_box_on_axes( const hull_form &h, const hull_axes &axes ) {
        hull_axis_box r;
        r.middle  = vec3( 0, 0, 0 );
        r.longest = 0;
        for( int i = 0; i < 3; ++i ) {
          fp64 high = -DBL_MAX, low = DBL_MAX;
          for( uint32 v = 0; v < h.vertex_count; ++v ) {
            const fp64 d = dot( axes.axis[i], hull_form_vertex( h, v ) );
            high         = d > high ? d : high;
            low          = d < low ? d : low;
          }
          r.half[i] = 0.5 * ( high - low );
          r.middle  = r.middle + axes.axis[i] * ( 0.5 * ( high + low ) );
          r.longest = high - low > r.longest ? high - low : r.longest;
        }
        return r;
      }

      typedef col::heap<uint32, hull_deepest, col::fixed_array<uint32>> hull_plane_heap;

      // The plane that the corners stand furthest beyond, taken off the heap, or qh_none when they
      // stand beyond none by more than `flat`.
      //
      // The heap has the planes by `depth`, how far the corners stood beyond each when last
      // measured. Cuts only shrink the shape, so a measure is an upper bound: the top is measured
      // again, and taken when it still stands out at least as far as the next.
      inline uint32 hull_next_crop(
        hull_plane_heap &heap, fp64 *depth, const hull_plane *planes, const cut_faces &shape,
        fp64 flat
      ) {
        while( heap.count() > 0 ) {
          const uint32 top = heap.top();
          const fp64   d   = hull_crop_depth( planes[top], shape.points, shape.point_count );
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
          if( d >= next_bound ) {
            heap.pop();
            return top;
          }
          depth[top] = d;
          heap.settle_top();
        }
        return qh_none;
      }

      struct hull_cropped {
        cut_faces shape; // in the room
        bool      full;  // a cut was refused for the budget
      };

      // Cuts the box by the planes, the one that it stands furthest beyond each time. `flat`: how
      // far it may stand beyond a plane, `on`: as for hull_cut_faces.
      inline hull_cropped hull_crop_by_planes(
        const hull_crop_room &room, cut_faces shape, const hull_plane *planes, uint32 plane_count,
        const hull_crop_budget &most, fp64 flat, fp64 on, mem::arena_ref scratch
      ) {
        fp64           *depth = scratch.push_array<fp64>( plane_count );
        hull_plane_heap heap(
          col::fixed_array<uint32>( scratch, plane_count ), hull_deepest{ depth }
        );
        for( uint32 f = 0; f < plane_count; ++f ) {
          const fp64 d = hull_crop_depth( planes[f], shape.points, shape.point_count );
          if( d > flat ) {
            depth[f] = d;
            heap.items.push( f );
          }
        }
        heap.settle();
        while( shape.face_count < most.faces ) {
          const uint32 next = hull_next_crop( heap, depth, planes, shape, flat );
          if( next == qh_none ) {
            break;
          }
          const usize     mark = scratch.pos();
          const cut_faces cut  = hull_cut_faces( shape, planes[next], on, 6 + next, scratch );
          if( cut.points != shape.points ) { // else it cuts off less than a proper face
            const hull_crop_corners left = hull_count_corners( cut, scratch );
            if( left.count > most.corners ) {
              scratch.pop( scratch.pos() - mark );
              return { shape, true };
            }
            shape = hull_keep_crop( room, cut, left );
          }
          scratch.pop( scratch.pos() - mark );
        }
        return { shape, false };
      }

      // Crop (hull_cover_crop, PhysX's default): the box round the input on the exact hull's
      // principal axes, cut each time by the exact hull's plane it stands furthest beyond,
      // until the next cut would take it over the budget or none stands out. In scratch.
      inline hull_cover_points hull_crop(
        const vec3 *points, usize n, const quickhull_options &options, mem::arena_ref scratch
      ) {
        hull_cover_points r;
        quickhull_options exact = options;
        exact.tolerance         = 0;
        exact.vertex_limit      = 0;
        exact.face_limit        = 0;
        exact.cover             = hull_cover_none;
        exact.measure_error     = false;
        const qh_build   b      = quickhull( points, n, exact, scratch );
        const hull_form &h      = b.form;
        if( h.dimension != 3 ) {
          return r;
        }
        const hull_plane      *planes = hull_form_planes( h, scratch );
        const hull_crop_budget most   = hull_choose_crop_budget( h.face_count, options );
        const hull_axes        axes   = hull_principal_axes( h );
        const hull_axis_box    box    = hull_box_on_axes( h, axes );
        const hull_crop_room   room   = hull_make_crop_room( most.faces, scratch );
        const cut_faces        start  = hull_crop_box( room, axes.axis, box.middle, box.half );
        // Below `flat` a plane no longer cuts: the tolerance, as for the lean build, and rounding.
        const fp64 within = options.tolerance * hull_half_diagonal( h.x, h.y, h.z, h.vertex_count );
        const fp64 on     = 1e-12 * box.longest;
        const fp64 flat   = within > on ? within : on;

        const hull_cropped c =
          hull_crop_by_planes( room, start, planes, h.face_count, most, flat, on, scratch );
        for( uint32 k = 0; k < c.shape.point_count; ++k ) {
          room.points[k] = h.centroid + room.points[k];
        }
        r.points       = room.points;
        r.count        = c.shape.point_count;
        r.build_points = b.build_points;
        r.exact        = h;
        r.budget_reached =
          c.full || ( options.face_limit != 0 && c.shape.face_count >= most.faces );
        return r;
      }

      // The covering hull's points (hull_cover), in scratch.
      inline hull_cover_points hull_cover(
        const vec3 *points, usize n, const quickhull_options &options, mem::arena_ref scratch
      ) {
        hull_cover_points r;
        if( !hull_covers( options ) || n == 0 || n > 0xffffffffu ) {
          return r;
        }
        return hull_crop( points, n, options, scratch );
      }

      // What a build runs on: the caller's points and options, or a covering hull's points and
      // the options for their exact hull. The cover is in scratch.
      struct hull_build_input {
        const vec3       *points;
        usize             count;
        quickhull_options options;
        hull_cover_points cover; // count 0 when there is none
      };

      inline hull_build_input hull_choose_input(
        const vec3 *points, usize n, const quickhull_options &options, mem::arena_ref scratch
      ) {
        const usize             mark  = scratch.pos();
        const hull_cover_points cover = hull_cover( points, n, options, scratch );
        if( cover.count == 0 ) {
          scratch.pop( scratch.pos() - mark );
          return { points, n, options, cover };
        }
        return { cover.points, cover.count, hull_cover_build_options( options ), cover };
      }

      // The parts of the report that a cover changes. The overshoot is how far its points stand
      // outside the input's exact hull.
      inline void hull_cover_report(
        hull_build_report &r, const hull_cover_points &cover, bool measure, mem::arena_ref scratch
      ) {
        if( cover.count == 0 ) {
          return;
        }
        r.build_points   = cover.build_points;
        r.budget_reached = cover.budget_reached;
        if( measure ) {
          r.overshoot = hull_error_form( cover.exact, cover.points, cover.count, scratch );
        }
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
