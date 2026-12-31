#pragma once

// The hull readers of shape_helpers.inl on a float hull (hull_dataf): overloads in a file of
// their own rather than templates, so that each storage can compute its own way. Each widens
// the values it reads to fp64 and computes as the double one, or finds candidates in fp32 and
// decides them in fp64 (the scans: batch::furthest_along with a bound), so every answer is the
// double hull's on the widened values, except that the support climbs from its own size
// (hull_climb_verticesf) and may then pick another of tied vertices.

#include "hooks.inl"
#include "shape_helpers.inl"

namespace styx {
  namespace geometric {
    namespace helpers {
      inline vec3 polygon_normal( const polygon_hullf &h, uint32 f ) {
        return vec3( h.nx[f], h.ny[f], h.nz[f] );
      }

      inline uint32 hull_scan( const hull_dataf &h, const vec3 &d ) {
        if( STYX_HOOK_FP32_SCAN() ) {
          return batch::furthest_along_in_fp32( h.x, h.y, h.z, h.padded_count, d, h.bound );
        }
        return batch::furthest_along( h.x, h.y, h.z, h.padded_count, d, h.bound );
      }

      inline fp64 hull_dot( const hull_dataf &h, uint32 v, const vec3 &d ) {
        return fp64( h.x[v] ) * d.x + fp64( h.y[v] ) * d.y + fp64( h.z[v] ) * d.z;
      }

      // As hull_data's (shape_helpers.inl), the corners across included.
      inline uint32 hull_climb( const hull_dataf &h, uint32 v, const vec3 &d ) {
        fp64 best = hull_dot( h, v, d );
        for( ;; ) {
          uint32 to = v;
          // clang and MSVC compile the update as a conditional move and a running maximum. In
          // contact queries, where each support waits on the last, that beats a branch on curved
          // hulls by 5 to 15 percent; a branch only won where the same directions repeat
          // (explorations/hull_climb, 2026-12-19).
          for( uint32 k = h.vertex_first[v]; k < h.vertex_first[v + 1]; ++k ) {
            const uint32 u = h.vertex_neighbours[k];
            const fp64   x = hull_dot( h, u, d );
            if( x > best ) {
              best = x;
              to   = u;
            }
          }
          if( to == v && h.vertex_across != nullptr ) {
            for( uint32 k = h.vertex_first[v]; k < h.vertex_first[v + 1]; ++k ) {
              const uint32 c = h.vertex_across[k];
              const fp64   x = hull_dot( h, c, d );
              if( x > best ) {
                best = x;
                to   = c;
              }
            }
          }
          if( to == v ) {
            return v;
          }
          v = to;
        }
      }

      inline bool hull_has_faces( const hull_dataf &h ) {
        return h.face_count > 0 && h.face_edges != nullptr && h.vertex_neighbours != nullptr;
      }

      inline uint32 hull_after( const hull_dataf &h, uint32 v, uint32 u ) {
        const uint32 b = h.vertex_first[v], e = h.vertex_first[v + 1];
        for( uint32 k = b; k < e; ++k ) {
          if( h.vertex_neighbours[k] == u ) {
            return h.vertex_neighbours[k + 1 < e ? k + 1 : b];
          }
        }
        return u;
      }

      inline uint32 hull_before( const hull_dataf &h, uint32 v, uint32 u ) {
        const uint32 b = h.vertex_first[v], e = h.vertex_first[v + 1];
        for( uint32 k = b; k < e; ++k ) {
          if( h.vertex_neighbours[k] == u ) {
            return h.vertex_neighbours[k > b ? k - 1 : e - 1];
          }
        }
        return u;
      }

      inline uint32 hull_face( const hull_dataf &h, uint32 f, uint32 *ids ) {
        uint32       u     = h.face_edges[2 * f];
        uint32       v     = h.face_edges[2 * f + 1];
        const uint32 start = u;
        uint32       n     = 0;
        ids[n++]           = u;
        while( v != start && n < h.vertex_count ) {
          ids[n++]          = v;
          const uint32 next = hull_after( h, v, u );
          u                 = v;
          v                 = next;
        }
        return n;
      }

      inline uint32 hull_face_corners( const hull_dataf &h ) {
        return h.dimension == 3 ? h.vertex_first[h.vertex_count] : h.face_count * h.vertex_count;
      }

      inline bool hull_climbs( const hull_dataf &h ) {
        return h.dimension == 3 && h.vertex_count >= hull_climb_verticesf &&
               h.vertex_neighbours != nullptr;
      }

      inline hull_support_res hull_support_from( const hull_dataf &h, const vec3 &d, uint32 warm ) {
        uint32 v;
        if( !hull_climbs( h ) ) {
          v = hull_scan( h, d );
        } else {
          uint32 start = h.starts[hull_start_cell( d )];
          if( warm < h.vertex_count && hull_dot( h, warm, d ) > hull_dot( h, start, d ) ) {
            start = warm;
          }
          v = hull_climb( h, start, d );
        }
        return { vec3( h.x[v], h.y[v], h.z[v] ), v };
      }

      inline vec3 hull_support( const hull_dataf &h, const vec3 &d ) {
        return hull_support_from( h, d, hull_no_warm ).point;
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
