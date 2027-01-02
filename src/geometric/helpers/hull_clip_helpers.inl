#pragma once

#include "hull_helpers.inl"

namespace styx {
  namespace geometric {
    namespace helpers {

      // A hull while it is cut (hull_cut.h): whole faces over a list of points. hull_open makes it
      // from a hull, hull_cut_faces cuts it by a plane, and hull_close makes the finished piece.
      // It is in scratch, and each step reads the one before.
      struct cut_faces {
        const vec3   *points;
        const uint32 *first;       // face_count + 1: face f's corners are
        const uint32 *corners;     // corners[first[f] .. first[f + 1]), point indices
        const vec3   *normals;     // face_count
        const uint32 *source;      // face_count: as hull_piece::face_source
        uint32        point_count; // some may be in no face
        uint32        face_count;  // 0: nothing left
      };

      // A corner made on an edge, listed by the edge's kept end.
      struct cut_crossing {
        uint32 gone;
        uint32 point;
        uint32 next;
      };

      // Which side of a plane a hull's points are on.
      struct cut_sides {
        fp64  *s;            // per point: how far above the plane, 0 when on it
        uint32 above, below; // points
        fp64   high, low;    // the furthest above and below, 0 without any
      };

      inline cut_sides hull_cut_sides(
        const cut_faces &in, const hull_plane &plane, fp64 on, mem::arena_ref scratch
      ) {
        cut_sides r = { scratch.push_array<fp64>( in.point_count ), 0, 0, 0, 0 };
        for( uint32 v = 0; v < in.point_count; ++v ) {
          const fp64 t = dot( plane.normal, in.points[v] ) - plane.offset;
          const fp64 s = fabs( t ) <= on ? 0 : t;
          r.s[v]       = s;
          r.above += s > 0 ? 1 : 0;
          r.below += s < 0 ? 1 : 0;
          r.high = s > r.high ? s : r.high;
          r.low  = s < r.low ? s : r.low;
        }
        return r;
      }

      // The part below a plane while it is made. The points that stay come first, then those made
      // on the crossed edges.
      struct cut_work {
        vec3         *points;
        uint32       *first;
        uint32       *corners;
        vec3         *normals;
        uint32       *source;
        uint32       *to;   // per old point: its new number, or qh_none above the plane
        uint32       *head; // per old point: the last crossing on its edges, or qh_none
        cut_crossing *cuts;
        uint32        point_count, cut_count, face_count, corner_count;
      };

      // With the points that are on the plane or below it.
      inline cut_work hull_cut_begin(
        const cut_faces &in, const cut_sides &sides, mem::arena_ref scratch
      ) {
        const uint32 nv = in.point_count, old = in.first[in.face_count];
        cut_work     w;
        w.points       = scratch.push_array<vec3>( nv + old / 2 );
        w.first        = scratch.push_array<uint32>( in.face_count + 2 );
        w.corners      = scratch.push_array<uint32>( 2 * old + in.face_count );
        w.normals      = scratch.push_array<vec3>( in.face_count + 1 );
        w.source       = scratch.push_array<uint32>( in.face_count + 1 );
        w.to           = scratch.push_array<uint32>( nv );
        w.head         = scratch.push_array<uint32>( nv );
        w.cuts         = scratch.push_array<cut_crossing>( old / 2 );
        w.point_count  = 0;
        w.cut_count    = 0;
        w.face_count   = 0;
        w.corner_count = 0;
        w.first[0]     = 0;
        for( uint32 v = 0; v < nv; ++v ) {
          w.head[v] = qh_none;
          w.to[v]   = qh_none;
          if( sides.s[v] <= 0 ) {
            w.to[v]                   = w.point_count;
            w.points[w.point_count++] = in.points[v];
          }
        }
        return w;
      }

      // The point where the edge between u and v crosses the plane, made when the first of its two
      // faces asks for it.
      inline uint32 hull_cut_edge(
        cut_work &w, const vec3 *points, const fp64 *s, uint32 u, uint32 v
      ) {
        const uint32 kept = s[u] < 0 ? u : v, gone = s[u] < 0 ? v : u;
        for( uint32 c = w.head[kept]; c != qh_none; c = w.cuts[c].next ) {
          if( w.cuts[c].gone == gone ) {
            return w.cuts[c].point;
          }
        }
        const uint32 a = u < v ? u : v, b = u < v ? v : u;
        const uint32 p      = w.point_count++;
        w.cuts[w.cut_count] = cut_crossing{ gone, p, w.head[kept] };
        w.head[kept]        = w.cut_count++;
        w.points[p]         = points[a] + ( points[b] - points[a] ) * ( s[a] / ( s[a] - s[b] ) );
        return p;
      }

      // Adds what is left of face f, if it has a corner below the plane.
      STYX_FORCE_INLINE void hull_cut_face(
        cut_work &w, const cut_faces &in, const fp64 *s, uint32 f
      ) {
        const uint32 b = in.first[f], e = in.first[f + 1];
        uint32       under = 0, over = 0;
        for( uint32 k = b; k < e; ++k ) {
          under += s[in.corners[k]] < 0 ? 1 : 0;
          over += s[in.corners[k]] > 0 ? 1 : 0;
        }
        if( under == 0 ) {
          return;
        }
        uint32 nc = w.corner_count;
        uint32 u  = in.corners[e - 1];
        for( uint32 k = b; k < e; ++k ) {
          const uint32 v = in.corners[k];
          if( over != 0 && s[u] * s[v] < 0 ) {
            w.corners[nc++] = hull_cut_edge( w, in.points, s, u, v );
          }
          if( s[v] <= 0 ) {
            w.corners[nc++] = w.to[v];
          }
          u = v;
        }
        w.corner_count          = nc;
        w.normals[w.face_count] = in.normals[f];
        w.source[w.face_count]  = in.source[f];
        w.first[++w.face_count] = nc;
      }

      // Per new point: whether it is on the plane.
      inline const bool *hull_cut_on_plane(
        const cut_work &w, const cut_faces &in, const fp64 *s, mem::arena_ref scratch
      ) {
        bool *r = scratch.push_array_zeroed<bool>( w.point_count );
        for( uint32 v = 0; v < in.point_count; ++v ) {
          if( s[v] == 0 ) {
            r[w.to[v]] = true;
          }
        }
        for( uint32 p = w.point_count - w.cut_count; p < w.point_count; ++p ) {
          r[p] = true; // made on an edge
        }
        return r;
      }

      // The rim: the edges along the plane that only one kept face has. The new face has them the
      // other way round.
      struct cut_rim {
        uint32 *after; // per new point: the rim's next, or qh_none
        uint32  count;
        bool    single; // no point has two
      };

      inline cut_rim hull_cut_rim(
        const cut_work &w, const bool *on_plane, mem::arena_ref scratch
      ) {
        cut_rim r = { scratch.push_array<uint32>( w.point_count ), 0, true };
        for( uint32 p = 0; p < w.point_count; ++p ) {
          r.after[p] = qh_none;
        }
        for( uint32 f = 0; f < w.face_count; ++f ) {
          const uint32 e = w.first[f + 1];
          uint32       u = w.corners[e - 1];
          for( uint32 k = w.first[f]; k < e; ++k ) {
            const uint32 v = w.corners[k];
            if( on_plane[u] && on_plane[v] ) {
              if( r.after[v] == u ) {
                r.after[v] = qh_none;
                --r.count;
              } else if( r.after[u] != qh_none ) {
                r.single = false;
              } else {
                r.after[u] = v;
                ++r.count;
              }
            }
            u = v;
          }
        }
        return r;
      }

      // Adds the new face along the rim. False, and no face, when the rim isn't one closed loop of
      // three edges or more.
      inline bool hull_cut_close(
        cut_work &w, const cut_rim &rim, const vec3 &normal, uint32 made
      ) {
        if( !rim.single || rim.count < 3 ) {
          return false;
        }
        uint32 start = 0;
        while( rim.after[start] == qh_none ) {
          ++start;
        }
        const uint32 end = w.corner_count + rim.count;
        uint32       at = start, got = 0;
        do {
          ++got;
          w.corners[end - got] = at;
          at                   = rim.after[at];
        } while( at != qh_none && at != start && got < rim.count );
        if( at != start || got != rim.count ) {
          return false;
        }
        w.corner_count          = end;
        w.normals[w.face_count] = normal;
        w.source[w.face_count]  = made;
        w.first[++w.face_count] = end;
        return true;
      }

      // The part below the plane. A point within `on` of the plane counts as on it and stays
      // where it is: no piece then gets an edge much shorter than that, and both sides of a plane
      // share the point. A new corner is worked out from its edge's ends in the same order for both
      // sides, so the two pieces' corners are the same to the bit. `made`: the new face's source.
      //
      // A plane that grazes an edge can cut off so little that the new face has under three
      // corners, or that rounding leaves its rim open. The cut is then left out: the side with the
      // deepest corner is the whole hull, and the other side is nothing.
      inline cut_faces hull_cut_faces(
        const cut_faces &in, const hull_plane &plane, fp64 on, uint32 made, mem::arena_ref scratch
      ) {
        cut_faces nothing  = in;
        nothing.face_count = 0;

        const cut_sides sides = hull_cut_sides( in, plane, on, scratch );
        if( sides.above == 0 ) {
          return in;
        }
        if( sides.below == 0 ) {
          return nothing;
        }
        cut_work w = hull_cut_begin( in, sides, scratch );
        for( uint32 f = 0; f < in.face_count; ++f ) {
          hull_cut_face( w, in, sides.s, f );
        }
        const bool   *on_plane = hull_cut_on_plane( w, in, sides.s, scratch );
        const cut_rim rim      = hull_cut_rim( w, on_plane, scratch );
        if( !hull_cut_close( w, rim, plane.normal, made ) ) {
          return -sides.low >= sides.high ? in : nothing;
        }
        return { w.points, w.first, w.corners, w.normals, w.source, w.point_count, w.face_count };
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
