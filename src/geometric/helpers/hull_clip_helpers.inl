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
        const vec3   n     = plane.normal;
        const uint32 nv    = in.point_count;
        fp64        *s     = scratch.push_array<fp64>( nv );
        uint32       above = 0, below = 0;
        fp64         high = 0, low = 0;
        for( uint32 v = 0; v < nv; ++v ) {
          const fp64 t = dot( n, in.points[v] ) - plane.offset;
          s[v]         = fabs( t ) <= on ? 0 : t;
          above += s[v] > 0 ? 1 : 0;
          below += s[v] < 0 ? 1 : 0;
          high = s[v] > high ? s[v] : high;
          low  = s[v] < low ? s[v] : low;
        }
        cut_faces r = in;
        if( above == 0 ) {
          return r;
        }
        r.face_count = 0;
        if( below == 0 ) {
          return r;
        }
        const uint32  old = in.first[in.face_count], room = nv + old / 2;
        vec3         *points  = scratch.push_array<vec3>( room );
        uint32       *first   = scratch.push_array<uint32>( in.face_count + 2 );
        uint32       *corners = scratch.push_array<uint32>( 2 * old + in.face_count );
        vec3         *normals = scratch.push_array<vec3>( in.face_count + 1 );
        uint32       *source  = scratch.push_array<uint32>( in.face_count + 1 );
        uint32       *to      = scratch.push_array<uint32>( nv );
        uint32       *head    = scratch.push_array<uint32>( nv );
        cut_crossing *cuts    = scratch.push_array<cut_crossing>( old / 2 );
        uint32       *after = scratch.push_array<uint32>( room ); // the rim, on the plane's points
        uint32        np = 0, nx = 0, nf = 0, nc = 0;
        for( uint32 v = 0; v < nv; ++v ) {
          head[v] = qh_none;
          to[v]   = qh_none;
          if( s[v] <= 0 ) {
            to[v]        = np;
            after[np]    = qh_none;
            points[np++] = in.points[v];
          }
        }
        const uint32 kept = np;
        first[0]          = 0;
        for( uint32 f = 0; f < in.face_count; ++f ) {
          const uint32 b = in.first[f], e = in.first[f + 1];
          uint32       under = 0, over = 0;
          for( uint32 k = b; k < e; ++k ) {
            under += s[in.corners[k]] < 0 ? 1 : 0;
            over += s[in.corners[k]] > 0 ? 1 : 0;
          }
          if( under == 0 ) {
            continue;
          }
          uint32 u = in.corners[e - 1];
          for( uint32 k = b; k < e; ++k ) {
            const uint32 v = in.corners[k];
            if( over != 0 && s[u] * s[v] < 0 ) {
              const uint32 a = s[u] < 0 ? u : v, g = s[u] < 0 ? v : u;
              uint32       c = head[a];
              while( c != qh_none && cuts[c].gone != g ) {
                c = cuts[c].next;
              }
              if( c == qh_none ) {
                const uint32 lo = u < v ? u : v, hi = u < v ? v : u;
                c         = nx++;
                cuts[c]   = cut_crossing{ g, np, head[a] };
                head[a]   = c;
                after[np] = qh_none;
                points[np++] =
                  in.points[lo] + ( in.points[hi] - in.points[lo] ) * ( s[lo] / ( s[lo] - s[hi] ) );
              }
              corners[nc++] = cuts[c].point;
            }
            if( s[v] <= 0 ) {
              corners[nc++] = to[v];
            }
            u = v;
          }
          normals[nf] = in.normals[f];
          source[nf]  = in.source[f];
          first[++nf] = nc;
        }
        bool *on_plane = scratch.push_array_zeroed<bool>( np );
        for( uint32 v = 0; v < nv; ++v ) {
          if( s[v] == 0 ) {
            on_plane[to[v]] = true;
          }
        }
        for( uint32 p = kept; p < np; ++p ) {
          on_plane[p] = true;
        }
        // The rim: the edges along the plane that only one kept face has. The new face has them the
        // other way round.
        uint32 rim = 0, start = qh_none;
        bool   closed = true;
        for( uint32 f = 0; f < nf; ++f ) {
          const uint32 e = first[f + 1];
          uint32       u = corners[e - 1];
          for( uint32 k = first[f]; k < e; ++k ) {
            const uint32 v = corners[k];
            if( on_plane[u] && on_plane[v] ) {
              if( after[v] == u ) {
                after[v] = qh_none;
                --rim;
              } else if( after[u] != qh_none ) {
                closed = false;
              } else {
                after[u] = v;
                ++rim;
              }
            }
            u = v;
          }
        }
        for( uint32 p = 0; p < np && start == qh_none; ++p ) {
          start = after[p] != qh_none ? p : qh_none;
        }
        closed = closed && rim >= 3 && start != qh_none;
        if( closed ) {
          uint32 at = start, got = 0;
          do {
            ++got;
            corners[nc + rim - got] = at;
            at                      = after[at];
          } while( at != qh_none && at != start && got < rim );
          closed = at == start && got == rim;
        }
        if( !closed ) {
          r.face_count = -low >= high ? in.face_count : 0;
          return r;
        }
        nc += rim;
        normals[nf]   = n;
        source[nf]    = made;
        first[++nf]   = nc;
        r.points      = points;
        r.first       = first;
        r.corners     = corners;
        r.normals     = normals;
        r.source      = source;
        r.point_count = np;
        r.face_count  = nf;
        return r;
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
