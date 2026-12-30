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

      inline bool hull_can_be_cut( const hull_data &h ) {
        return h.dimension == 3 && h.face_edges != nullptr && h.vertex_neighbours != nullptr;
      }

      // How close to a plane a corner counts as on it: wider than fp32's rounding, for the pieces
      // that are converted to float hulls. Much wider makes pieces bulge, and much narrower gives
      // slivers that the support climb goes wrong on (explorations/hull_cut).
      inline fp64 hull_cut_width( const hull_data &h ) {
        fp64 size = h.mean_width;
        if( !( size > 0 ) ) { // a hull filled by hand
          for( uint32 v = 0; v < h.vertex_count; ++v ) {
            const fp64 l = 2 * len( vec3( h.x[v], h.y[v], h.z[v] ) );
            size         = l > size ? l : size;
          }
        }
        return 1e-6 * size;
      }

      // For each neighbour slot k of a vertex v, the edge v -> vertex_neighbours[k]: the slot of
      // the edge after it on its face, and that face.
      struct hull_edge_slots {
        const uint32 *next;
        const uint32 *face;
      };

      inline hull_edge_slots hull_slots( const hull_data &h, mem::arena_ref scratch ) {
        const uint32 *vf = h.vertex_first, *vn = h.vertex_neighbours;
        uint32       *next = scratch.push_array<uint32>( vf[h.vertex_count] );
        uint32       *face = scratch.push_array<uint32>( vf[h.vertex_count] );
        for( uint32 v = 0; v < h.vertex_count; ++v ) {
          for( uint32 k = vf[v]; k < vf[v + 1]; ++k ) {
            // at the edge's other end w, the neighbour after v
            const uint32 w = vn[k], b = vf[w], e = vf[w + 1];
            next[k] = k;
            for( uint32 j = b; j < e; ++j ) {
              if( vn[j] == v ) {
                next[k] = j + 1 < e ? j + 1 : b;
                break;
              }
            }
          }
        }
        for( uint32 f = 0; f < h.face_count; ++f ) {
          uint32 k = vf[h.face_edges[2 * f]];
          while( vn[k] != h.face_edges[2 * f + 1] ) {
            ++k;
          }
          uint32 j = k;
          do {
            face[j] = f;
            j       = next[j];
          } while( j != k );
        }
        return { next, face };
      }

      // For each face, the first of the faces that a split face is stored in, itself when it
      // isn't split. A piece's last corner and its first are the chord to the piece it was split
      // from (hull_data::piece_first), which comes before it.
      inline void hull_whole_faces( const hull_data &h, const hull_edge_slots &s, uint32 *whole ) {
        const uint32 *vf    = h.vertex_first;
        const uint32  split = h.piece_first != 0 ? h.piece_first : h.face_count;
        for( uint32 f = 0; f < split; ++f ) {
          whole[f] = f;
        }
        for( uint32 f = split; f < h.face_count; ++f ) {
          const uint32 v = h.face_edges[2 * f];
          uint32       k = vf[v];
          while( h.vertex_neighbours[k] != h.face_edges[2 * f + 1] ) {
            ++k;
          }
          whole[f] = whole[s.face[k > vf[v] ? k - 1 : vf[v + 1] - 1]];
        }
      }

      // The hull's faces, with the pieces of split faces put together again: the walk round a face
      // passes a chord by turning on to the next edge round the vertex.
      inline cut_faces hull_open( const hull_data &h, mem::arena_ref scratch ) {
        const uint32          nv = h.vertex_count, slots = h.vertex_first[nv];
        const uint32         *vf     = h.vertex_first;
        const hull_edge_slots s      = hull_slots( h, scratch );
        uint32               *whole  = scratch.push_array<uint32>( h.face_count );
        vec3                 *points = scratch.push_array<vec3>( nv );
        uint32               *owner  = scratch.push_array<uint32>( slots );
        bool                 *passed = scratch.push_array_zeroed<bool>( slots );
        bool                 *chord  = scratch.push_array_zeroed<bool>( slots );
        hull_whole_faces( h, s, whole );
        for( uint32 v = 0; v < nv; ++v ) {
          points[v] = vec3( h.x[v], h.y[v], h.z[v] );
          for( uint32 k = vf[v]; k < vf[v + 1]; ++k ) {
            owner[k] = v;
          }
        }
        if( h.piece_first != 0 ) {
          for( uint32 k = 0; k < slots; ++k ) {
            // the same edge the other way is the slot before next[k]
            const uint32 w    = h.vertex_neighbours[k];
            const uint32 back = s.next[k] > vf[w] ? s.next[k] - 1 : vf[w + 1] - 1;
            chord[k]          = whole[s.face[k]] == whole[s.face[back]];
          }
        }
        uint32 *first   = scratch.push_array<uint32>( h.face_count + 1 );
        uint32 *corners = scratch.push_array<uint32>( slots );
        vec3   *normals = scratch.push_array<vec3>( h.face_count );
        uint32 *source  = scratch.push_array<uint32>( h.face_count );
        uint32  nf = 0, nc = 0;
        first[0] = 0;
        for( uint32 k = 0; k < slots; ++k ) {
          if( chord[k] || passed[k] ) {
            continue;
          }
          for( uint32 j = k; !passed[j]; ) {
            corners[nc++] = owner[j];
            passed[j]     = true;
            j             = s.next[j];
            while( chord[j] ) {
              j = j + 1 < vf[owner[j] + 1] ? j + 1 : vf[owner[j]];
            }
          }
          source[nf]  = whole[s.face[k]];
          normals[nf] = h.normals[source[nf]];
          first[++nf] = nc;
        }
        return { points, first, corners, normals, source, nv, nf };
      }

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

      // Whether there is a piece, no thinner than wanted straight in from each new face (those
      // with a source from `made` on).
      inline bool hull_cut_left( const cut_faces &c, uint32 made, fp64 thinnest ) {
        if( c.face_count == 0 ) {
          return false;
        }
        if( !( thinnest > 0 ) ) {
          return true;
        }
        for( uint32 f = 0; f < c.face_count; ++f ) {
          if( c.source[f] < made ) {
            continue;
          }
          const vec3 n     = c.normals[f];
          const fp64 top   = dot( n, c.points[c.corners[c.first[f]]] );
          fp64       depth = 0;
          for( uint32 k = 0; k < c.first[c.face_count]; ++k ) {
            const fp64 t = top - dot( n, c.points[c.corners[k]] );
            depth        = t > depth ? t : depth;
          }
          if( depth < thinnest ) {
            return false;
          }
        }
        return true;
      }

      // The finished piece, by the builders' own last steps. A corner that only two faces meet in,
      // which cutting along a corner can leave on an edge, is left out.
      inline hull_piece hull_close(
        const cut_faces &c, bool face_sources, mem::arena_ref out, mem::arena_ref scratch
      ) {
        const uint32 total = c.first[c.face_count];
        uint32      *meet  = scratch.push_array_zeroed<uint32>( c.point_count );
        for( uint32 k = 0; k < total; ++k ) {
          ++meet[c.corners[k]];
        }
        qh_polys polys( scratch, c.face_count, total );
        for( uint32 f = 0; f < c.face_count; ++f ) {
          for( uint32 k = c.first[f]; k < c.first[f + 1]; ++k ) {
            if( meet[c.corners[k]] > 2 ) {
              polys.verts.push( c.corners[k] );
            }
          }
          polys.close( c.normals[f] );
        }
        const qh_mass   m = qh_mass_of( c.points, polys );
        const hull_form h =
          qh_form( c.points, c.point_count, polys, nullptr, 0, 3, m.volume, m.centroid, scratch );
        const hull_data *hull   = hull_form_lean( h, out, scratch );
        uint32          *source = nullptr;
        if( face_sources ) {
          // The hull's first faces are the ones given, in their order; the rest are split off.
          source = out.push_array<uint32>( hull->face_count );
          hull_whole_faces( *hull, hull_slots( *hull, scratch ), source );
          for( uint32 f = 0; f < hull->face_count; ++f ) {
            source[f] = c.source[source[f]];
          }
        }
        return { { hull, m.centroid }, source };
      }

    } // namespace helpers
  } // namespace geometric
} // namespace styx
