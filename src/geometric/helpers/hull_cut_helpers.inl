#pragma once

#include "hull_clip_helpers.inl"

namespace styx {
  namespace geometric {
    namespace helpers {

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
