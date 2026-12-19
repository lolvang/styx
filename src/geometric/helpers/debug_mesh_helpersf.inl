#pragma once

// The debug meshes of unrounded float hulls (hull_dataf, polygon_hullf): overloads of
// debug_mesh_helpers.inl's, in a file of their own so that each storage can compute its own way.
// The vertices and normals are widened and then rounded to the mesh's floats, so the mesh is the
// double hull's on the widened values.

#include "debug_mesh_helpers.inl"

namespace styx {
  namespace geometric {
    namespace helpers {
      inline debug_mesh dm_hull_faces( const hull_dataf &h, mem::arena_ref out ) {
        uint32  nv  = hull_face_corners( h );
        uint32  nt  = nv - 2 * h.face_count;
        vec3f  *pos = out.push_array<vec3f>( nv );
        vec3f  *nor = out.push_array<vec3f>( nv );
        uint32 *idx = out.push_array<uint32>( 3 * nt );
        uint32 *ids = out.push_array<uint32>( h.vertex_count );
        uint32  t   = 0;
        uint32  b   = 0;
        for( uint32 f = 0; f < h.face_count; ++f ) {
          uint32 count = hull_face( h, f, ids );
          uint32 e     = b + count;
          for( uint32 k = 0; k < count; ++k ) {
            uint32 v   = ids[k];
            pos[b + k] = dm_float( vec3( h.x[v], h.y[v], h.z[v] ) );
            nor[b + k] = dm_float( vec3( h.nx[f], h.ny[f], h.nz[f] ) );
          }
          for( uint32 k = b + 1; k + 1 < e; ++k ) {
            idx[t++] = b;
            idx[t++] = k;
            idx[t++] = k + 1;
          }
          b = e;
        }
        out.pop( h.vertex_count * sizeof( uint32 ) );
        debug_mesh m;
        m.positions = { pos, nv };
        m.normals   = { nor, nv };
        m.indices   = { idx, std::size_t( t ) };
        return m;
      }

      inline debug_mesh dm_polygon_faces( const polygon_hullf &h, mem::arena_ref out ) {
        const uint32 nv  = h.face_first[h.face_count];
        const uint32 nt  = nv - 2 * h.face_count;
        vec3f       *pos = out.push_array<vec3f>( nv );
        vec3f       *nor = out.push_array<vec3f>( nv );
        uint32      *idx = out.push_array<uint32>( 3 * nt );
        uint32       t   = 0;
        for( uint32 f = 0; f < h.face_count; ++f ) {
          const uint32 b = h.face_first[f], e = h.face_first[f + 1];
          for( uint32 k = b; k < e; ++k ) {
            const uint32 v = h.face_vertices[k];
            pos[k]         = dm_float( vec3( h.x[v], h.y[v], h.z[v] ) );
            nor[k]         = dm_float( polygon_normal( h, f ) );
          }
          for( uint32 k = b + 1; k + 1 < e; ++k ) {
            idx[t++] = b;
            idx[t++] = k;
            idx[t++] = k + 1;
          }
        }
        debug_mesh m;
        m.positions = { pos, nv };
        m.normals   = { nor, nv };
        m.indices   = { idx, std::size_t( t ) };
        return m;
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
