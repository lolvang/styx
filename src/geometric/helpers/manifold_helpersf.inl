#pragma once

// The manifold's readers of a float hull (hull_dataf, polygon_hullf): overloads of
// manifold_helpers.inl's, in a file of their own so that each storage can compute its own way.
// For now each widens what it reads to fp64 and computes as the double one, so every feature is
// the double hull's on the widened values. Included at the end of manifold_helpers.inl, which
// declares them.

namespace styx {
  namespace geometric {
    namespace helpers {
      inline manifold_feature hull_feature(
        const hull_dataf &h, const shape_core &core, const vec3 &l, mem::arena_ref scratch
      ) {
        manifold_feature f;
        f.normal = vec3( 0, 0, 0 );
        f.ids    = nullptr;
        // The face normals' scan on the float arrays (unit normals: bound 1): the same answer as
        // the double hull's scan on its vec3 normals. The pieces of a split face tie, and the
        // lowest index wins: the face's first piece.
        const uint32 best = batch::furthest_along( h.nx, h.ny, h.nz, h.face_count, l, 1.0f );
        if(
          hull_has_faces( h ) &&
          ( h.dimension == 3 ||
            ( h.face_count > 0 &&
              dot( vec3( h.nx[best], h.ny[best], h.nz[best] ), l ) >= feature_cos ) )
        ) {
          f.face      = best;
          uint32 *ids = scratch.push_array<uint32>( h.vertex_count );
          if( temp_feature_facef != nullptr ) {
            const temp_feature_face_res r = temp_feature_facef( h, best, ids );
            f.count                       = r.count;
            f.normal                      = r.normal;
          } else {
            f.count  = hull_face( h, best, ids );
            f.normal = vec3( h.nx[best], h.ny[best], h.nz[best] );
          }
          scratch.pop( ( h.vertex_count - f.count ) * sizeof( uint32 ) );
          f.ids    = ids;
          f.points = scratch.push_array<vec3>( f.count );
          for( uint32 k = 0; k < f.count; ++k ) {
            const uint32 v = ids[k];
            f.points[k]    = vec3( h.x[v], h.y[v], h.z[v] );
          }
        } else {
          f.count     = 1;
          f.points    = scratch.push_array<vec3>( 1 );
          f.points[0] = core_support( core, l );
        }
        return f;
      }

      inline manifold_feature hull_feature(
        const polygon_hullf &h, const shape_core &core, const vec3 &l, mem::arena_ref scratch
      ) {
        manifold_feature f;
        f.normal = vec3( 0, 0, 0 );
        f.ids    = nullptr;
        const uint32 best =
          h.face_count > 0 ?
            batch::furthest_along( h.nx, h.ny, h.nz, h.face_padded_count, l, 1.0f ) :
            0;
        if(
          h.face_count > 0 &&
          ( h.dimension == 3 || dot( polygon_normal( h, best ), l ) >= feature_cos )
        ) {
          const uint32 b = h.face_first[best];
          f.face         = best;
          f.count        = h.face_first[best + 1] - b;
          f.normal       = polygon_normal( h, best );
          f.points       = scratch.push_array<vec3>( f.count );
          for( uint32 k = 0; k < f.count; ++k ) {
            const uint32 v = h.face_vertices[b + k];
            f.points[k]    = vec3( h.x[v], h.y[v], h.z[v] );
          }
        } else {
          f.count     = 1;
          f.points    = scratch.push_array<vec3>( 1 );
          f.points[0] = core_support( core, l );
        }
        return f;
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
