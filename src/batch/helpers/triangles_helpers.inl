#pragma once

// Operations on many triangles (namespace styx::batch::helpers, not part of the API), written
// once over the level's lanes.

namespace styx {
  namespace batch {
    namespace helpers {

      // lanes::width triangles at a time, each step the per-value code's: the edges B - A and
      // C - A; their cross product as fmsub( u.y, v.z, u.z v.y ) and so on; its length as the
      // square root of fmadd( n.x, n.x, n.y n.y ) + n.z n.z; the division; the offset as
      // fmadd( m.x, A.x, m.y A.y ) + m.z A.z. A triangle without area gets the zero normal.
      STYX_FORCE_INLINE void fan_planes(
        const vec3 *points, const uint32 *edges, std::size_t stride, uint32 c, std::size_t n,
        vec3 *normals, fp64 *offsets
      ) {
        const lanes::reg cx = lanes::set1( points[c].x ), cy = lanes::set1( points[c].y ),
                         cz = lanes::set1( points[c].z );
        for( std::size_t i = 0; i < n; i += lanes::width ) {
          const uint32 *e = edges + i * stride;
          lanes::reg    ax, ay, az, bx, by, bz;
          lanes::gather_aos_full( points, e, stride, ax, ay, az );
          lanes::gather_aos_full( points, e + 1, stride, bx, by, bz );
          const lanes::reg ux = lanes::sub( bx, ax ), uy = lanes::sub( by, ay ),
                           uz = lanes::sub( bz, az );
          const lanes::reg vx = lanes::sub( cx, ax ), vy = lanes::sub( cy, ay ),
                           vz = lanes::sub( cz, az );
          const lanes::reg nx = lanes::fmsub( uy, vz, lanes::mul( uz, vy ) );
          const lanes::reg ny = lanes::fmsub( uz, vx, lanes::mul( ux, vz ) );
          const lanes::reg nz = lanes::fmsub( ux, vy, lanes::mul( uy, vx ) );
          const lanes::reg l  = lanes::sqrt(
            lanes::add( lanes::fmadd( nx, nx, lanes::mul( ny, ny ) ), lanes::mul( nz, nz ) )
          );
          const lanes::mask some = lanes::gt( l, lanes::zero() );
          const lanes::reg  mx   = lanes::select( some, lanes::div( nx, l ), lanes::zero() );
          const lanes::reg  my   = lanes::select( some, lanes::div( ny, l ), lanes::zero() );
          const lanes::reg  mz   = lanes::select( some, lanes::div( nz, l ), lanes::zero() );
          const lanes::reg  o =
            lanes::add( lanes::fmadd( mx, ax, lanes::mul( my, ay ) ), lanes::mul( mz, az ) );
          lanes::store_aos( normals + i, lanes::width, mx, my, mz );
          lanes::store( offsets + i, lanes::width, o );
        }
      }
    } // namespace helpers
  } // namespace batch
} // namespace styx
