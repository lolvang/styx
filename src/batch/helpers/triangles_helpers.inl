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
        const vec3 *points, const uint32 *edges, usize stride, uint32 c, usize n, vec3 *normals,
        fp64 *offsets
      ) {
        const lanes3 pc = spread( points[c] );
        for( usize i = 0; i < n; i += lanes::width ) {
          const uint32 *e = edges + i * stride;
          lanes3        a, b;
          lanes::gather_aos_full( points, e, stride, a.x, a.y, a.z );
          lanes::gather_aos_full( points, e + 1, stride, b.x, b.y, b.z );
          const lanes3      normal = cross_lanes( sub_lanes( b, a ), sub_lanes( pc, a ) );
          const lanes::reg  l      = lanes::sqrt( dot_lanes( normal, normal ) );
          const lanes::mask some   = lanes::gt( l, lanes::zero() );
          const lanes3      unit =
            { lanes::select( some, lanes::div( normal.x, l ), lanes::zero() ),
              lanes::select( some, lanes::div( normal.y, l ), lanes::zero() ),
              lanes::select( some, lanes::div( normal.z, l ), lanes::zero() ) };
          const lanes::reg o = dot_lanes( unit, a );
          lanes::store_aos( normals + i, lanes::width, unit.x, unit.y, unit.z );
          lanes::store( offsets + i, lanes::width, o );
        }
      }
    } // namespace helpers
  } // namespace batch
} // namespace styx
