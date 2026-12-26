#pragma once

// Internals of queries.inl (namespace styx::physics::helpers, not part of the API).

namespace styx {
  namespace physics {
    namespace helpers {
      // What a search from a shape compares the bodies with.
      struct search_shape {
        const geometric::shape *s;
        fp64                    bound, reach;
        axis_box                box;
      };

      inline search_shape searched( const geometric::shape &s, fp64 reach ) {
        return search_shape{ &s, bound_of( s.core ), reach, box_of( s, reach ) };
      }

      inline bool passes( const body &b, uint32 slot, const body_filter &f ) {
        const uint32 kind = is_static( b ) ? body_kinds_static : body_kinds_moving;
        return b.used && ( f.kinds & kind ) != 0 && slot != f.except &&
               ( f.group == 0 || b.group != f.group );
      }

      inline bool spheres_meet( const vec3 &d, fp64 bound_a, fp64 bound_b, fp64 reach ) {
        const fp64 most = bound_a + bound_b + reach;
        return dot( d, d ) <= most * most;
      }

      // Whether the search looks at the body and the bounds let it be within the reach. The
      // spheres come first, as they rule out most.
      inline bool may_reach(
        const search_shape &q, const body &b, uint32 slot, const body_filter &f
      ) {
        return spheres_meet( q.s->position - b.position, q.bound, b.bound, q.reach ) &&
               passes( b, slot, f ) && boxes_meet( q.box, box_of( b, q.reach ) );
      }

      // Adds a slot to a list that is the arena's last block, or empty.
      inline void add_slot( col::slice<uint32> &list, uint32 slot, mem::arena_ref arena ) {
        uint32 *place = arena.push_array<uint32>( 1 );
        *place        = slot;
        list.data     = list.count == 0 ? place : list.data;
        ++list.count;
      }

      // Whether a body at distance d is closer than the closest so far; the bodies come by slot.
      inline bool is_closer( const geometric::distance_res &d, const closest_body &than ) {
        if( than.slot == no_body ) {
          return true;
        }
        if( than.d.status == geometric::gjk_deep || d.status == geometric::gjk_deep ) {
          return than.d.status != geometric::gjk_deep;
        }
        return d.distance < than.d.distance;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
