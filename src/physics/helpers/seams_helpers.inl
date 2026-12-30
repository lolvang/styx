#pragma once

#include "../../algo/algo.h"
#include "contacts_helpers.inl"

// Internals of seams.inl (namespace styx::physics::helpers, not part of the API).

namespace styx {
  namespace physics {
    namespace helpers {
      constexpr uint32 not_covered = 0xFFFFFFFFu;

      // m: how far along a direction the pieces are looked at. Well below a piece's size.
      constexpr fp64 seam_probe = 2 * linear_slop;

      // A contact as body m has it: the other body, and the normal towards m.
      struct contact_side {
        uint32 other;
        vec3   normal;
      };
      inline contact_side side_of( const contact_set &s, uint32 i, uint32 m ) {
        const contact_key &c = s.keys[i];
        const vec3        &n = s.manifolds[i].normal;
        return c.a == m ? contact_side{ c.b, n } : contact_side{ c.a, -n };
      }

      // Point k of body m's contact i, on the other body's surface.
      inline vec3 point_on_other( const contact_set &s, uint32 i, uint32 m, uint32 k ) {
        const geometric::manifold_point &p = s.manifolds[i].points[k];
        return s.keys[i].a == m ? p.point_b : p.point_a;
      }

      // Which of the points `open` of body m's contact i, with P, are covered by Q, which m touches
      // in contact j, as bits.
      inline uint32 covered_points(
        const world &w, uint32 m, uint32 i, uint32 j, uint32 open, search_boxes &boxes,
        const seam_options &o
      ) {
        const contact_side p = side_of( w.contacts, i, m ), q = side_of( w.contacts, j, m );
        if( p.other == q.other ) {
          return 0; // the seams between one body's parts are seen to as its contacts are found
        }
        const geometric::helpers::seam_sides sides =
          geometric::helpers::sides_of( p.normal, q.normal );
        if( !geometric::helpers::may_cover( sides ) ) {
          return 0;
        }
        const geometric::helpers::seam_limits limits =
          { o.step + linear_slop * 1e-3, o.reach, seam_probe }; // above the rounding
        const vec3                 touch   = point_on_other( w.contacts, j, m, 0 );
        const geometric::shape     sp      = whole_shape( w.bodies[p.other] );
        const geometric::shape     sq      = whole_shape( w.bodies[q.other] );
        const geometric::axis_box &box     = box_at( boxes, q.other, w.bodies[q.other], 0 );
        uint32                     covered = 0;
        for( uint32 k = 0; k < w.contacts.keys[i].count; ++k ) {
          if( ( open >> k & 1u ) == 0 ) {
            continue;
          }
          const vec3 at    = point_on_other( w.contacts, i, m, k );
          const bool under = geometric::helpers::is_covered(
            at, touch, p.normal, q.normal, sides, sp, sq, box, limits
          );
          covered |= under ? 1u << k : 0;
        }
        return covered;
      }

      // Gives contact i another normal towards m; the points on m and their distances stay.
      inline void turn_contact( world &w, uint32 i, uint32 m, const vec3 &to_m ) {
        const contact_key &c       = w.contacts.keys[i];
        contact_manifold  &at      = w.contacts.manifolds[i];
        contact_anchors   &anchors = w.contacts.anchors[i];
        const body        &a = w.bodies[c.a], &b = w.bodies[c.b];
        at.normal        = c.a == m ? to_m : -to_m;
        anchors.normal_b = rotate( at.normal, conj( b.rotation ) );
        for( uint32 k = 0; k < c.count; ++k ) {
          geometric::manifold_point &q = at.points[k];
          if( c.a == m ) {
            q.point_b          = q.point_a - to_m * q.distance;
            anchors.local_b[k] = rotate( q.point_b - b.position, conj( b.rotation ) );
          } else {
            q.point_a          = q.point_b - to_m * q.distance;
            anchors.local_a[k] = rotate( q.point_a - a.position, conj( a.rotation ) );
          }
        }
        set_closing( w.contacts.blows[i], at, c.count, a, b );
      }

      // Per contact, the contact whose body covered its last open point, or not_covered; for the
      // contacts of body m with static ones, listed in `own`.
      inline void find_covers(
        const world &w, uint32 m, col::slice<const uint32> own, search_boxes &boxes,
        const seam_options &o, uint32 *cover
      ) {
        for( usize i = 0; i < own.count; ++i ) {
          const uint32 all  = ( 1u << w.contacts.keys[own[i]].count ) - 1;
          uint32       done = 0;
          for( usize j = 0; j < own.count && cover[own[i]] == not_covered; ++j ) {
            if( j == i ) {
              continue;
            }
            done |= covered_points( w, m, own[i], own[j], all & ~done, boxes, o );
            if( done == all ) {
              cover[own[i]] = own[j];
            }
          }
        }
      }

      // Contacts can cover each other, in a ring of two or more, as when a ball is right over a
      // seam or where four pieces meet. Then the first of the ring is kept, with the normal between
      // all of theirs, so that something still holds the body. `seen` holds 0s for the contacts.
      inline void open_rings(
        world &w, uint32 m, col::slice<const uint32> own, uint32 *cover, uint32 *seen
      ) {
        for( usize i = 0; i < own.count; ++i ) {
          const uint32 walk = uint32( i ) + 1;
          uint32       k    = own[i];
          while( cover[k] != not_covered && seen[k] == 0 ) {
            seen[k] = walk;
            k       = cover[k];
          }
          if( cover[k] == not_covered || seen[k] != walk ) {
            continue; // held by one that stays, or seen to on an earlier walk
          }
          uint32 first = k;
          vec3   sum   = side_of( w.contacts, k, m ).normal;
          for( uint32 j = cover[k]; j != k; j = cover[j] ) {
            first = j < first ? j : first;
            sum   = sum + side_of( w.contacts, j, m ).normal;
          }
          const fp64 l = len( sum );
          if( l > 0.1 ) {
            turn_contact( w, first, m, sum / l );
          }
          cover[first] = not_covered;
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
