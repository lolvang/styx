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

      // The distance from a point to a shape, 0 inside, and the shape's nearest point, there the
      // point itself.
      struct surface_point {
        fp64 distance;
        vec3 at;
      };

      inline surface_point nearest_on_box( const vec3 &p, const geometric::shape &s ) {
        const fp64 *half = s.core.params.values;
        const vec3  l    = rotate( p - s.position, conj( s.rotation ) );
        const vec3  c(
          std::fmin( std::fmax( l.x, -half[0] ), half[0] ),
          std::fmin( std::fmax( l.y, -half[1] ), half[1] ),
          std::fmin( std::fmax( l.z, -half[2] ), half[2] )
        );
        const vec3 d    = l - c;
        const fp64 away = len( d );
        if( away <= s.core.radius ) {
          return surface_point{ 0, p };
        }
        const vec3 at = c + d * ( s.core.radius / away );
        return surface_point{ away - s.core.radius, s.position + rotate( at, s.rotation ) };
      }

      inline surface_point nearest_surface( const vec3 &p, const geometric::shape &s ) {
        if( s.core.type == geometric::shape_box ) {
          return nearest_on_box( p, s );
        }
        const geometric::distance_res d = geometric::distance( geometric::make_point( p ), s );
        if( d.status == geometric::gjk_deep || d.distance <= 0 ) {
          return surface_point{ 0, p };
        }
        return surface_point{ d.distance, d.point_b };
      }

      // Whether the point is within `gap` of the box.
      inline bool in_box( const vec3 &p, const axis_box &b, fp64 gap ) {
        const fp64 at[3] = { p.x, p.y, p.z };
        bool       in    = true;
        for( uint32 k = 0; k < 3; ++k ) {
          in = in & ( at[k] >= b.lower[k] - gap ) & ( at[k] <= b.upper[k] + gap );
        }
        return in;
      }

      // A contact as body m has it: the other body, and the normal towards m.
      struct contact_side {
        uint32 other;
        vec3   normal;
      };
      inline contact_side side_of( const contact_pair &c, uint32 m ) {
        return c.a == m ? contact_side{ c.b, c.m.normal } : contact_side{ c.a, -c.m.normal };
      }

      // Point k of body m's contact, on the other body's surface.
      inline vec3 point_on_other( const contact_pair &c, uint32 m, uint32 k ) {
        return c.a == m ? c.m.points[k].point_b : c.m.points[k].point_a;
      }

      // Which points of body m's contact c, with P, are covered by Q, which m touches in cq, as
      // bits.
      inline uint32 covered_points(
        const world &w, uint32 m, const contact_pair &c, const contact_pair &cq,
        search_boxes &boxes, const seam_options &o
      ) {
        const contact_side p = side_of( c, m ), q = side_of( cq, m );
        const fp64         along  = dot( p.normal, q.normal );
        const vec3         across = q.normal - p.normal * along;
        const fp64         sine   = len( across );
        // Normals within 0.8 degrees agree; straight against each other they squeeze the body.
        if( along > 0.9999 || sine < 1e-9 ) {
          return 0;
        }
        const fp64             step    = o.step + linear_slop * 1e-3; // above the rounding
        const vec3             up      = across / sine;
        const vec3             into    = ( q.normal * along - p.normal ) / sine; // along Q, to P
        const vec3             touch   = point_on_other( cq, m, 0 );
        const axis_box        &box     = box_at( boxes, q.other, w.bodies[q.other], 0 );
        const geometric::shape sp      = shape_of( w.bodies[p.other] );
        const geometric::shape sq      = shape_of( w.bodies[q.other] );
        uint32                 covered = 0;
        for( uint32 k = 0; k < c.m.count; ++k ) {
          // On Q's surface, taken as the plane where m touches it, or close to it?
          const vec3 at     = point_on_other( c, m, k );
          const fp64 height = dot( at - touch, q.normal );
          if( height > step || height < -o.reach || !in_box( at, box, o.reach ) ) {
            continue;
          }
          const surface_point on = nearest_surface( at, sq );
          if( on.distance > o.reach ) {
            continue;
          }
          // The rest starts from Q's surface, so that a piece slightly higher or lower, or a point
          // down P's side, doesn't matter. A step along a normal that Q has there leads as far
          // from Q as the step is long; along one that leans over Q, less far.
          const vec3 base = on.at + q.normal * dot( touch - on.at, q.normal );
          if(
            nearest_surface( base + p.normal * seam_probe, sq ).distance > ( 1 - 5e-5 ) * seam_probe
          ) {
            continue;
          }
          // Does P rise above Q there?
          if( nearest_surface( base + up * seam_probe, sp ).distance < 0.25 * sine * seam_probe ) {
            continue;
          }
          // Is P higher than a step, a little further in? The point may lie down its side.
          const vec3 in_p = at + into * linear_slop + q.normal * ( step - height );
          if( nearest_surface( in_p, sp ).distance <= 0 ) {
            continue;
          }
          covered |= 1u << k;
        }
        return covered;
      }

      // Gives the contact another normal towards m; the points on m and their distances stay.
      inline void turn_contact( const world &w, contact_pair &c, uint32 m, const vec3 &to_m ) {
        const body &a = w.bodies[c.a], &b = w.bodies[c.b];
        c.m.normal = c.a == m ? to_m : -to_m;
        c.normal_b = rotate( c.m.normal, conj( b.rotation ) );
        for( uint32 k = 0; k < c.m.count; ++k ) {
          geometric::manifold_point &q = c.m.points[k];
          if( c.a == m ) {
            q.point_b    = q.point_a - to_m * q.distance;
            c.local_b[k] = rotate( q.point_b - b.position, conj( b.rotation ) );
          } else {
            q.point_a    = q.point_b - to_m * q.distance;
            c.local_a[k] = rotate( q.point_a - a.position, conj( a.rotation ) );
          }
        }
      }

      // Per contact, the contact whose body covered its last open point, or not_covered; for the
      // contacts of body m with static ones, listed in `own`.
      inline void find_covers(
        const world &w, uint32 m, col::slice<const uint32> own, search_boxes &boxes,
        const seam_options &o, uint32 *cover
      ) {
        for( usize i = 0; i < own.count; ++i ) {
          const contact_pair &c    = w.contacts.items[own[i]];
          const uint32        all  = ( 1u << c.m.count ) - 1;
          uint32              done = 0;
          for( usize j = 0; j < own.count && cover[own[i]] == not_covered; ++j ) {
            if( j == i ) {
              continue;
            }
            done |= covered_points( w, m, c, w.contacts.items[own[j]], boxes, o );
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
        const world &w, uint32 m, col::slice<const uint32> own, uint32 *cover, uint32 *seen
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
          vec3   sum   = side_of( w.contacts.items[k], m ).normal;
          for( uint32 j = cover[k]; j != k; j = cover[j] ) {
            first = j < first ? j : first;
            sum   = sum + side_of( w.contacts.items[j], m ).normal;
          }
          const fp64 l = len( sum );
          if( l > 0.1 ) {
            turn_contact( w, w.contacts.items[first], m, sum / l );
          }
          cover[first] = not_covered;
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
