#pragma once
#include "world.h"
// The contact source and the matching of points (solver plan, step 2, decisions 0.4 and 0.5; step
// 5): every pair of bodies, at least one dynamic, whose bounding spheres come within the margin
// gets a manifold, the face or the cap one by a kind tag, with its history from last frame. Each
// new point continues the old point of the same pair whose points on A and on B, in each body's
// own frame, are both within one slop, or else one of the two (a point that slides), each old
// point taken once. What a solver keeps for itself it fetches by those indices.

namespace solver {
  constexpr fp64 linear_slop = 0.005;           // Box2D's
  constexpr fp64 speculative = 4 * linear_slop; // Box2D's speculative distance

  enum manifold_kind : uint32 {
    manifold_kind_face = 0, // manifold()
    manifold_kind_cap  = 1, // cap_manifold()
  };

  // How contacts are found, whichever solver reads them.
  struct contact_options {
    manifold_kind kind = manifold_kind_cap;
    // how far apart shapes still get contact points (the speculative distance), 0 for touching
    // shapes only
    fp64                 reach = speculative;
    manifold_options     face;
    cap_manifold_options cap;
    bool                 history = true; // last frame's manifold given to this one's
    // true: the manifold's band ends at the reach where it can (the shapes grown by the reach
    // less the library's 1 cm margin); false: grown by the whole reach, the margin on top
    bool fit_band = true;
    // matching points that slide or roll; off, a point that moved over either body by more than
    // the slop in a step starts from nothing
    bool match_moving = true;
  };

  inline void clear_contacts( contact_set &s ) {
    for( uint32 i = 0; i < s.count; ++i ) {
      s.slot[usize( s.items[i].a ) * s.bodies + s.items[i].b] = no_contact;
    }
    s.count = 0;
  }

  struct match_counts {
    uint32 points;  // points found
    uint32 matched; // of them, the ones that took an old point's impulses
  };

  // The old point, not taken yet, closest to the new point i and within one slop of it: on both
  // bodies, or on either one. no_contact if there is none.
  inline uint32 closest_old_point(
    const contact_pair &c, uint32 i, const contact_pair &old, const bool *taken, bool either
  ) {
    uint32 best   = no_contact;
    fp64   best_d = linear_slop * linear_slop;
    for( uint32 j = 0; j < old.m.count; ++j ) {
      if( taken[j] ) {
        continue;
      }
      const vec3 da = c.local_a[i] - old.local_a[j], db = c.local_b[i] - old.local_b[j];
      const fp64 aa = dot( da, da ), bb = dot( db, db );
      const fp64 d = either ? std::fmin( aa, bb ) : std::fmax( aa, bb );
      if( d <= best_d ) {
        best_d = d;
        best   = j;
      }
    }
    return best;
  }

  // Which old point each of the new contact's points continues, and its normal impulse: first the
  // points that stayed where they were on both bodies, then those that stayed on one of them (a
  // box's corner sliding over the ground), and a lone point to a lone point (a ball rolling, whose
  // point moves over both). The friction, at the contact's centre, comes along whole.
  inline void match_points(
    contact_pair &c, const contact_pair &old, bool moving, match_counts &counts
  ) {
    bool taken[manifold_point_room] = {};
    c.impulse                       = old.impulse;
    const fp64 *at                  = old.impulse.normal;
    for( uint32 i = 0; i < c.m.count; ++i ) {
      c.impulse.normal[i] = 0;
      c.impulse.given[i]  = 0;
    }
    for( int pass = 0; pass < ( moving ? 2 : 1 ); ++pass ) {
      for( uint32 i = 0; i < c.m.count; ++i ) {
        if( c.from_point[i] != no_point ) {
          continue;
        }
        uint32 best = closest_old_point( c, i, old, taken, pass == 1 );
        if( pass == 1 && c.m.count == 1 && old.m.count == 1 ) {
          best = 0;
        }
        if( best != no_contact ) {
          taken[best]         = true;
          c.from_point[i]     = uint8( best );
          c.impulse.normal[i] = at[best];
          counts.matched += 1;
        }
      }
    }
  }

  // Finds the world's contacts from the bodies' poses; the ones before become last_contacts. Each
  // carries its history and impulses, and says which contact and points of last_contacts it
  // continues. Returns the points found and matched.
  inline match_counts find_contacts( world &w, const contact_options &o, mem::arena_ref scratch ) {
    const contact_set before = w.last_contacts;
    w.last_contacts          = w.contacts;
    w.contacts               = before;
    ++w.searches;
    const contact_set &old    = w.last_contacts;
    contact_set       &out    = w.contacts;
    const fp64         reach  = o.reach;
    match_counts       counts = { 0, 0 };
    clear_contacts( out );
    out.reach = reach;
    for( uint32 i = 0; i < w.count; ++i ) {
      const body &bi = w.bodies[i];
      for( uint32 j = i + 1; j < w.count; ++j ) {
        const body &bj = w.bodies[j];
        // asleep bodies keep their points, which hold their island together (sleep.h)
        if( is_static( bi ) && is_static( bj ) ) {
          continue;
        }
        if( bi.group != 0 && bi.group == bj.group ) {
          continue;
        }
        if( w.joints.joined[usize( i ) * w.joints.bodies + j] ) {
          continue;
        }
        const vec3 d    = bi.position - bj.position;
        const fp64 near = bi.bound + bj.bound + reach;
        if( dot( d, d ) > near * near ) {
          continue;
        }
        const uint32        last = old.slot[usize( i ) * old.bodies + j];
        const contact_pair *prev = last == no_contact ? nullptr : &old.items[last];
        // The manifolds hold overlapping shapes only (an exact touch is apart), so for
        // speculative points both shapes grow by half the reach; the points and
        // distances are moved back to the true surfaces after, and points further apart than
        // the reach dropped.
        shape      sa = shape_of( bi ), sb = shape_of( bj );
        const fp64 mm   = 0.01;
        const fp64 grow = o.fit_band ? std::fmax( reach - mm, 0.0 ) : reach;
        sa.core.radius += grow / 2;
        sb.core.radius += grow / 2;
        manifold_history h;
        if( prev != nullptr && o.history ) {
          h = prev->h;
        }
        manifold_res m;
        if( o.kind == manifold_kind_cap ) {
          m = convex_cap_manifold( sa, sb, scratch, mm, vec3( 0, 0, 0 ), h, o.cap );
        } else {
          m = convex_manifold( sa, sb, scratch, mm, vec3( 0, 0, 0 ), h, o.face );
        }
        const manifold_history next = manifold_history_of( m, sa, sb );
        uint32                 kept = 0;
        for( uint32 k = 0; k < m.count; ++k ) {
          manifold_point q = m.points[k];
          q.point_a        = q.point_a + m.normal * ( grow / 2 );
          q.point_b        = q.point_b - m.normal * ( grow / 2 );
          q.distance += grow;
          if( q.distance <= reach ) {
            m.points[kept++] = q;
          }
        }
        m.count = kept;
        if( m.count == 0 ) {
          continue;
        }
        contact_pair &c = out.items[out.count];
        c.a             = i;
        c.b             = j;
        c.m             = m;
        c.h             = next;
        c.normal_b      = rotate( m.normal, conj( bj.rotation ) );
        for( uint32 k = 0; k < m.count; ++k ) {
          c.local_a[k] = rotate( m.points[k].point_a - bi.position, conj( bi.rotation ) );
          c.local_b[k] = rotate( m.points[k].point_b - bj.position, conj( bj.rotation ) );
        }
        c.from    = last;
        c.impulse = no_impulse();
        for( uint32 k = 0; k < manifold_point_room; ++k ) {
          c.from_point[k] = no_point;
        }
        if( prev != nullptr ) {
          match_points( c, *prev, o.match_moving, counts );
        }
        counts.points += m.count;
        out.slot[usize( i ) * out.bodies + j] = out.count;
        ++out.count;
        if( out.count == out.capacity ) {
          return counts;
        }
      }
    }
    return counts;
  }

  // For an experiment: the contacts kept as they are, their points re-evaluated from the bodies'
  // poses (each point fixed in its body's frame, the normal in B's), with no manifold computed.
  // Shows whether motion comes from the contact computation or from the solver.
  inline void refresh_contacts( world &w ) {
    contact_set &cs = w.contacts;
    for( uint32 i = 0; i < cs.count; ++i ) {
      contact_pair &c  = cs.items[i];
      const body   &ba = w.bodies[c.a];
      const body   &bb = w.bodies[c.b];
      c.m.normal       = rotate( c.normal_b, bb.rotation );
      for( uint32 k = 0; k < c.m.count; ++k ) {
        c.m.points[k].point_a  = ba.position + rotate( c.local_a[k], ba.rotation );
        c.m.points[k].point_b  = bb.position + rotate( c.local_b[k], bb.rotation );
        c.m.points[k].distance = dot( c.m.points[k].point_a - c.m.points[k].point_b, c.m.normal );
      }
    }
  }
} // namespace solver
