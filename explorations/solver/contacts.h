#pragma once
#include "world.h"
// The contact source and the matching of points (solver plan, step 2, decisions 0.4 and 0.5):
// every pair of bodies, at least one dynamic, whose bounding spheres come within the margin gets
// a manifold, the face or the cap one by a kind tag, with its history from last frame. Each new
// point takes the impulses of the old point of the same pair whose points on A and on B, in each
// body's own frame, are both within one slop, or else one of the two (a point that slides), each
// old point taken once.

namespace solver {
  constexpr fp64   linear_slop = 0.005;           // Box2D's
  constexpr fp64   speculative = 4 * linear_slop; // Box2D's speculative distance
  constexpr uint32 no_contact  = 0xFFFFFFFFu;

  // The manifolds' options, for experiments (the library's defaults unless main changes them),
  // and whether the pairs keep a history at all.
  inline manifold_options     face_options;
  inline cap_manifold_options cap_options;
  inline bool                 use_history = true;
  // true: the manifold's band ends at the reach where it can (the shapes grown by the reach less
  // the library's 1 cm margin); false: grown by the whole reach, the margin on top.
  inline bool fit_band = true;

  enum manifold_kind : uint32 {
    manifold_kind_face = 0, // manifold()
    manifold_kind_cap  = 1, // cap_manifold()
  };

  // What a solver keeps per point from frame to frame: the soft step's normal impulse, and
  // AVBD's multipliers (the friction one as a world vector, so it carries over a change of
  // tangents), stiffnesses, and anchors in each body's frame while the point sticks. Each solver
  // adds its own fields here: the matching carries the whole record (solver plan, step 3, a leak
  // in the component map).
  struct point_impulse {
    fp64 normal;
    fp64 lambda_n;
    fp64 push; // AVBD's whole normal force at the step's end, 0 or more
    vec3 lambda_t;
    fp64 penalty[3]; // 0 before the point's first step; A's side, then B's (AVBD per side)
    fp64 penalty_b[3];
    vec3 anchor_a, anchor_b;
    bool stuck;
  };

  inline point_impulse fresh_point() {
    point_impulse p;
    p.normal   = 0;
    p.lambda_n = 0;
    p.push     = 0;
    p.lambda_t = vec3( 0, 0, 0 );
    for( int i = 0; i < 3; ++i ) {
      p.penalty[i]   = 0;
      p.penalty_b[i] = 0;
    }
    p.anchor_a = vec3( 0, 0, 0 );
    p.anchor_b = vec3( 0, 0, 0 );
    p.stuck    = false;
    return p;
  }

  struct contact_pair {
    uint32           a, b;                   // body indices
    manifold_res     m;                      // its normal from B towards A
    manifold_history h;                      // for next frame's manifold
    vec3             local_a[4], local_b[4]; // the points in A's and B's own frames
    vec3             normal_b;               // the normal in B's frame
    point_impulse    impulse[4];
    bool             matched[4]; // whether the point took an old point's impulses
    // per manifold, Box3D's: the friction impulse as a world vector, so it carries over a change of
    // tangents, and the twist impulse about the normal
    vec3 friction_impulse;
    fp64 twist_impulse;
    vec3 rolling_impulse; // the soft step's rolling resistance, a world vector across the normal
    // AVBD's friction per manifold: the tangent multipliers as a world vector, the twist's, the
    // stiffnesses per side, and the anchors in each body's frame while the pair sticks
    vec3 avbd_lambda_t;
    fp64 avbd_lambda_w;
    fp64 avbd_penalty[2][3];
    vec3 avbd_lambda_r; // the rolling row's multipliers, a world vector across the normal
    fp64 avbd_rolling_penalty[2][2];
    vec3 avbd_anchor_a, avbd_anchor_b;
    bool avbd_stuck;
  };

  // A pair's AVBD friction state carried from the old pair, or cleared.
  inline void carry_avbd_friction( contact_pair &c, const contact_pair *old ) {
    c.avbd_lambda_t = old != nullptr ? old->avbd_lambda_t : vec3( 0, 0, 0 );
    c.avbd_lambda_w = old != nullptr ? old->avbd_lambda_w : 0;
    for( int side = 0; side < 2; ++side ) {
      for( int k = 0; k < 3; ++k ) {
        c.avbd_penalty[side][k] = old != nullptr ? old->avbd_penalty[side][k] : 0;
      }
    }
    c.avbd_anchor_a = old != nullptr ? old->avbd_anchor_a : vec3( 0, 0, 0 );
    c.avbd_anchor_b = old != nullptr ? old->avbd_anchor_b : vec3( 0, 0, 0 );
    c.avbd_stuck    = old != nullptr ? old->avbd_stuck : false;
    c.avbd_lambda_r = old != nullptr ? old->avbd_lambda_r : vec3( 0, 0, 0 );
    for( int side = 0; side < 2; ++side ) {
      for( int k = 0; k < 2; ++k ) {
        c.avbd_rolling_penalty[side][k] = old != nullptr ? old->avbd_rolling_penalty[side][k] : 0;
      }
    }
  }

  struct contact_set {
    contact_pair *items;
    uint32        count;
    uint32        capacity;
    uint32       *slot; // per pair a * bodies + b ( a < b ): its index in items, or no_contact
    uint32        bodies;
  };

  inline contact_set make_contact_set( uint32 capacity, uint32 bodies, mem::arena_ref arena ) {
    contact_set s;
    s.items    = arena.push_array<contact_pair>( capacity );
    s.count    = 0;
    s.capacity = capacity;
    s.bodies   = bodies;
    s.slot     = arena.push_array<uint32>( usize( bodies ) * bodies );
    for( usize i = 0; i < usize( bodies ) * bodies; ++i ) {
      s.slot[i] = no_contact;
    }
    return s;
  }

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

  // Matching points that slide or roll (match_moving); off, a point that moved over either body
  // by more than the slop in a step starts from nothing.
  inline bool match_moving = true;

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

  // Carries the old contact's impulses to the new one's matching points: first the points that
  // stayed where they were on both bodies, then those that stayed on one of them (a box's corner
  // sliding over the ground), and a lone point to a lone point (a ball rolling, whose point moves
  // over both).
  inline void match_points( contact_pair &c, const contact_pair &old, match_counts &counts ) {
    bool taken[4] = { false, false, false, false };
    for( uint32 i = 0; i < c.m.count; ++i ) {
      c.impulse[i] = fresh_point();
      c.matched[i] = false;
    }
    for( int pass = 0; pass < ( match_moving ? 2 : 1 ); ++pass ) {
      for( uint32 i = 0; i < c.m.count; ++i ) {
        if( c.matched[i] ) {
          continue;
        }
        uint32 best = closest_old_point( c, i, old, taken, pass == 1 );
        if( pass == 1 && c.m.count == 1 && old.m.count == 1 ) {
          best = 0;
        }
        if( best != no_contact ) {
          taken[best]  = true;
          c.impulse[i] = old.impulse[best];
          c.matched[i] = true;
          counts.matched += 1;
        }
      }
    }
    counts.points += c.m.count;
    c.friction_impulse = old.friction_impulse;
    c.twist_impulse    = old.twist_impulse;
    c.rolling_impulse  = old.rolling_impulse;
    carry_avbd_friction( c, &old );
  }

  // This frame's contacts into `out` from the bodies' poses, carrying impulses and histories
  // from `old` (last frame's, cleared after). Returns the points found and matched.  // reach: how
  // far apart shapes still get contact points (the speculative distance), 0 for touching shapes
  // only.
  inline match_counts find_contacts(
    const world &w, contact_set &old, contact_set &out, manifold_kind kind, fp64 reach,
    mem::arena_ref scratch
  ) {
    match_counts counts = { 0, 0 };
    clear_contacts( out );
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
        if( w.jointed[usize( i ) * w.capacity + j] ) {
          continue;
        }
        const vec3 d    = bi.position - bj.position;
        const fp64 near = bi.bound + bj.bound + reach;
        if( dot( d, d ) > near * near ) {
          continue;
        }
        const uint32        o    = old.slot[usize( i ) * old.bodies + j];
        const contact_pair *prev = o == no_contact ? nullptr : &old.items[o];
        // The manifolds hold overlapping shapes only (an exact touch is apart), so for
        // speculative points both shapes grow by half the reach; the points and
        // distances are moved back to the true surfaces after, and points further apart than
        // the reach dropped.
        shape      sa = shape_of( bi ), sb = shape_of( bj );
        const fp64 mm   = 0.01;
        const fp64 grow = fit_band ? std::fmax( reach - mm, 0.0 ) : reach;
        sa.core.radius += grow / 2;
        sb.core.radius += grow / 2;
        manifold_history h;
        if( prev != nullptr && use_history ) {
          h = prev->h;
        }
        manifold_res m;
        if( kind == manifold_kind_cap ) {
          m = cap_manifold( sa, sb, scratch, mm, vec3( 0, 0, 0 ), h, cap_options );
        } else {
          m = manifold( sa, sb, scratch, mm, vec3( 0, 0, 0 ), h, face_options );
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
        if( prev != nullptr ) {
          match_points( c, *prev, counts );
        } else {
          for( uint32 k = 0; k < m.count; ++k ) {
            c.impulse[k] = fresh_point();
            c.matched[k] = false;
          }
          c.friction_impulse = vec3( 0, 0, 0 );
          c.twist_impulse    = 0;
          c.rolling_impulse  = vec3( 0, 0, 0 );
          carry_avbd_friction( c, nullptr );
          counts.points += m.count;
        }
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
  inline void refresh_contacts( const world &w, contact_set &cs ) {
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
