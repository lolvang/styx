#pragma once
#include <cstdio>
#include <cstring>
#include <memory>

#include "contacts.h"
// "library": every step's contacts found by the library's physics layer as well, from the same
// bodies and the same impulses, and compared with the exploration's to the bit (library plan, step
// 3). The solvers go on with the exploration's.

namespace solver {
  inline bool compare_library = false;

  // Over all the scenes run.
  inline uint64 library_steps      = 0;
  inline uint64 library_pairs      = 0; // that the bounding spheres let through
  inline uint64 library_contacts   = 0;
  inline uint64 library_wrong      = 0; // contacts, or whole steps, that differ
  inline int64  library_pair_ticks = 0, library_ticks = 0, library_ticks_here = 0;

  // The library has no switches for what never paid.
  inline bool has_library_options( const contact_options &o ) {
    return o.history && o.fit_band && o.match_moving;
  }

  inline bool same_bits( const vec3 &a, const vec3 &b ) {
    const fp64 p[3] = { a.x, a.y, a.z }, q[3] = { b.x, b.y, b.z };
    return std::memcmp( p, q, sizeof( p ) ) == 0;
  }
  inline bool same_bits( const quat &a, const quat &b ) {
    const fp64 p[4] = { a.x, a.y, a.z, a.w }, q[4] = { b.x, b.y, b.z, b.w };
    return std::memcmp( p, q, sizeof( p ) ) == 0;
  }
  inline bool same_bits( fp64 a, fp64 b ) { return std::memcmp( &a, &b, sizeof( a ) ) == 0; }

  // Everything but the padding and the points past the counts.
  inline bool same_contact( const contact_pair &e, const physics::contact_pair &l ) {
    if(
      e.a != l.a || e.b != l.b || e.from != l.from || e.m.count != l.m.count ||
      e.h.count != l.h.count
    ) {
      return false;
    }
    bool same =
      same_bits( e.m.normal, l.m.normal ) && same_bits( e.normal_b, l.normal_b ) &&
      same_bits( e.m.contact.distance, l.m.contact.distance ) &&
      e.m.still_frames == l.m.still_frames && same_bits( e.h.normal_b, l.h.normal_b ) &&
      same_bits( e.h.found_offset, l.h.found_offset ) &&
      same_bits( e.h.found_turn, l.h.found_turn ) && e.h.still_frames == l.h.still_frames &&
      e.h.refine_depth[0] == l.h.refine_depth[0] && e.h.refine_depth[1] == l.h.refine_depth[1] &&
      e.h.refine_rising == l.h.refine_rising &&
      same_bits( e.impulse.friction, l.impulse.friction ) &&
      same_bits( e.impulse.twist, l.impulse.twist ) &&
      same_bits( e.impulse.rolling, l.impulse.rolling );
    for( uint32 k = 0; k < e.h.count; ++k ) {
      same = same && same_bits( e.h.point_a[k], l.h.point_a[k] ) &&
             same_bits( e.h.point_b[k], l.h.point_b[k] );
    }
    for( uint32 k = 0; k < e.m.count; ++k ) {
      const manifold_point &p = e.m.points[k], &q = l.m.points[k];
      same = same && same_bits( p.point_a, q.point_a ) && same_bits( p.point_b, q.point_b ) &&
             same_bits( p.distance, q.distance ) && same_bits( e.local_a[k], l.local_a[k] ) &&
             same_bits( e.local_b[k], l.local_b[k] ) && e.from_point[k] == l.from_point[k] &&
             same_bits( e.impulse.normal[k], l.impulse.normal[k] );
    }
    return same;
  }

  // A library world that follows a scene's.
  struct library_mirror {
    mem::growing_arena memory, contacts_a, contacts_b;
    physics::world     w;
    uint32             joints = 0;

    explicit library_mirror( const world &from )
    : memory( 1 << 16, 1 << 16, 1ull << 30 ), contacts_a( 1 << 16, 1 << 16, 1ull << 30 ),
      contacts_b( 1 << 16, 1 << 16, 1ull << 30 ),
      w(
        physics::make_world( from.capacity, from.joints.capacity, memory, contacts_a, contacts_b )
      ) {}

    // The bodies as they are now, with the exploration's bounds, which the library makes in
    // another way; `last` holds the impulses that the solver has given the last contacts.
    void search(
      const world &from, const contact_set &last, const contact_options &o, mem::arena_ref scratch
    ) {
      for( ; w.body_count < from.count; ++w.body_count ) {
        w.bodies[w.body_count]      = physics::helpers::free_body( 1 );
        w.bodies[w.body_count].used = true;
      }
      for( uint32 i = 0; i < from.count; ++i ) {
        const body    &b  = from.bodies[i];
        physics::body &to = w.bodies[i];
        to.position       = b.position;
        to.rotation       = b.rotation;
        to.inverse_mass   = b.inverse_mass;
        to.core           = b.core;
        to.bound          = b.bound;
        to.group          = b.group;
        to.asleep         = b.asleep;
      }
      for( ; joints < from.joints.count; ++joints ) {
        const joint &j = from.joints.items[joints];
        ++w.joined[physics::helpers::pair_key( j.a, j.b )];
      }
      if( last.count == w.contacts.count ) {
        for( uint32 i = 0; i < last.count; ++i ) {
          std::memcpy(
            &w.contacts.items[i].impulse, &last.items[i].impulse, sizeof( contact_impulse )
          );
        }
      } else {
        ++library_wrong;
      }
      physics::contact_options to;
      to.kind =
        o.kind == manifold_kind_cap ? physics::manifold_kind_cap : physics::manifold_kind_face;
      to.reach                                   = o.reach;
      to.face                                    = o.face;
      to.cap                                     = o.cap;
      const usize                          mark  = scratch.pos();
      const int64                          t0    = os::ticks();
      const col::slice<physics::body_pair> pairs = physics::find_pairs( w, to.reach, scratch );
      const int64                          t1    = os::ticks();
      physics::find_contacts( w, pairs, to, scratch );
      library_pair_ticks += t1 - t0;
      library_ticks += os::ticks() - t0;
      library_pairs += pairs.count;
      scratch.pop( scratch.pos() - mark );
    }

    void compare( const world &from ) {
      ++library_steps;
      library_contacts += from.contacts.count;
      if( from.contacts.count != w.contacts.count ) {
        ++library_wrong;
        return;
      }
      for( uint32 i = 0; i < from.contacts.count; ++i ) {
        library_wrong += same_contact( from.contacts.items[i], w.contacts.items[i] ) ? 0 : 1;
      }
    }
  };

  inline void report_library() {
    const fp64 us = os::tick_seconds() * 1e6 / fp64( library_steps > 0 ? library_steps : 1 );
    std::printf(
      "\nlibrary: %llu steps, %llu pairs, %llu contacts, %llu different; us per step: exploration "
      "%.2f, library %.2f, of it pairs %.2f\n",
      (unsigned long long)library_steps, (unsigned long long)library_pairs,
      (unsigned long long)library_contacts, (unsigned long long)library_wrong,
      fp64( library_ticks_here ) * us, fp64( library_ticks ) * us, fp64( library_pair_ticks ) * us
    );
  }
} // namespace solver
