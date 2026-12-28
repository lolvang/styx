#pragma once
#include <cstdio>
#include <cstring>
#include <memory>

#include "contacts.h"
#include "solve_step.h"
// "library": every step's contacts found and solved by the library's physics layer as well, from
// the same bodies and the same impulses, and compared with the exploration's to the bit. The scene
// goes on with the exploration's.
//
// Solved are the worlds where the options are ones the library has: the soft step's with
// hertzshare=X and AVBD's, both in four or eight lanes. Waking and
// falling asleep are compared too, up to the first body that sleeps: the library then sets the
// contacts of what sleeps aside, and the scene goes on alone. Rolling resistance has no lanes here,
// so with lanes=1, which solves in the lanes' order, the largest difference is reported in place of
// the bits.
//
// The library never leaves it to the compiler which multiply-adds to fuse, and clang does so here
// unless built with -ffp-contract=off. Without it the joints differ by rounding at v3 and v4.

namespace solver {
  inline bool compare_library = false;

  // Over all the scenes run.
  inline uint64 library_steps    = 0;
  inline uint64 library_pairs    = 0; // that the bounding spheres let through
  inline uint64 library_contacts = 0;
  inline uint64 library_wrong    = 0; // contacts, or whole steps, that differ
  inline uint64 solver_steps = 0, solver_bodies = 0, solver_contacts = 0;
  inline uint64 solver_joints = 0, sleep_checks = 0, sleep_seen = 0, sleep_wrong = 0;
  inline uint64 solver_wrong = 0; // bodies, contacts and joints that came out different
  inline fp64   solver_most  = 0; // the largest difference in a velocity, m/s or rad/s
  inline int64  solver_ticks = 0, solver_ticks_here = 0;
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
      e.a != l.key.a || e.b != l.key.b || e.from != l.key.from || e.m.count != l.key.count ||
      e.h.count != l.h.count
    ) {
      return false;
    }
    bool same =
      same_bits( e.m.normal, l.m.normal ) && same_bits( e.normal_b, l.anchors.normal_b ) &&
      same_bits( e.h.normal_b, l.h.normal_b ) && same_bits( e.h.found_offset, l.h.found_offset ) &&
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
      same =
        same && same_bits( p.point_a, q.point_a ) && same_bits( p.point_b, q.point_b ) &&
        same_bits( p.distance, q.distance ) && same_bits( e.local_a[k], l.anchors.local_a[k] ) &&
        same_bits( e.local_b[k], l.anchors.local_b[k] ) && e.from_point[k] == l.key.from_point[k] &&
        same_bits( e.impulse.normal[k], l.impulse.normal[k] );
    }
    return same;
  }

  inline bool has_library_soft_step( const soft_options &o ) {
    if(
      !o.warm_start || !o.twist || o.slop != 0 || o.hertz_share <= 0 || o.lanes == 0 ||
      o.rolling > 0 // the library counts a point's lever for less
    ) {
      return false;
    }
    return true;
  }

  // AVBD's options but the ones the library has as well must be the defaults.
  inline bool has_library_avbd( const avbd_options &o ) {
    const avbd_options    d;
    const project_options p;
    return o.lanes >= 4 && o.params == d.params && !o.bdf2 && !o.midpoint && !o.trapezoid &&
           o.gyroscopic && o.exact_rotation && o.restitution && o.statics_last &&
           o.friction_per_manifold && o.slip_memory && o.stick && o.steps == 1 &&
           o.rolling_reach == physics::helpers::rolling_reach && !o.warm_by_iterations &&
           o.warm_alpha > 0 && o.normal_fade >= 0 && o.friction_fade == 0 && o.start_scale == 1 &&
           !o.post_stabilise && o.per_side == 6 && o.slop == 0 && o.project.enabled &&
           o.project.keep == 0 && o.project.hold == p.hold && o.project.speed == p.speed &&
           o.tree_solve && !o.shake && o.touch_bdf2 && o.restore > 0 && o.free_iterations > 0 &&
           o.joint_warm_alpha < 0 && o.joint_warm_by_iterations && o.project.joint_passes > 0 &&
           o.project.joint_trees && o.project.joint_share > 0;
  }

  // A library world that follows a scene's.
  struct library_mirror {
    mem::growing_arena  memory, contacts_a, contacts_b, resting, avbd_a, avbd_b, avbd_resting;
    physics::world      w;
    physics::avbd_state avbd;
    uint32              joints = 0;

    explicit library_mirror( const world &from )
    : memory( 1 << 16, 1 << 16, 1ull << 30 ), contacts_a( 1 << 16, 1 << 16, 1ull << 30 ),
      contacts_b( 1 << 16, 1 << 16, 1ull << 30 ), resting( 1 << 16, 1 << 16, 1ull << 30 ),
      avbd_a( 1 << 16, 1 << 16, 1ull << 30 ), avbd_b( 1 << 16, 1 << 16, 1ull << 30 ),
      avbd_resting( 1 << 16, 1 << 16, 1ull << 30 ),
      w( physics::make_world(
        from.capacity, from.joints.capacity, memory, contacts_a, contacts_b, resting
      ) ),
      avbd( physics::make_avbd_state( w, memory, avbd_a, avbd_b, avbd_resting ) ) {}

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
        physics::helpers::note_active( w, i );
      }
      for( ; joints < from.joints.count; ++joints ) {
        const joint &j = from.joints.items[joints];
        ++w.joined[styx::helpers::pair_key( j.a, j.b )];
      }
      if( last.count == w.contacts.count ) {
        for( uint32 i = 0; i < last.count; ++i ) {
          const contact_impulse    &gave = last.items[i].impulse;
          physics::contact_impulse &to   = w.contacts.impulses[i];
          std::memcpy( to.normal, gave.normal, sizeof( to.normal ) );
          std::memcpy( w.contacts.blows[i].given, gave.given, sizeof( gave.given ) );
          to.friction = gave.friction;
          to.twist    = gave.twist;
          to.rolling  = gave.rolling;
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
      const col::slice<physics::body_pair> pairs = physics::find_pairs( w, to.reach, 0, scratch );
      const int64                          t1    = os::ticks();
      physics::find_contacts( w, pairs, to, 0, scratch );
      library_pair_ticks += t1 - t0;
      library_ticks += os::ticks() - t0;
      library_pairs += pairs.count;
      scratch.pop( scratch.pos() - mark );
    }

    // Everything of the bodies and joints but the bounds, which search takes over.
    void copy( const world &from ) {
      for( uint32 i = 0; i < from.count; ++i ) {
        const body    &b               = from.bodies[i];
        physics::body &to              = w.bodies[i];
        to.position                    = b.position;
        to.rotation                    = b.rotation;
        to.velocity                    = b.velocity;
        to.angular_velocity            = b.angular_velocity;
        to.inverse_mass                = b.inverse_mass;
        to.inertia_local               = b.inertia_local;
        to.inverse_inertia_local       = b.inverse_inertia_local;
        to.inverse_inertia             = b.inverse_inertia;
        to.friction                    = b.friction;
        to.restitution                 = b.restitution;
        to.gyroscopic                  = b.gyroscopic;
        to.asleep                      = b.asleep;
        to.sleep_time                  = b.sleep_time;
        to.awake_inverse_mass          = b.awake_inverse_mass;
        to.awake_inverse_inertia_local = b.awake_inverse_inertia_local;
      }
      w.joint_count = from.joints.count;
      for( uint32 i = 0; i < from.joints.count; ++i ) {
        const joint    &j   = from.joints.items[i];
        physics::joint &to  = w.joints[i];
        to.a                = j.a;
        to.b                = j.b;
        to.local_a          = j.local_a;
        to.local_b          = j.local_b;
        to.hinge            = j.hinge;
        to.axis_a           = j.axis_a;
        to.axis_b           = j.axis_b;
        to.perp_a[0]        = j.perp_a[0];
        to.perp_a[1]        = j.perp_a[1];
        to.ref_a            = j.ref_a;
        to.ref_b            = j.ref_b;
        to.limit            = j.limit;
        to.lower            = j.lower;
        to.upper            = j.upper;
        to.hertz            = j.hertz;
        to.damping_ratio    = j.damping_ratio;
        to.impulse.force    = j.impulse.force;
        to.impulse.align[0] = j.impulse.align[0];
        to.impulse.align[1] = j.impulse.align[1];
        to.impulse.limit    = j.impulse.limit;
        to.generation       = 1;
        to.used             = true;
      }
    }

    // Whether the same bodies sleep, and have been slow for as long.
    void compare_sleep( const world &from ) {
      ++sleep_checks;
      for( uint32 i = 0; i < from.count; ++i ) {
        const body          &e = from.bodies[i];
        const physics::body &l = w.bodies[i];
        sleep_seen += e.asleep ? 1 : 0;
        sleep_wrong += e.asleep == l.asleep && same_bits( e.inverse_mass, l.inverse_mass ) &&
                           same_bits( e.sleep_time, l.sleep_time ) &&
                           same_bits( e.velocity, l.velocity ) ?
                         0 :
                         1;
      }
    }

    // What the library keeps in its world, and the exploration in each solver's options.
    void behave( const world &from, fp64 rolling, fp64 restitution_threshold ) {
      w.gravity               = from.gravity;
      w.restitution_threshold = restitution_threshold;
      for( uint32 i = 0; i < from.count; ++i ) {
        w.bodies[i].rolling = rolling;
      }
    }

    // The library's soft step from where the scene's is about to start.
    void solve( const world &from, const soft_options &o, fp64 dt, mem::arena_ref scratch ) {
      copy( from );
      behave( from, o.rolling, o.restitution_threshold );
      physics::soft_options to;
      to.substeps                  = o.substeps;
      to.lanes                     = o.lanes == 8 ? 8 : 4;
      to.tuning.contact_rate       = o.hertz_share;
      to.tuning.contact_damping    = o.contact_damping;
      to.tuning.push_out           = o.push_out;
      to.tuning.restitution_passes = o.restitution_iterations;
      to.tuning.joint_rate         = 2 * o.hertz_share;
      to.tuning.joint_damping      = o.joint_damping;
      const int64 t0               = os::ticks();
      physics::soft_step( w, dt, to, scratch );
      solver_ticks += os::ticks() - t0;
    }

    // The library's AVBD step, with its own memory of the steps before.
    void solve( const world &from, const avbd_options &o, fp64 dt, mem::arena_ref scratch ) {
      copy( from );
      behave( from, o.rolling, o.restitution_threshold );
      physics::avbd_options to;
      to.iterations                = o.iterations;
      to.stop_at                   = o.stop_at;
      to.free_iterations           = o.free_iterations;
      to.free_stop_at              = o.free_stop_at;
      to.lanes                     = o.lanes;
      to.tuning.joint_left         = alpha_or( o.joint_alpha, o );
      to.tuning.joint_kept         = o.gamma;
      to.tuning.joint_closed       = o.project.joint_share;
      to.tuning.joint_passes       = o.project.joint_passes;
      to.tuning.energy_back        = o.restore;
      to.tuning.overlap_left       = alpha_or( o.contact_alpha, o );
      to.tuning.slip_left          = alpha_or( o.friction_alpha, o );
      to.tuning.force_kept         = warm_keep( o );
      to.tuning.normal_start       = o.normal_start;
      to.tuning.ramp               = o.beta_scale;
      to.tuning.friction_ramp      = o.friction_ramp;
      to.tuning.most               = o.max_scale;
      to.tuning.normal_fade        = o.normal_fade;
      to.tuning.impact_speed       = o.impact_speed;
      to.tuning.push_apart         = o.project.share;
      to.tuning.restitution_passes = o.restitution_iterations;
      const int64 t0               = os::ticks();
      physics::avbd_step( w, avbd, dt, to, scratch );
      solver_ticks += os::ticks() - t0;
    }

    void solve( const world &from, const solver_settings &o, fp64 dt, mem::arena_ref scratch ) {
      if( o.kind == solver_soft ) {
        solve( from, o.soft, dt, scratch );
      } else {
        solve( from, o.avbd, dt, scratch );
      }
    }

    void compare_solved( const world &from ) {
      ++solver_steps;
      solver_bodies += from.count;
      solver_contacts += from.contacts.count;
      for( uint32 i = 0; i < from.count; ++i ) {
        const body          &e = from.bodies[i];
        const physics::body &l = w.bodies[i];
        solver_most            = std::fmax( solver_most, len( e.velocity - l.velocity ) );
        solver_most = std::fmax( solver_most, len( e.angular_velocity - l.angular_velocity ) );
        solver_wrong += same_bits( e.position, l.position ) &&
                            same_bits( e.rotation, l.rotation ) &&
                            same_bits( e.velocity, l.velocity ) &&
                            same_bits( e.angular_velocity, l.angular_velocity ) ?
                          0 :
                          1;
      }
      for( uint32 i = 0; i < from.contacts.count; ++i ) {
        const contact_impulse          &e = from.contacts.items[i].impulse;
        const physics::contact_impulse &l = w.contacts.impulses[i];
        bool same = same_bits( e.friction, l.friction ) && same_bits( e.twist, l.twist ) &&
                    same_bits( e.rolling, l.rolling );
        for( uint32 k = 0; k < from.contacts.items[i].m.count; ++k ) {
          same = same && same_bits( e.normal[k], l.normal[k] ) &&
                 same_bits( e.given[k], w.contacts.blows[i].given[k] );
        }
        solver_wrong += same ? 0 : 1;
      }
      solver_joints += from.joints.count;
      for( uint32 i = 0; i < from.joints.count; ++i ) {
        const joint_impulse          &e = from.joints.items[i].impulse;
        const physics::joint_impulse &l = w.joints[i].impulse;
        solver_wrong += same_bits( e.force, l.force ) && same_bits( e.align[0], l.align[0] ) &&
                            same_bits( e.align[1], l.align[1] ) && same_bits( e.limit, l.limit ) ?
                          0 :
                          1;
      }
    }

    void compare( const world &from ) {
      ++library_steps;
      library_contacts += from.contacts.count;
      if( from.contacts.count != w.contacts.count ) {
        ++library_wrong;
        return;
      }
      for( uint32 i = 0; i < from.contacts.count; ++i ) {
        library_wrong +=
          same_contact( from.contacts.items[i], physics::contact_at( w.contacts, i ) ) ? 0 : 1;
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
    const fp64 each = os::tick_seconds() * 1e6 / fp64( solver_steps > 0 ? solver_steps : 1 );
    std::printf(
      "library solver: %llu steps, %llu bodies, %llu contacts, %llu joints, %llu different, by "
      "at most %.2g; "
      "us per step: exploration %.2f, library %.2f\n",
      (unsigned long long)solver_steps, (unsigned long long)solver_bodies,
      (unsigned long long)solver_contacts, (unsigned long long)solver_joints,
      (unsigned long long)solver_wrong, solver_most, fp64( solver_ticks_here ) * each,
      fp64( solver_ticks ) * each
    );
    std::printf(
      "library sleep: %llu checks, %llu bodies asleep, %llu different\n",
      (unsigned long long)sleep_checks, (unsigned long long)sleep_seen,
      (unsigned long long)sleep_wrong
    );
  }
} // namespace solver
