#pragma once
#include "scenes.h"
// The measures of the solver plan's step 2 (decision 0.8): how far resting bodies move, how far
// joints come apart, energy, and the time per step.

namespace solver {
  // Resting bodies over a stretch of steps: the watched bodies' poses at its start, and per
  // body the summed motion from frame to frame.
  struct rest_track {
    vec3   start[64];
    vec3   last[64];
    fp64   motion[64]; // summed |frame to frame| over the stretch
    uint32 frames;
    fp64   energy_start;
  };

  inline rest_track start_rest( const sim &s ) {
    rest_track t;
    for( uint32 i = 0; i < s.watch_count; ++i ) {
      t.start[i]  = s.w.bodies[s.watch[i]].position;
      t.last[i]   = t.start[i];
      t.motion[i] = 0;
    }
    t.frames       = 0;
    t.energy_start = energy( s.w );
    return t;
  }

  inline void track_rest( rest_track &t, const sim &s ) {
    for( uint32 i = 0; i < s.watch_count; ++i ) {
      const vec3 p = s.w.bodies[s.watch[i]].position;
      t.motion[i] += len( p - t.last[i] );
      t.last[i] = p;
    }
    ++t.frames;
  }

  // Watched body i's drift over the stretch, in mm.
  inline fp64 drift_mm( const rest_track &t, uint32 i ) {
    return 1000 * len( t.last[i] - t.start[i] );
  }

  // Watched body i's mean motion per frame, in mm.
  inline fp64 jitter_mm( const rest_track &t, uint32 i ) {
    return t.frames > 0 ? 1000 * t.motion[i] / t.frames : 0;
  }

  // The largest gap between joined anchors now, in mm.
  inline fp64 joint_gap_mm( const sim &s ) {
    fp64 most = 0;
    for( uint32 i = 0; i < s.w.joints.count; ++i ) {
      const joint &j  = s.w.joints.items[i];
      const body  &ba = s.w.bodies[j.a];
      const body  &bb = s.w.bodies[j.b];
      const vec3   pa = ba.position + rotate( j.local_a, ba.rotation );
      const vec3   pb = bb.position + rotate( j.local_b, bb.rotation );
      most            = std::fmax( most, len( pb - pa ) );
    }
    return 1000 * most;
  }

  // The worst hinge now: the largest angle between its two bodies' axes, and the furthest its
  // angle is past a limit, both in degrees.
  struct hinge_error {
    fp64 misaligned;
    fp64 past;
  };

  inline hinge_error hinge_error_deg( const sim &s ) {
    const fp64  deg = 180 / 3.14159265358979323846;
    hinge_error out = { 0, 0 };
    for( uint32 i = 0; i < s.w.joints.count; ++i ) {
      const joint &j = s.w.joints.items[i];
      if( !j.hinge ) {
        continue;
      }
      const vec3 a = rotate( j.axis_a, s.w.bodies[j.a].rotation );
      const vec3 b = rotate( j.axis_b, s.w.bodies[j.b].rotation );
      out.misaligned =
        std::fmax( out.misaligned, std::atan2( len( cross( a, b ) ), dot( a, b ) ) * deg );
      if( j.limit ) {
        const fp64 angle = hinge_angle( s.w, j );
        out.past = std::fmax( out.past, std::fmax( j.lower - angle, angle - j.upper ) * deg );
      }
    }
    return out;
  }

  // The deepest overlap among the contacts between bodies a and b as the last solve started (0 when
  // none), in mm: for AVBD what its projection left.
  inline fp64 depth_mm( const sim &s, uint32 a, uint32 b ) {
    const contact_set &cs = s.w.contacts;
    const uint32       lo = a < b ? a : b, hi = a < b ? b : a;
    const uint32       slot = cs.slot[usize( lo ) * cs.bodies + hi];
    if( slot == no_contact ) {
      return 0;
    }
    fp64 deepest = 0;
    for( uint32 k = 0; k < cs.items[slot].m.count; ++k ) {
      const fp64 distance = s.solver.kind == solver_avbd ?
                              s.avbd_carried.contacts[slot].distance[k] :
                              cs.items[slot].m.points[k].distance;
      deepest             = std::fmax( deepest, -distance );
    }
    return 1000 * deepest;
  }

  // ms per step spent finding contacts and in the solver.
  inline fp64 contact_ms( const sim &s ) {
    return s.steps > 0 ? 1000 * s.contact_seconds / s.steps : 0;
  }
  inline fp64 solver_ms( const sim &s ) {
    return s.steps > 0 ? 1000 * s.solver_seconds / s.steps : 0;
  }

  // The share of points that took an old point's impulses, in percent.
  inline fp64 matched_percent( const sim &s ) {
    return s.matches.points > 0 ? 100.0 * s.matches.matched / s.matches.points : 0;
  }
} // namespace solver
