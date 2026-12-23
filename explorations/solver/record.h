#pragma once
#include <cstdio>

#include "measures.h"
// Recordings for playback.py (record=FILE): lines of text for each scene's bodies and runs, and
// each run's frames as numbers between them.

namespace solver {
  struct recorder {
    FILE  *file;        // null while not recording
    bool   clock;       // no frames, only what each run costs; alone on the machine for true times
    uint32 part, parts; // records every parts-th scene from part, so several processes can share
    uint32 seen;        // scenes come across so far
    fp64   seconds;     // the length of the runs that never come to rest
    // the frame being written: each number less its straight course from the two frames before,
    // which is mostly 0 and packs well
    int32  now[4096], last[4096], before[4096], out[4096];
    uint32 values, frames;
  };

  // Whether the next scene is this process's to record; its number goes into the recording.
  inline bool take_scene( recorder &r ) { return r.seen++ % r.parts == r.part; }

  // A run's frames start: `frames` of them, `values` numbers each; none with clock.
  inline void start_frames( recorder &r, uint32 frames, uint32 values ) {
    r.values = 0;
    r.frames = 0;
    std::fprintf( r.file, "frames %u %u\n", r.clock ? 0 : frames, values );
  }

  inline void put( recorder &r, fp64 v ) {
    const fp64 most = 1e8;
    if( r.values < 4096 ) {
      // a run that blew up stays readable
      r.now[r.values++] = v > most  ? int32( most ) :
                          v > -most ? int32( std::lround( v ) ) :
                                      -int32( most );
    }
  }

  inline void end_frame( recorder &r ) {
    for( uint32 i = 0; i < r.values; ++i ) {
      const int32 course = r.frames == 0 ? 0 :
                           r.frames == 1 ? r.last[i] :
                                           2 * r.last[i] - r.before[i];
      r.out[i]           = r.now[i] - course;
      r.before[i]        = r.last[i];
      r.last[i]          = r.now[i];
    }
    std::fwrite( r.out, sizeof( int32 ), r.values, r.file );
    r.values = 0;
    ++r.frames;
  }

  // A run ends: the time it took finding contacts and in the solver, ms.
  inline void end_run( recorder &r, const sim &s ) {
    std::fprintf( r.file, "cost %.3f %.3f\n", 1000 * s.contact_seconds, 1000 * s.solver_seconds );
  }

  // A scene's bodies: `ground` the large floor, `fixed` a static box (centre, half extents,
  // rotation), `anchor` a point; then the moving ones in the order the frames list them: `box`
  // (half extents), `link` (a capsule, 1 the heavy one), `ball` (radius), `hull` (its vertices).
  inline void record_bodies( recorder &r, const sim &s ) {
    fp64 lightest = 0; // the inverse mass of the lightest link
    for( uint32 i = 0; i < s.w.count; ++i ) {
      const body &b = s.w.bodies[i];
      if( b.core.type == shape_segment ) {
        lightest = std::fmax( lightest, b.awake_inverse_mass );
      }
    }
    for( uint32 i = 0; i < s.w.count; ++i ) {
      const body &b = s.w.bodies[i];
      const vec3  p = b.position;
      const quat  q = b.rotation;
      const vec3  h(
        support( b.core, vec3( 1, 0, 0 ) ).x, support( b.core, vec3( 0, 1, 0 ) ).y,
        support( b.core, vec3( 0, 0, 1 ) ).z
      );
      const bool still = is_static( b );
      switch( b.core.type ) {
        case shape_segment: {
          std::fprintf( r.file, "link %d\n", b.awake_inverse_mass < 0.5 * lightest ? 1 : 0 );
        } break;
        case shape_hull: {
          const hull_data *hull = b.core.params.hull.data;
          std::fprintf( r.file, "hull" );
          for( uint32 v = 0; v < hull->vertex_count; ++v ) {
            std::fprintf( r.file, " %.4f %.4f %.4f", hull->x[v], hull->y[v], hull->z[v] );
          }
          std::fprintf( r.file, "\n" );
        } break;
        case shape_box: {
          if( still && h.x > 40 ) {
            std::fprintf( r.file, "ground\n" );
          } else if( still ) {
            std::fprintf(
              r.file, "fixed %g %g %g %g %g %g %g %g %g %g\n", p.x, p.y, p.z, h.x, h.y, h.z, q.x,
              q.y, q.z, q.w
            );
          } else {
            std::fprintf( r.file, "box %g %g %g\n", h.x, h.y, h.z );
          }
        } break;
        default: {
          if( still ) {
            std::fprintf( r.file, "anchor %g %g %g\n", p.x, p.y, p.z );
          } else {
            std::fprintf( r.file, "ball %g\n", h.x );
          }
        } break;
      }
    }
  }

  // How many numbers record_frame writes.
  inline uint32 frame_values( const sim &s, uint32 absent = 0 ) {
    uint32 n = 4 + 7 * absent;
    for( uint32 i = 0; i < s.w.count; ++i ) {
      n += is_static( s.w.bodies[i] ) ? 0 : 7;
    }
    return n;
  }

  // The energy in 0.1 % of `whole`, the largest joint gap and the deepest overlap in 0.1 mm, how
  // far the body furthest from its place in `places` is from it in 0.01 mm (`count` instead if
  // places is null); then each moving body's centre in mm and rotation (x, y, z, w) in 1/10000.
  // `absent` more bodies come later in the run: they are written 1 km down, and not drawn.
  inline void record_frame(
    recorder &r, const sim &s, fp64 whole, const vec3 *places, uint32 absent = 0, fp64 count = 0
  ) {
    if( r.clock ) {
      return;
    }
    const contact_set &cs   = s.w.contacts;
    fp64               deep = 0, moved = 0;
    for( uint32 i = 0; i < cs.count; ++i ) {
      deep = std::fmax( deep, depth_mm( s, cs.items[i].a, cs.items[i].b ) );
    }
    for( uint32 i = 0; places != nullptr && i < s.w.count; ++i ) {
      moved = std::fmax( moved, len( s.w.bodies[i].position - places[i] ) );
    }
    put( r, 1000 * energy( s.w ) / whole );
    put( r, 10 * joint_gap_mm( s ) );
    put( r, 10 * deep );
    put( r, places != nullptr ? 1e5 * moved : count );
    for( uint32 i = 0; i < s.w.count; ++i ) {
      const body &b = s.w.bodies[i];
      if( is_static( b ) ) {
        continue;
      }
      put( r, 1000 * b.position.x );
      put( r, 1000 * b.position.y );
      put( r, 1000 * b.position.z );
      put( r, 1e4 * b.rotation.x );
      put( r, 1e4 * b.rotation.y );
      put( r, 1e4 * b.rotation.z );
      put( r, 1e4 * b.rotation.w );
    }
    for( uint32 i = 0; i < 7 * absent; ++i ) {
      put( r, i % 7 == 1 ? -1e6 : 0 );
    }
    end_frame( r );
  }
} // namespace solver
