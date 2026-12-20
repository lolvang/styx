// How far the support directions of real queries move between calls, and what that gives hill
// climbing over a hull's adjacency (collision plan step 9).
//
// Two hulls of one kind, B fixed at the origin and A moved frame by frame in three motions:
//
//   resting   A on B, its pose jittered by 0.05 degrees and 1e-4 of its size per frame
//   sliding   A sliding over B, 2% of its size and 0.5 degrees about y per frame
//   tumbling  A turning 5 degrees per frame about a fixed random axis, kept in contact
//
// Each frame A is first moved along the last normal to 1% of its size deep (an untraced
// contact()), then contact() runs warm-started with the previous frame's normal. The library's
// hull support hook (STYX_HULL_SUPPORT_TRACE in shape.inl) records every direction it asks of
// either hull during that call. Afterwards each hull's recorded directions are replayed, in
// order, through:
//
//   scan      the library's SIMD scan of every vertex
//   first     hill climbing over make_hull_data's vertex neighbours from vertex 0
//   table     from the 26-direction start table (hull_lean)
//   warm      from the previous answer on this hull (across calls and frames)
//   best      from whichever of the previous answer and the table entry is further along d
//   step      from the answer of the same query step (the i-th support call on this hull) in the
//             previous frame
//   step best from whichever of that and the table entry is further along d
//
// All storage is arenas: the trace in one, the hulls and the replay's arrays in others.
//
// Run with "small" for a quick smoke run.
#include <cmath>
#include <cstdio>
#include <cstring>

namespace trace {
  struct entry {
    const void *hull;
    double      x, y, z;
    int         frame;
  };
  static entry      *log    = nullptr;
  static std::size_t count  = 0;
  static std::size_t cap    = 0;
  static bool        active = false;
  static int         frame  = 0;

  inline void record( const void *h, double x, double y, double z ) {
    if( active && count < cap ) {
      log[count++] = { h, x, y, z, frame };
    }
  }
} // namespace trace

#define STYX_HULL_SUPPORT_TRACE( data, d ) trace::record( data, ( d ).x, ( d ).y, ( d ).z )

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;

namespace {
  // The library's scan, named: since decision 0.13, hull_support climbs on hulls with a start
  // table, and this exploration measures the scan.
  vec3 scan_point( const hull_data &h, const vec3 &d ) {
    const uint32 v = geometric::helpers::hull_scan( h, d );
    return vec3( h.x[v], h.y[v], h.z[v] );
  }

  vec3 unit( const vec3 &v ) { return v / len( v ); }

  vec3 vertex( const hull_data &h, uint32 v ) { return vec3( h.x[v], h.y[v], h.z[v] ); }

  uint32 hill( const hull_data &h, uint32 start, const vec3 &d, uint32 &steps ) {
    uint32 v    = start;
    fp64   best = dot( vertex( h, v ), d );
    for( ;; ) {
      uint32 to = v;
      for( uint32 k = h.vertex_first[v]; k < h.vertex_first[v + 1]; ++k ) {
        const uint32 u = h.vertex_neighbours[k];
        const fp64   x = dot( vertex( h, u ), d );
        if( x > best ) {
          best = x;
          to   = u;
        }
      }
      if( to == v ) {
        return v;
      }
      v = to;
      ++steps;
    }
  }

  uint32 cell26( const vec3 &d ) {
    const fp64 l  = len( d );
    const fp64 t  = 0.3826834323650898 * l;
    const int  sx = ( d.x > t ) - ( d.x < -t ), sy = ( d.y > t ) - ( d.y < -t ),
               sz = ( d.z > t ) - ( d.z < -t );
    return uint32( 9 * ( sx + 1 ) + 3 * ( sy + 1 ) + ( sz + 1 ) );
  }

  vec3 rnd( xor_shift::Rng32 &rng, fp64 r ) {
    return vec3( rng.drand( -r, r ), rng.drand( -r, r ), rng.drand( -r, r ) );
  }

  vec3 in_ball( xor_shift::Rng32 &rng ) {
    for( ;; ) {
      const vec3 p = rnd( rng, 1 );
      if( dot( p, p ) <= 1 ) {
        return p;
      }
    }
  }

  vec3 random_unit( xor_shift::Rng32 &rng ) { return unit( in_ball( rng ) + vec3( 1e-9, 0, 0 ) ); }

  quat axis_angle( const vec3 &axis, fp64 a ) {
    return quat( axis * std::sin( a / 2 ), std::cos( a / 2 ) );
  }

  struct kind {
    const char *name;
    int         shape;
    uint32      n;
  };

  const kind kinds[] = {
    { "box", 0, 8 },
    { "prism 64", 1, 128 },
    { "cube 200", 2, 200 },
    { "sphere 200", 3, 200 },
    { "sphere 1000", 3, 1000 },
    { "ball 1000", 4, 1000 },
    { "sphere 5000", 3, 5000 },
  };

  uint32 make_points( const kind &k, xor_shift::Rng32 &rng, vec3 *out ) {
    uint32 n = 0;
    switch( k.shape ) {
      case 0: {
        for( ; n < 8; ++n ) {
          out[n] = vec3( n & 1 ? 0.5 : -0.5, n & 2 ? 0.3 : -0.3, n & 4 ? 0.4 : -0.4 );
        }
      } break;
      case 1: {
        for( uint32 j = 0; j < k.n / 2; ++j ) {
          const fp64 a = 6.283185307179586 * j / ( k.n / 2 );
          out[n++]     = vec3( 0.5 * std::cos( a ), -0.3, 0.5 * std::sin( a ) );
          out[n++]     = vec3( 0.5 * std::cos( a ), 0.3, 0.5 * std::sin( a ) );
        }
      } break;
      case 2: {
        for( ; n < k.n; ++n ) {
          out[n] = rnd( rng, 0.5 );
        }
      } break;
      case 3: {
        for( ; n < k.n; ++n ) {
          out[n] = random_unit( rng ) * 0.5;
        }
      } break;
      case 4: {
        for( ; n < k.n; ++n ) {
          out[n] = in_ball( rng ) * 0.5;
        }
      } break;
    }
    return n;
  }

  const char *motions[] = { "resting", "sliding", "tumbling" };

  // The replay of one hull's directions: steps and time per strategy, angles between calls.
  struct replay {
    fp64   t_scan, t_first, t_table, t_warm, t_best, t_step, t_sbest;
    fp64   s_first, s_table, s_warm, s_best, s_step, s_sbest;
    fp64   fangle_sum, fsmall, fcount; // the same step one frame apart
    fp64   calls;
    fp64   angle_sum, small, large; // mean angle; share under 5 degrees; share over 45
    uint32 wrong;
  };

  void run_replay(
    const hull_data &h, const trace::entry *log, std::size_t count, replay &r,
    mem::growing_arena &scratch
  ) {
    // this hull's directions, contiguous
    const std::size_t mark = scratch.pos();
    vec3             *ds   = scratch.push_array<vec3>( count + 1 );
    uint32           *ans  = scratch.push_array<uint32>( count + 1 );
    vec3             *sc   = scratch.push_array<vec3>( count + 1 );
    uint32 *step  = scratch.push_array<uint32>( count + 1 ); // the call's number within its frame
    std::size_t m = 0;
    int         frame_of = -1;
    for( std::size_t i = 0; i < count; ++i ) {
      if( log[i].hull == &h ) {
        step[m]  = m > 0 && log[i].frame == frame_of ? step[m - 1] + 1 : 0;
        frame_of = log[i].frame;
        ds[m++]  = vec3( log[i].x, log[i].y, log[i].z );
      }
    }
    if( m == 0 ) {
      scratch.pop( scratch.pos() - mark );
      return;
    }
    uint32 table[27] = {};
    uint32 st        = 0;
    for( int x = -1; x <= 1; ++x ) {
      for( int y = -1; y <= 1; ++y ) {
        for( int z = -1; z <= 1; ++z ) {
          if( x != 0 || y != 0 || z != 0 ) {
            table[9 * ( x + 1 ) + 3 * ( y + 1 ) + ( z + 1 )] = hill( h, 0, vec3( x, y, z ), st );
          }
        }
      }
    }
    for( std::size_t i = 1; i < m; ++i ) {
      const fp64 c = dot( ds[i], ds[i - 1] ) / ( len( ds[i] ) * len( ds[i - 1] ) );
      const fp64 a = std::acos( fmax( -1.0, fmin( 1.0, c ) ) ) * 57.29577951308232;
      r.angle_sum += a;
      r.small += a < 5;
      r.large += a > 45;
    }
    timer::Timer clock;
    for( std::size_t i = 0; i < m; ++i ) {
      sc[i] = scan_point( h, ds[i] );
    }
    r.t_scan += clock.tick();
    uint32 steps = 0;
    for( std::size_t i = 0; i < m; ++i ) {
      ans[i] = hill( h, 0, ds[i], steps );
    }
    r.t_first += clock.tick();
    r.s_first += steps;
    for( std::size_t i = 0; i < m; ++i ) {
      r.wrong += dot( vertex( h, ans[i] ), ds[i] ) < dot( sc[i], ds[i] ) - 1e-12 * len( ds[i] );
    }
    steps = 0;
    clock.tick();
    for( std::size_t i = 0; i < m; ++i ) {
      ans[i] = hill( h, table[cell26( ds[i] )], ds[i], steps );
    }
    r.t_table += clock.tick();
    r.s_table += steps;
    for( std::size_t i = 0; i < m; ++i ) {
      r.wrong += dot( vertex( h, ans[i] ), ds[i] ) < dot( sc[i], ds[i] ) - 1e-12 * len( ds[i] );
    }
    steps = 0;
    clock.tick();
    uint32 prev = table[cell26( ds[0] )];
    for( std::size_t i = 0; i < m; ++i ) {
      ans[i] = prev = hill( h, prev, ds[i], steps );
    }
    r.t_warm += clock.tick();
    r.s_warm += steps;
    for( std::size_t i = 0; i < m; ++i ) {
      r.wrong += dot( vertex( h, ans[i] ), ds[i] ) < dot( sc[i], ds[i] ) - 1e-12 * len( ds[i] );
    }
    steps = 0;
    clock.tick();
    prev = table[cell26( ds[0] )];
    for( std::size_t i = 0; i < m; ++i ) {
      const uint32 t = table[cell26( ds[i] )];
      const uint32 start =
        dot( vertex( h, t ), ds[i] ) > dot( vertex( h, prev ), ds[i] ) ? t : prev;
      ans[i] = prev = hill( h, start, ds[i], steps );
    }
    r.t_best += clock.tick();
    r.s_best += steps;
    for( std::size_t i = 0; i < m; ++i ) {
      r.wrong += dot( vertex( h, ans[i] ), ds[i] ) < dot( sc[i], ds[i] ) - 1e-12 * len( ds[i] );
    }
    // The same step's answer in the previous frame, alone and the better of it and the table.
    uint32 *last = scratch.push_array<uint32>( 4096 ), *now = scratch.push_array<uint32>( 4096 );
    vec3   *last_d = scratch.push_array<vec3>( 4096 ), *now_d = scratch.push_array<vec3>( 4096 );
    uint32  last_n = 0, now_n = 0;
    for( std::size_t i = 0; i < m; ++i ) { // the angles first, untimed
      if( step[i] == 0 ) {
        std::swap( last_d, now_d );
        last_n = now_n;
        now_n  = 0;
      }
      if( step[i] < last_n ) {
        const fp64 c = dot( ds[i], last_d[step[i]] ) / ( len( ds[i] ) * len( last_d[step[i]] ) );
        const fp64 a = std::acos( fmax( -1.0, fmin( 1.0, c ) ) ) * 57.29577951308232;
        r.fangle_sum += a;
        r.fsmall += a < 5;
        r.fcount += 1;
      }
      if( step[i] < 4096 ) {
        now_d[step[i]] = ds[i];
        now_n          = step[i] + 1;
      }
    }
    for( int variant = 0; variant < 2; ++variant ) {
      last_n = now_n = 0;
      steps          = 0;
      clock.tick();
      for( std::size_t i = 0; i < m; ++i ) {
        if( step[i] == 0 ) {
          std::swap( last, now );
          last_n = now_n;
          now_n  = 0;
        }
        const uint32 t     = table[cell26( ds[i] )];
        uint32       start = t;
        if( step[i] < last_n ) {
          const uint32 p = last[step[i]];
          start =
            variant == 0 || dot( vertex( h, p ), ds[i] ) > dot( vertex( h, t ), ds[i] ) ? p : t;
        }
        ans[i] = hill( h, start, ds[i], steps );
        if( step[i] < 4096 ) {
          now[step[i]] = ans[i];
          now_n        = step[i] + 1;
        }
      }
      ( variant == 0 ? r.t_step : r.t_sbest ) += clock.tick();
      ( variant == 0 ? r.s_step : r.s_sbest ) += steps;
      for( std::size_t i = 0; i < m; ++i ) {
        r.wrong += dot( vertex( h, ans[i] ), ds[i] ) < dot( sc[i], ds[i] ) - 1e-12 * len( ds[i] );
      }
    }
    r.calls += fp64( m );
    scratch.pop( scratch.pos() - mark );
  }
} // namespace

int main( int argc, char **argv ) {
  const bool         small  = argc > 1 && std::strcmp( argv[1], "small" ) == 0;
  const int          sets   = small ? 1 : 10;
  const int          frames = small ? 20 : 300;
  mem::growing_arena hulls( 1 << 20, 1 << 20, 1 << 28 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 );
  mem::growing_arena logs( 1 << 20, 1 << 20, 1u << 30 );
  trace::cap = 1 << 22;
  trace::log = logs.push_array<trace::entry>( trace::cap );
  xor_shift::Rng32 rng( 2026 );
  char ( *steps_rows )[200] =
    reinterpret_cast<char ( * )[200]>( logs.push_array<char>( 32 * 200 ) );
  int   row   = 0;
  vec3 *pts_a = hulls.push_array<vec3>( 8192 ), *pts_b = hulls.push_array<vec3>( 8192 );

  std::printf(
    "Per motion and kind: supports per contact() call (both hulls), the angle between a hull's\n"
    "consecutive support directions (mean degrees; share under 5 degrees; share over 45), and "
    "support\n"
    "cost replayed over the recorded directions, ns per call, mean, lower is better: the SIMD "
    "scan,\n"
    "hill climbing from vertex 0, from the 26-direction table, from the previous answer (warm), "
    "and\n"
    "from the better of the two (best); steps: mean moves per climb; wrong: climbs short of the "
    "scan.\n\n"
  );
  std::printf(
    "%-9s %-12s | %5s | %5s %5s %5s | %7s %6s %6s %6s %6s | %5s %5s %5s %5s | %5s\n", "motion",
    "kind", "sup", "angle", "<5", ">45", "scan", "first", "table", "warm", "best", "st 1", "st t",
    "st w", "st b", "wrong"
  );
  for( int motion = 0; motion < 3; ++motion ) {
    for( const kind &k : kinds ) {
      replay     r        = {};
      fp64       contacts = 0;
      const auto mark     = hulls.pos();
      for( int s = 0; s < sets; ++s ) {
        const uint32     na = make_points( k, rng, pts_a );
        const hull_data *ha = make_hull_data( pts_a, na, hulls, scratch ).hull;
        scratch.reset();
        const uint32     nb = make_points( k, rng, pts_b );
        const hull_data *hb = make_hull_data( pts_b, nb, hulls, scratch ).hull;
        scratch.reset();
        const vec3 axis = random_unit( rng );
        quat       rot  = norm(
          quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) )
        );
        vec3        pos    = vec3( 0, 1, 0 );
        vec3        normal = vec3( 0, 1, 0 );
        const shape b      = make_hull( vec3( 0, 0, 0 ), quat::identity(), hb );
        trace::count       = 0;
        for( int f = 0; f < frames; ++f ) {
          switch( motion ) {
            case 0: {
              rot = norm( axis_angle( random_unit( rng ), 0.000872664626 ) * rot );
              pos += rnd( rng, 1e-4 );
            } break;
            case 1: {
              rot = norm( axis_angle( vec3( 0, 1, 0 ), 0.00872664626 ) * rot );
              pos += vec3( 0.02, 0, 0.01 );
              if( pos.x > 0.6 ) {
                pos.x = -0.6;
              }
              if( pos.z > 0.6 ) {
                pos.z = -0.6;
              }
            } break;
            case 2: {
              rot = norm( axis_angle( axis, 0.0872664626 ) * rot );
            } break;
          }
          // to 1% deep along the last normal, untraced
          shape             a   = make_hull( pos, rot, ha );
          const contact_res pre = contact( a, b, scratch, 0.01, normal );
          if( pre.distance != 0 || pre.status != contact_separated ) {
            pos = pos - pre.normal * ( pre.distance + 0.01 );
          } else {
            pos = pos - normal * 0.02; // apart: contact() gives no distance; step closer
          }
          a                   = make_hull( pos, rot, ha );
          trace::frame        = f;
          trace::active       = true;
          const contact_res c = contact( a, b, scratch, 0.01, normal );
          trace::active       = false;
          if( c.status != contact_separated ) {
            normal = c.normal;
          }
          contacts += 1;
          scratch.reset();
        }
        run_replay( *ha, trace::log, trace::count, r, scratch );
        run_replay( *hb, trace::log, trace::count, r, scratch );
        scratch.reset();
        hulls.pop( hulls.pos() - mark );
      }
      const fp64 q = r.calls > 0 ? r.calls : 1;
      std::printf(
        "%-9s %-12s | %5.1f | %5.1f %5.2f %5.2f | %7.1f %6.1f %6.1f %6.1f %6.1f | %5.1f %5.1f "
        "%5.1f %5.1f | %5u\n",
        motions[motion], k.name, r.calls / contacts, r.angle_sum / q, r.small / q, r.large / q,
        1e9 * r.t_scan / q, 1e9 * r.t_first / q, 1e9 * r.t_table / q, 1e9 * r.t_warm / q,
        1e9 * r.t_best / q, r.s_first / q, r.s_table / q, r.s_warm / q, r.s_best / q, r.wrong
      );
      const fp64 fc = r.fcount > 0 ? r.fcount : 1;
      std::snprintf(
        steps_rows[row++], 200,
        "%-9s %-12s | %5.1f %5.2f | %6.1f %6.1f %6.1f | %5.1f %5.1f %5.1f\n", motions[motion],
        k.name, r.fangle_sum / fc, r.fsmall / fc, 1e9 * r.t_table / q, 1e9 * r.t_step / q,
        1e9 * r.t_sbest / q, r.s_table / q, r.s_step / q, r.s_sbest / q
      );
      std::fprintf( stderr, "%s %s done\n", motions[motion], k.name );
    }
  }
  std::printf(
    "\nThe same query step one frame apart: the angle between a hull's i-th support direction in "
    "this\n"
    "frame and in the last (mean degrees; share under 5 degrees), and climbs started from the "
    "table, from\n"
    "the i-th answer of the last frame (step), and from the better of the two (step best); ns per "
    "call,\n"
    "mean, lower is better; steps: mean moves per climb. Counted in wrong above.\n\n"
  );
  std::printf(
    "%-9s %-12s | %5s %5s | %6s %6s %6s | %5s %5s %5s\n", "motion", "kind", "angle", "<5", "table",
    "step", "s best", "st t", "st s", "st sb"
  );
  for( int i = 0; i < row; ++i ) {
    std::printf( "%s", steps_rows[i] );
  }
  return 0;
}
