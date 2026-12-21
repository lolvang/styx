// The solver exploration (styx's solver plan, steps 2 to 4; plans live with the owner): a test
// world split along the solver's components, and on it the soft step of Box2D v3 and Box3D as the
// baseline. Every scene runs with the face manifold and the cap manifold.
//
//   world.h      bodies, gravity, integration of velocities and poses
//   contacts.h   the contact source (every pair, face or cap manifold) and the matching of points
//   soft_step.h  the soft step's rows (contact normals, friction at the centre, twist,
//                restitution, ball joints) and core
//   scenes.h     the scenes, and the simulation that steps them
//   measures.h   drift, jitter, joint gaps, depth, energy, time per step
//
// Arguments (python zig.py explore solver ...): a scene's name, stack, pyramid, chain, ratio,
// slope, bounce, hulls (hull stacks) or rows (hulls on the ground), runs it alone; none runs them
// all. "quick" shortens the runs and the pyramid (for a smoke test).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"

#include "contacts.h"
#include "measures.h"
#include "scenes.h"
#include "soft_step.h"
#include "world.h"

using namespace solver;

namespace {
  bool quick  = false;
  bool frozen = false; // "frozen": the stack's contacts kept from its first frame

  // How contacts keep resting shapes in touch: speculative points within a reach, solved to
  // touching (Box2D v3), or touching points only, solved to a slop of overlap (Box2D v2).
  struct contact_mode {
    const char *name;
    fp64        reach, slop;
  };
  const contact_mode modes[2] = { { "speculative", speculative, 0 }, { "slop", 0, linear_slop } };
  contact_mode       mode     = modes[0];

  // Options from the arguments for experiments: substeps=N, hertz=X, damping=X, notwist.
  soft_options overrides;

  void apply_mode( sim &s ) {
    s.options       = overrides;
    s.options.reach = mode.reach;
    s.options.slop  = mode.slop;
  }

  // The row's label: the manifold and the contact mode.
  const char *kind_name( manifold_kind k ) {
    static char buf[64];
    std::snprintf(
      buf, sizeof( buf ), "%s, %s", k == manifold_kind_cap ? "cap" : "face", mode.name
    );
    return buf;
  }

  uint32 steps_of( fp64 seconds ) { return uint32( seconds * 60 + 0.5 ); }

  void run_steps( sim &s, uint32 n, mem::growing_arena &scratch ) {
    for( uint32 i = 0; i < n; ++i ) {
      step( s, scratch );
    }
  }

  // ---- Resting scenes ----

  const fp64 settle_seconds = 2, rest_seconds_full = 10;

  void rest_header( const char *title, const char *extra ) {
    std::printf(
      "\n### %s\n\nAfter %.0f s to settle, over %.0f s: drift is how far the watched body ended "
      "from "
      "where it was at the start of the stretch, in mm; jitter its mean motion per frame, in mm; "
      "energy the change in kinetic plus potential energy, in J (0 for bodies at rest). Lower is "
      "better for all three. Matched: the share of contact points that took last frame's "
      "impulses, higher is better. ms per step finding contacts and in the solver, lower is "
      "better.%s\n\n",
      title, settle_seconds, quick ? 2.0 : rest_seconds_full, extra
    );
  }

  void run_stack( manifold_kind kind, bool header ) {
    if( header ) {
      rest_header( "A stack of 10 boxes", "" );
      std::printf(
        "| manifold, contacts | top drift mm | top jitter mm | energy J | matched %% | contacts ms "
        "| solver "
        "ms |\n"
        "|---|---:|---:|---:|---:|---:|---:|\n"
      );
    }
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 16, 256, kind, arena );
    apply_mode( s );
    scene_stack( s, scratch );
    step( s, scratch );
    s.frozen = frozen;
    run_steps( s, steps_of( settle_seconds ) - 1, scratch );
    rest_track t    = start_rest( s );
    s.count_matches = true;
    for( uint32 i = 0; i < steps_of( quick ? 2 : rest_seconds_full ); ++i ) {
      step( s, scratch );
      track_rest( t, s );
    }
    std::printf(
      "| %s | %.3f | %.4f | %.3f | %.1f | %.3f | %.3f |\n", kind_name( kind ), drift_mm( t, 0 ),
      jitter_mm( t, 0 ), energy( s.w ) - t.energy_start, matched_percent( s ), contact_ms( s ),
      solver_ms( s )
    );
  }

  void run_pyramid( manifold_kind kind, bool header ) {
    const int rows = quick ? 8 : 20;
    if( header ) {
      char title[64];
      std::snprintf( title, sizeof( title ), "A pyramid of %d rows", rows );
      rest_header( title, " Bottom row: the largest drift among its boxes." );
      std::printf(
        "| manifold, contacts | top drift mm | top jitter mm | bottom row drift mm | energy J | "
        "matched %% | "
        "contacts ms | solver ms |\n|---|---:|---:|---:|---:|---:|---:|---:|\n"
      );
    }
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 256, 4096, kind, arena );
    apply_mode( s );
    scene_pyramid( s, rows, scratch );
    run_steps( s, steps_of( settle_seconds ), scratch );
    rest_track t    = start_rest( s );
    s.count_matches = true;
    for( uint32 i = 0; i < steps_of( quick ? 2 : rest_seconds_full ); ++i ) {
      step( s, scratch );
      track_rest( t, s );
    }
    fp64 bottom = 0;
    for( uint32 i = 1; i < s.watch_count; ++i ) {
      bottom = std::fmax( bottom, drift_mm( t, i ) );
    }
    std::printf(
      "| %s | %.3f | %.4f | %.3f | %.3f | %.1f | %.3f | %.3f |\n", kind_name( kind ),
      drift_mm( t, 0 ), jitter_mm( t, 0 ), bottom, energy( s.w ) - t.energy_start,
      matched_percent( s ), contact_ms( s ), solver_ms( s )
    );
  }

  void run_ratio( manifold_kind kind, fp64 heavy, bool header ) {
    if( header ) {
      rest_header(
        "A light box under a heavy one",
        " Depth: the deepest overlap at the end, light box into the ground and heavy box into "
        "the light one, in mm (the soft contacts hold some overlap), lower is better."
      );
      std::printf(
        "| manifold, contacts | heavy / light | light drift mm | light jitter mm | depth ground mm "
        "| depth "
        "between mm | energy J | solver ms |\n|---|---:|---:|---:|---:|---:|---:|---:|\n"
      );
    }
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 8, 64, kind, arena );
    apply_mode( s );
    scene_ratio( s, heavy, scratch );
    run_steps( s, steps_of( settle_seconds ), scratch );
    rest_track t    = start_rest( s );
    s.count_matches = true;
    for( uint32 i = 0; i < steps_of( quick ? 2 : rest_seconds_full ); ++i ) {
      step( s, scratch );
      track_rest( t, s );
    }
    std::printf(
      "| %s | %.0f | %.3f | %.4f | %.2f | %.2f | %.3f | %.3f |\n", kind_name( kind ), heavy,
      drift_mm( t, 0 ), jitter_mm( t, 0 ), depth_mm( s, 0, s.watch[0] ),
      depth_mm( s, s.watch[0], s.watch[1] ), energy( s.w ) - t.energy_start, solver_ms( s )
    );
  }

  // ---- The chain ----

  void run_chain( manifold_kind kind, fp64 heavy, bool header ) {
    const fp64 seconds = quick ? 3 : 10;
    if( header ) {
      std::printf(
        "\n### A chain of 20 links\n\nCapsules of 1 m joined by ball joints, hanging from a static "
        "anchor, released level so they swing, the last link heavier than the others by the "
        "ratio given, over %.0f s. Gap: the largest distance between joined anchors, in mm, at "
        "its worst over the run and at the end, lower is better. Energy: its change over the "
        "run, in J, as a share of the potential energy it started with (the swing should "
        "lose little).\n\n| manifold, contacts | last / others | worst gap mm | final gap mm | "
        "energy "
        "change %% | solver ms |\n|---|---:|---:|---:|---:|---:|\n",
        seconds
      );
    }
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 32, 256, kind, arena );
    apply_mode( s );
    scene_chain( s, 20, heavy, scratch );
    const fp64 e0 = energy( s.w );
    // the potential energy above the lowest the chain can hang, for the share
    fp64 drop = 0;
    for( uint32 i = 1; i < s.w.count; ++i ) {
      const fp64 m = 1 / s.w.bodies[i].inverse_mass;
      drop += m * 10 * ( fp64( i ) - 0.5 );
    }
    fp64 worst = 0;
    for( uint32 i = 0; i < steps_of( seconds ); ++i ) {
      step( s, scratch );
      worst = std::fmax( worst, joint_gap_mm( s ) );
    }
    std::printf(
      "| %s | %.0f | %.2f | %.2f | %.2f | %.3f |\n", kind_name( kind ), heavy, worst,
      joint_gap_mm( s ), 100 * ( energy( s.w ) - e0 ) / drop, solver_ms( s )
    );
  }

  // ---- The slope ----

  void run_slope( manifold_kind kind, fp64 mu_share, bool header ) {
    const fp64 degrees = 30, seconds = 2;
    const fp64 mu = mu_share * std::tan( degrees * 3.14159265358979323846 / 180 );
    if( header ) {
      std::printf(
        "\n### A box on a slope of 30 degrees\n\nFrom rest, over %.0f s, with friction a share of "
        "tan 30 (above 1 holds, below slides). Slide: how far the box moved down the slope, in "
        "m, against the friction law's distance; off by the difference, lower is better.\n\n"
        "| manifold, contacts | mu / tan 30 | slide m | law m | off m "
        "|\n|---|---:|---:|---:|---:|\n",
        seconds
      );
    }
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 8, 64, kind, arena );
    apply_mode( s );
    scene_slope( s, degrees, mu, seconds, scratch );
    const vec3 p0       = s.w.bodies[s.watch[0]].position;
    const quat tilt     = quat::rotation_z( degrees * 3.14159265358979323846 / 180 );
    const vec3 downhill = rotate( vec3( -1, 0, 0 ), tilt );
    run_steps( s, steps_of( seconds ), scratch );
    const fp64 slide = dot( s.w.bodies[s.watch[0]].position - p0, downhill );
    std::printf(
      "| %s | %.2f | %.4f | %.4f | %.4f |\n", kind_name( kind ), mu_share, slide, s.expected,
      std::fabs( slide - s.expected )
    );
  }

  // ---- The bounce ----

  void run_bounce( manifold_kind kind, bool ball, bool header ) {
    const fp64 e = 0.5;
    if( header ) {
      std::printf(
        "\n### A drop from 2 m, restitution %.1f\n\nThe body's lowest point dropped from 2 m onto "
        "the ground. Bounce: the height its lowest point reaches after the first bounce, in m, "
        "against e^2 times the drop; off by the difference, lower is better.\n\n| manifold, "
        "contacts | "
        "body | bounce m | expected m | off m |\n|---|---|---:|---:|---:|\n",
        e
      );
    }
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 8, 64, kind, arena );
    apply_mode( s );
    scene_bounce( s, ball, e, scratch );
    const body &b       = s.w.bodies[s.watch[0]];
    bool        bounced = false;
    fp64        apex    = 0;
    for( uint32 i = 0; i < steps_of( 3 ); ++i ) {
      const fp64 vy = b.velocity.y;
      step( s, scratch );
      if( !bounced && vy < 0 && b.velocity.y > 0 ) {
        bounced = true;
      }
      if( bounced ) {
        if( b.velocity.y < 0 ) {
          break;
        }
        apex = std::fmax( apex, b.position.y - 0.5 );
      }
    }
    std::printf(
      "| %s | %s | %.4f | %.4f | %.4f |\n", kind_name( kind ), ball ? "ball" : "box", apex,
      s.expected, std::fabs( apex - s.expected )
    );
  }

  // The scenes' names; every other argument is an option.
  const char *scene_names[] = { "stack", "pyramid", "chain", "ratio",
                                "slope", "bounce",  "hulls", "rows" };

  bool is_scene( const char *arg ) {
    for( const char *n : scene_names ) {
      if( std::strcmp( arg, n ) == 0 ) {
        return true;
      }
    }
    return false;
  }

  // Whether the scene runs: named, or no scene named at all.
  bool wants( int argc, char **argv, const char *name ) {
    bool any = false;
    for( int i = 1; i < argc; ++i ) {
      if( is_scene( argv[i] ) ) {
        any = true;
        if( std::strcmp( argv[i], name ) == 0 ) {
          return true;
        }
      }
    }
    return !any;
  }
} // namespace

// "trace <scene>": the stack, frame by frame: the top box's pose and each contact's points
// scene: none for the stack of boxes, a hull kind's number for its stack of hulls, 10 more for
// its row.
void trace_stack( manifold_kind kind, uint32 frames, int scene ) {
  mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ), scratch( 1 << 20, 1 << 20, 1ull << 30 );
  sim                s = make_sim( 16, 256, kind, arena );
  apply_mode( s );
  if( scene < 0 ) {
    scene_stack( s, scratch );
  } else if( scene >= 10 ) {
    scene_hull_row( s, hull_kind( scene - 10 ), 8, arena, scratch );
  } else {
    scene_hull_stack( s, hull_kind( scene ), 5, arena, scratch );
  }
  for( uint32 f = 0; f < frames; ++f ) {
    step( s, scratch );
    const contact_set &cs = s.c[s.current];
    std::printf( "frame %u contacts %u\n", f, cs.count );
    for( uint32 i = 0; i < cs.count; ++i ) {
      const contact_pair &c = cs.items[i];
      std::printf(
        "  %u-%u n (%.3f %.3f %.3f) count %u:", c.a, c.b, c.m.normal.x, c.m.normal.y, c.m.normal.z,
        c.m.count
      );
      for( uint32 k = 0; k < c.m.count; ++k ) {
        const vec3 p = c.m.points[k].point_a;
        std::printf( " (%.3f %.3f %.3f d %.4f)", p.x, p.y, p.z, c.m.points[k].distance );
      }
      std::printf( "\n" );
    }
    for( uint32 i = 1; i < s.w.count; ++i ) {
      const body &b = s.w.bodies[i];
      std::printf(
        "  body %u pos (%.4f %.4f %.4f)\n", i, b.position.x, b.position.y, b.position.z
      );
    }
  }
}

namespace {
  // Hulls stacked (`stack`) or side by side on the ground: the largest drift and jitter among
  // them, so a body that slides or rocks shows.
  void run_hulls( manifold_kind kind, hull_kind hk, bool stack, bool header ) {
    if( header ) {
      rest_header(
        stack ? "Stacks of 5 hulls" : "Rows of 8 hulls on the ground",
        " Drift and jitter: the largest among the hulls."
      );
      std::printf(
        "| hull | manifold, contacts | drift mm | jitter mm | energy J | matched %% | contacts ms "
        "| "
        "solver ms |\n|---|---|---:|---:|---:|---:|---:|---:|\n"
      );
    }
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 16, 256, kind, arena );
    apply_mode( s );
    if( stack ) {
      scene_hull_stack( s, hk, 5, arena, scratch );
    } else {
      scene_hull_row( s, hk, 8, arena, scratch );
    }
    run_steps( s, steps_of( settle_seconds ), scratch );
    rest_track t    = start_rest( s );
    s.count_matches = true;
    for( uint32 i = 0; i < steps_of( quick ? 2 : rest_seconds_full ); ++i ) {
      step( s, scratch );
      track_rest( t, s );
    }
    fp64 drift = 0, jitter = 0;
    for( uint32 i = 0; i < s.watch_count; ++i ) {
      drift  = std::fmax( drift, drift_mm( t, i ) );
      jitter = std::fmax( jitter, jitter_mm( t, i ) );
    }
    std::printf(
      "| %s | %s | %.3f | %.4f | %.3f | %.1f | %.3f | %.3f |\n", hull_kind_name( hk ),
      kind_name( kind ), drift, jitter, energy( s.w ) - t.energy_start, matched_percent( s ),
      contact_ms( s ), solver_ms( s )
    );
  }
} // namespace

int main( int argc, char **argv ) {
  for( int i = 1; i < argc; ++i ) {
    if( std::strcmp( argv[i], "quick" ) == 0 ) {
      quick = true;
    }
    if( std::strcmp( argv[i], "frozen" ) == 0 ) {
      frozen = true;
    }
    if( std::strncmp( argv[i], "substeps=", 9 ) == 0 ) {
      overrides.substeps = uint32( std::atoi( argv[i] + 9 ) );
    }
    if( std::strncmp( argv[i], "hertz=", 6 ) == 0 ) {
      overrides.contact_hertz = std::atof( argv[i] + 6 );
    }
    if( std::strncmp( argv[i], "damping=", 8 ) == 0 ) {
      overrides.contact_damping = std::atof( argv[i] + 8 );
    }
    if( std::strcmp( argv[i], "notwist" ) == 0 ) {
      overrides.twist = false;
    }
    // the manifolds' history options: nohistory, nostill (no pose shortcut), coldquery (no warm
    // contact query), noseed (the cap's warm choice off)
    if( std::strcmp( argv[i], "nohistory" ) == 0 ) {
      use_history = false;
    }
    if( std::strcmp( argv[i], "nostill" ) == 0 ) {
      face_options.still_move = 0;
      cap_options.still_move  = 0;
    }
    if( std::strcmp( argv[i], "coldquery" ) == 0 ) {
      face_options.warm_query = false;
      cap_options.warm_query  = false;
    }
    if( std::strcmp( argv[i], "noseed" ) == 0 ) {
      cap_options.warm_reach = 0;
    }
    // the cap's candidates from the deep part only (cap_candidates_deep)
    // the manifold grown by the whole reach, its margin on top (before 2026-12-21)
    if( std::strcmp( argv[i], "unfit" ) == 0 ) {
      fit_band = false;
    }
    if( std::strcmp( argv[i], "jolt" ) == 0 ) {
      face_options.far_pick = far_pick_jolt;
      cap_options.far_pick  = far_pick_jolt;
    }
    if( std::strcmp( argv[i], "box3d" ) == 0 ) {
      face_options.far_pick = far_pick_box3d;
      cap_options.far_pick  = far_pick_box3d;
    }
    if( std::strcmp( argv[i], "deep" ) == 0 ) {
      cap_options.candidates = cap_candidates_deep;
    }
    if( std::strncmp( argv[i], "deep=", 5 ) == 0 ) {
      cap_options.candidates = cap_candidates_deep;
      cap_options.deep_share = std::atof( argv[i] + 5 );
    }
  }
  if( argc > 2 && std::strcmp( argv[1], "trace" ) == 0 ) {
    trace_stack(
      std::strcmp( argv[2], "cap" ) == 0 ? manifold_kind_cap : manifold_kind_face,
      argc > 3 ? uint32( std::atoi( argv[3] ) ) : 5, argc > 4 ? std::atoi( argv[4] ) : -1
    );
    return 0;
  }
  const manifold_kind kinds[2] = { manifold_kind_face, manifold_kind_cap };
  std::printf(
    "## The soft step\n\nBox3D's soft step at 60 Hz with 4 substeps; contacts at 30 Hz, damping "
    "ratio 10.\n"
  );
  for( int m = 0; m < 2; ++m ) {
    mode = modes[m];
    if( wants( argc, argv, "stack" ) ) {
      for( int k = 0; k < 2; ++k ) {
        run_stack( kinds[k], m == 0 && k == 0 );
      }
    }
    if( wants( argc, argv, "pyramid" ) ) {
      for( int k = 0; k < 2; ++k ) {
        run_pyramid( kinds[k], m == 0 && k == 0 );
      }
    }
    if( wants( argc, argv, "chain" ) ) {
      const fp64 ratios[3] = { 1, 100, 1000 };
      for( int k = 0; k < 2; ++k ) {
        for( int r = 0; r < 3; ++r ) {
          run_chain( kinds[k], ratios[r], m == 0 && k == 0 && r == 0 );
        }
      }
    }
    if( wants( argc, argv, "ratio" ) ) {
      const fp64 ratios[3] = { 1, 100, 1000 };
      for( int k = 0; k < 2; ++k ) {
        for( int r = 0; r < 3; ++r ) {
          run_ratio( kinds[k], ratios[r], m == 0 && k == 0 && r == 0 );
        }
      }
    }
    if( wants( argc, argv, "slope" ) ) {
      const fp64 shares[2] = { 1.1, 0.9 };
      for( int k = 0; k < 2; ++k ) {
        for( int r = 0; r < 2; ++r ) {
          run_slope( kinds[k], shares[r], m == 0 && k == 0 && r == 0 );
        }
      }
    }
    if( wants( argc, argv, "hulls" ) ) {
      // the flat-sided kinds only: a hull on another's curved top falls on any manifold
      for( uint32 h = hull_noisy_box; h < hull_kind_count; ++h ) {
        for( int k = 0; k < 2; ++k ) {
          run_hulls( kinds[k], hull_kind( h ), true, m == 0 && h == hull_noisy_box && k == 0 );
        }
      }
    }
    if( wants( argc, argv, "rows" ) ) {
      for( uint32 h = 0; h < hull_kind_count; ++h ) {
        for( int k = 0; k < 2; ++k ) {
          run_hulls( kinds[k], hull_kind( h ), false, m == 0 && h == 0 && k == 0 );
        }
      }
    }
    if( wants( argc, argv, "bounce" ) ) {
      for( int k = 0; k < 2; ++k ) {
        run_bounce( kinds[k], true, m == 0 && k == 0 );
        run_bounce( kinds[k], false, false );
      }
    }
  }
  return 0;
}
