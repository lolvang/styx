// The solver exploration (styx's solver plan, steps 2 to 4; plans live with the owner): a test
// world split along the solver's components, and on it the soft step of Box2D v3 and Box3D as the
// baseline. Every scene runs with the face manifold and the cap manifold.
//
//   world.h      what the solvers share: bodies, joints, contacts, gravity
//   joints.h     making joints
//   contacts.h   the contact source (every pair, face or cap manifold) and the matching of points
//   soft_step.h  the soft step's rows (contact normals, friction at the centre, twist,
//                restitution, ball joints) and core
//   soft_wide.h  its contacts in SIMD lanes, several pairs at once
//   avbd.h       AVBD's memory, rows and core (solver plan, step 3)
//   avbd_wide.h  its bodies in lanes, several of one colour at once
//   wide.h       doubles and vectors in lanes
//   project.h    overlaps projected apart before AVBD's solve
//   solve_step.h the solvers' calls on the shared world
//   scenes.h     the scenes, and the simulation that steps them
//   chain_truth.h  the exact motion of the hanging chain, to compare the solvers against
//   record.h     the recordings playback.py turns into a page
//   measures.h   drift, jitter, joint gaps, depth, energy, time per step
//
// Arguments (python build.py explore solver ...): a scene's name, basics, stack, pyramid, chain,
// ratio, slope, slide, whirl, roll, hinge, spring, piles, overlap, bounce, hulls (hull stacks) or
// rows (hulls on the ground), runs it alone; none runs them all. "quick" shortens the runs and the
// pyramid (for a smoke test); "soft" or "avbd" runs one solver core only. The other options are
// listed in the README.
#define _CRT_SECURE_NO_WARNINGS // fopen on MSVC
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"

#include "avbd.h"
#include "chain_truth.h"
#include "contacts.h"
#include "measures.h"
#include "record.h"
#include "scenes.h"
#include "soft_step.h"
#include "world.h"

using namespace solver;

namespace {
  bool quick  = false;
  bool frozen = false; // "frozen": the stack's contacts kept from its first frame

  // How contacts keep resting shapes in touch: points within a reach, solved to touching, or to a
  // slop of overlap (Box2D v3's two together). The slop needs the reach too: boxes that fall
  // together touch at a gap of exactly 0, which without it is no contact, so the ones above fell
  // into the first to land, by 0.4 m in a pyramid of 21 rows, and one of 25 blew apart.
  struct contact_mode {
    const char *name;
    fp64        reach, slop;
  };
  const contact_mode modes[2] = {
    { "speculative", speculative, 0 }, { "slop", speculative, linear_slop }
  };
  contact_mode mode = modes[0];

  // Options from the arguments for experiments: substeps=N, hertz=X, damping=X, notwist for the
  // soft step, iterations=N, params=..., post and the rest for AVBD.
  soft_options    overrides;
  avbd_options    avbd_overrides;
  contact_options contact_overrides;
  bool            project_soft = false; // "softproject": overlaps projected before it too

  // The solver cores the run compares, and the one running now.
  const solver_kind solvers[2]   = { solver_soft, solver_avbd };
  int               solver_first = 0, solver_end = 2;
  int    size_scene     = -1; // sizescene=N, one scene of `sizes`
  uint32 manifold_seeds = 20; // the sets of random hulls in the manifolds scene
  solver_kind       solver_now = solver_soft;

  fp64 step_rate   = 60; // rate=N, steps per second
  fp64 reach_given = 0;  // contactreach=X, m, in place of the mode's

  // The manifold of the scenes that run on one only; manifold=face or manifold=cap.
  manifold_kind common_kind = contact_options().kind;

  void apply_mode( sim &s ) {
    const manifold_kind kind = s.contacts.kind;
    s.dt                     = 1 / step_rate;
    s.contacts               = contact_overrides;
    s.contacts.kind          = kind;
    s.contacts.reach         = reach_given > 0 ? reach_given : mode.reach;
    s.solver.kind            = solver_now;
    s.solver.soft            = overrides;
    s.solver.soft.slop       = mode.slop;
    s.solver.avbd            = avbd_overrides;
    s.solver.avbd.slop       = mode.slop;
    s.project_soft           = project_soft;
  }

  // The row's label: the solver, the manifold and the contact mode.
  const char *kind_name( manifold_kind k ) {
    static char buf[64];
    std::snprintf(
      buf, sizeof( buf ), "%s, %s, %s", solver_name( solver_now ),
      k == manifold_kind_cap ? "cap" : "face", mode.name
    );
    return buf;
  }

  uint32 steps_of( fp64 seconds ) { return uint32( seconds * step_rate + 0.5 ); }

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
        "| solver, manifold, contacts | top drift mm | top jitter mm | energy J | matched %% | "
        "contacts ms "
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
        "| solver, manifold, contacts | top drift mm | top jitter mm | bottom row drift mm | "
        "energy J | "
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
        "| solver, manifold, contacts | heavy / light | light drift mm | light jitter mm | depth "
        "ground mm "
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

  int chain_links = 20; // links=N

  void run_chain( manifold_kind kind, fp64 heavy, bool header ) {
    const fp64 seconds = quick ? 3 : 10;
    if( header ) {
      std::printf(
        "\n### A chain of %d links\n\nCapsules of 1 m joined by ball joints, hanging from a static "
        "anchor, released level so they swing, the last link heavier than the others by the "
        "ratio given, over %.0f s. Gap: the largest distance between joined anchors, in mm, at "
        "its worst over the run and at the end, lower is better. Energy: its change over the "
        "run, in J, as a share of the potential energy it started with (the swing should "
        "lose little).\n\n| solver, manifold, contacts | last / others | worst gap mm | final gap "
        "mm | "
        "energy "
        "change %% | solver ms |\n|---|---:|---:|---:|---:|---:|\n",
        chain_links, seconds
      );
    }
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 32, 256, kind, arena );
    apply_mode( s );
    scene_chain( s, chain_links, heavy, scratch );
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

  // ---- The runs the page shows ----

  // One of the page's runs. A level is a budget for the whole step, contacts too, in the mixed
  // scene with 4 lanes: about 0.5 ms (low), 0.8 (middle, AVBD's default) and 1.0 (high). A solver
  // that has nothing at a budget is left out there: AVBD at low, as it takes about 0.75 ms however
  // few its iterations (README, "Three levels of cost").
  struct page_run {
    const char *name;
    solver_kind solver;
    uint32      count; // substeps, or iterations at most; 0 leaves the options' own
    fp64        rate;
    bool        stiffer; // the soft step's springs follow its substep rate (hertz_share 1/8)
    bool        stops;   // AVBD: groups stop early, by the options' tolerances (stopat=X)
  };

  // The first two are the guides to the right motion; free chains have their exact motion instead of
  // the soft step's.
  const page_run page_runs[] = {
    { "fine: soft step at 960 Hz", solver_soft, 4, 960, false, true },
    { "fine: AVBD at 960 Hz", solver_avbd, 10, 960, false, false },
    { "low: soft step", solver_soft, 8, 60, true, true },
    { "middle: soft step", solver_soft, 22, 60, true, true },
    { "middle: AVBD", solver_avbd, 0, 60, false, true },
    { "high: soft step", solver_soft, 32, 60, true, true },
    { "high: AVBD", solver_avbd, 17, 60, false, true },
  };
  const uint32 page_run_count = sizeof( page_runs ) / sizeof( page_runs[0] );

  // Everything set_page_run changes, to put back after the runs.
  struct run_settings {
    solver_kind  solver;
    contact_mode contacts;
    fp64         rate;
    soft_options soft;
    avbd_options avbd;
  };

  run_settings settings_now() {
    return run_settings{ solver_now, mode, step_rate, overrides, avbd_overrides };
  }

  void put_back( const run_settings &s ) {
    solver_now        = s.solver;
    mode              = s.contacts;
    step_rate         = s.rate;
    overrides         = s.soft;
    avbd_overrides    = s.avbd;
  }

  // The run's settings on top of the command line's (`from`).
  void set_page_run( const page_run &r, const run_settings &from ) {
    put_back( from );
    solver_now = r.solver;
    mode       = modes[0];
    step_rate  = r.rate;
    if( r.solver == solver_soft ) {
      overrides.substeps    = r.count > 0 ? r.count : from.soft.substeps;
      overrides.hertz_share = r.stiffer ? 0.125 : from.soft.hertz_share;
    } else {
      avbd_overrides.iterations = r.count > 0 ? r.count : from.avbd.iterations;
      if( !r.stops ) {
        avbd_overrides.stop_at = avbd_overrides.free_stop_at = 0;
      }
    }
  }

  // ---- The chain against its exact motion ----

  struct truth_setup {
    const char *name;
    solver_kind solver;
    fp64        rate;
    uint32      iterations;
    bool        tree, bdf2, energy_momentum;
    fp64 restore;
    uint32 free_iterations;
  };

  // How a run compares with the exact motion, frame by frame at 60 Hz.
  struct truth_score {
    fp64 error[3];  // the mean distance of the links from where they should be, over 1, 2 and 4 s
    fp64 lasts;     // when that distance first passes 5 % of the chain's length, s
    fp64 height;    // mean potential energy over the run
    fp64 swing;     // mean kinetic energy of the centre of mass
    fp64 inner;     // mean of the rest of the kinetic energy
    fp64 last_gain; // the energy's change at the end
  };

  const fp64 truth_seconds = 10;

  // `length` is the most links between the anchor and an end, for the errors' shares.
  truth_score score_of(
    const chain_frame *run, const chain_frame *truth, uint32 links, uint32 length
  ) {
    truth_score  t      = {};
    const uint32 frames = uint32( truth_seconds * 60 + 0.5 );
    const fp64   spans[3] = { 1, 2, 4 };
    t.lasts               = truth_seconds;
    bool passed           = false;
    for( uint32 f = 1; f <= frames; ++f ) {
      fp64 square = 0;
      for( uint32 i = 0; i < links; ++i ) {
        const vec3 d = run[f].centre[i] - truth[f].centre[i];
        square += dot( d, d ) / links;
      }
      const fp64 off = 100 * std::sqrt( square ) / length;
      for( int k = 0; k < 3; ++k ) {
        if( f <= spans[k] * 60 ) {
          t.error[k] += off / ( spans[k] * 60 );
        }
      }
      if( !passed && !( off < 5 ) ) {
        passed  = true;
        t.lasts = f / 60.0;
      }
      t.height += run[f].potential / frames;
      t.swing += run[f].swing / frames;
      t.inner += ( run[f].kinetic - run[f].swing ) / frames;
    }
    t.last_gain =
      run[frames].kinetic + run[frames].potential - run[0].kinetic - run[0].potential;
    return t;
  }

  void truth_row( const char *name, const truth_score &t, fp64 drop, fp64 gap, fp64 ms, bool own ) {
    char gap_text[48] = "- | -";
    if( own ) {
      std::snprintf( gap_text, sizeof( gap_text ), "%.2f | %.3f", gap, ms );
    }
    std::printf(
      "| %s | %.3f | %.3f | %.2f | %.2f | %.1f | %.1f | %.1f | %.2f | %s |\n", name, t.error[0],
      t.error[1], t.error[2], t.lasts, 100 * t.height / drop, 100 * t.swing / drop,
      100 * t.inner / drop, 100 * t.last_gain / drop, gap_text
    );
  }

  // The exact motion's own checks, against results known from elsewhere.
  void run_truth_checks() {
    const fp64 h       = 1 / ( 60.0 * 256 );
    const vec3 release = check_release(), two = check_kept( 2, nullptr, h ),
               ten = check_kept( 10, nullptr, h );
    // three links, then branches of four and three, the last with one of its own
    const uint32 parent[10] = { truth_anchor, 0, 1, 2, 3, 4, 5, 2, 7, 7 };
    const vec3   branched   = check_kept( 10, parent, h );
    std::printf(
      "\n### The exact motion against known results\n\nbar's period / law, less 1: %.2e\n"
      "two bars' release / law, less 1: %.2e, %.2e\nrope's frequency / law, 4, 8, 16, 32 links: "
      "%.6f, %.6f, %.6f, %.6f\nenergy, angular momentum moved, 2 links: %.2e, %.2e; 10 links: "
      "%.2e, %.2e; 10 links with branches: %.2e, %.2e\ntwin branches from a chain twice as heavy "
      "there, radians: %.2e\n",
      check_period( h ) - 1, release.x - 1, release.y - 1, check_rope( 4, h ), check_rope( 8, h ),
      check_rope( 16, h ), check_rope( 32, h ), two.x, two.y, ten.x, ten.y,
      branched.x, branched.y, check_twins( h )
    );
  }

  recorder rec = { nullptr, false, 0, 1, 0, 30, {}, {}, {}, {}, 0, 0 };

  // One of a chain's runs, a frame per 1/60 s: the energy's change in 0.1 % of what the chain can
  // lose, and each link's centre (mm) and angle (1e-4 radians). The caller ends it.
  void record_chain( const char *name, const chain_frame *run, uint32 links, fp64 drop ) {
    std::fprintf( rec.file, "run %s\n", name );
    const uint32 frames = uint32( rec.seconds * 60 + 0.5 ) + 1;
    start_frames( rec, frames, 1 + 3 * links );
    for( uint32 f = 0; f < frames && !rec.clock; ++f ) {
      put(
        rec,
        1000 * ( run[f].kinetic + run[f].potential - run[0].kinetic - run[0].potential ) / drop
      );
      for( uint32 i = 0; i < links; ++i ) {
        put( rec, 1000 * run[f].centre[i].x );
        put( rec, 1000 * run[f].centre[i].y );
        put( rec, 1e4 * std::remainder( run[f].angle[i], 2 * 3.14159265358979323846 ) );
      }
      end_frame( rec );
    }
  }

  // The shape's links as capsules joined by ball joints, its anchor the world's first body.
  void scene_shape( sim &s, const chain_shape &c, mem::arena_ref scratch ) {
    const vec3   start( 0, 25, 0 );
    const uint32 anchor      = add_body( s.w, make_sphere( start, 0.05 ), 0, scratch );
    s.w.bodies[anchor].group = 1;
    vec3 ends[truth_links_most];
    for( uint32 i = 0; i < c.links; ++i ) {
      const uint32 up   = c.parent[i];
      const vec3   from = up == truth_anchor ? start : ends[up];
      const vec3   along( std::cos( c.angle[i] ), std::sin( c.angle[i] ), 0 );
      const quat   turn    = quat::rotation_z( 3.14159265358979323846 / 2 + c.angle[i] );
      const fp64   density = i + 1 == c.links ? 1000 * c.heavy : 1000;
      const uint32 b =
        add_body( s.w, make_segment( from + along * 0.5, turn, 0.4, 0.1 ), density, scratch );
      s.w.bodies[b].group = 1;
      add_joint( s.w, up == truth_anchor ? anchor : anchor + 1 + up, b, from );
      ends[i] = from + along;
    }
  }

  void run_truth( const chain_shape &c ) {
    const bool recording = rec.file != nullptr;
    if( recording && !take_scene( rec ) ) {
      return;
    }
    // the table's runs; default is what avbd.h says. A recording takes the page's instead
    const avbd_options usual;
    const truth_setup  setups[] = {
      { "soft step", solver_soft, 60, 0, false, false, false, 0, 0 },
      { "implicit Euler", solver_avbd, 60, usual.iterations, false, false, false,
        usual.restore, 0 },
      { "default", solver_avbd, 60, usual.iterations, usual.tree_solve, usual.bdf2, false,
        usual.restore, usual.free_iterations },
      { "10 iterations", solver_avbd, 60, 10, usual.tree_solve, usual.bdf2, false,
        usual.restore, 4 },
      { "implicit Euler, 60 x 10", solver_avbd, 60, 10 },
      { "restored, at most 0.05", solver_avbd, 60, 10, false, false, false, 0.05 },
      { "restored, at most 0.2", solver_avbd, 60, 10, false, false, false, 0.2 },
      { "restored, at most 0.4", solver_avbd, 60, 10, false, false, false, 0.4 },
      { "restored, at most 1", solver_avbd, 60, 10, false, false, false, 1 },
      { "BDF2 tree, 60 x 10", solver_avbd, 60, 10, true, true },
      { "same, restored, at most 0.2", solver_avbd, 60, 10, true, true, false, 0.2 },
      { "BDF2 tree, 240 x 3, restored, at most 0.2", solver_avbd, 240, 3, true, true, false, 0.2 },
    };
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    const uint32 frames = uint32( ( recording ? rec.seconds : truth_seconds ) * 60 + 0.5 );
    // the exact motion, then two checks on it: at half the step, and started 0.1 degrees off
    chain_frame *truths[3] = { nullptr, nullptr, nullptr };
    fp64         drop = 0;
    // for a recording at half the step only, and for its times none
    const int exacts = !recording ? 3 : rec.clock ? 0 : 2;
    for( int k = 0; k < exacts; ++k ) {
      sim s = make_sim( 32, 256, common_kind, arena );
      scene_shape( s, c, scratch );
      truth_chain exact = make_truth_chain( s.w, 1, c.parent, c.links, 0 );
      for( uint32 i = 0; i < c.links; ++i ) {
        exact.now.angle[i] = c.angle[i] + ( k == 2 ? 0.1 / 57.29578 : 0 );
      }
      truths[k]     = arena.push_array<chain_frame>( frames + 1 );
      truths[k][0]  = frame_of( exact, -s.w.gravity.y );
      const uint32 n = k == 1 ? 512 : 256;
      for( uint32 f = 1; f <= frames; ++f ) {
        for( uint32 i = 0; i < n; ++i ) {
          step_truth( exact, 1 / ( 60.0 * n ) );
        }
        truths[k][f] = frame_of( exact, -s.w.gravity.y );
      }
      if( k == 0 ) {
        for( uint32 i = 0; i < c.links; ++i ) {
          drop += exact.mass[i] * -s.w.gravity.y * ( c.depth[i] - 0.5 );
        }
      }
    }
    if( recording ) {
      std::fprintf( rec.file, "chain %u %u %.0f %u ", rec.seen - 1, c.links, c.heavy, c.length );
      for( uint32 i = 0; i < c.links; ++i ) {
        std::fprintf( rec.file, "%s%d", i > 0 ? "," : "", int32( c.parent[i] ) );
      }
      std::fprintf( rec.file, " %s\n", c.name != nullptr ? c.name : "" );
      record_chain( "exact", truths[0], c.links, drop );
      // how long the exact motion is sure: until half the step puts the links 1 % elsewhere
      uint32 sure = 0;
      for( bool same = !rec.clock; same && sure < frames; ) {
        fp64 square = 0;
        for( uint32 i = 0; i < c.links; ++i ) {
          const vec3 d = truths[1][sure + 1].centre[i] - truths[0][sure + 1].centre[i];
          square += dot( d, d ) / c.links;
        }
        same = std::sqrt( square ) < 0.01 * c.length;
        sure += same ? 1 : 0;
      }
      std::fprintf( rec.file, "sure %.2f\n", sure / 60.0 );
    }
    if( recording ) {
      // no table
    } else if( c.name == nullptr ) {
      std::printf( "\n### A chain of %u links", c.links );
    } else {
      std::printf( "\n### %s", c.name );
    }
    if( !recording ) {
    std::printf(
      ", the last %.0f times the others, against its exact motion\n\n"
      "| run | error 0-1 s %% | error 0-2 s %% | error 0-4 s %% | within 5 %% for s | height %% | "
      "swing %% | inner %% | energy %% | worst gap mm "
      "| ms per frame |\n|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n",
      c.heavy
    );
    const char *names[3] = {
      "exact", "exact, half the step", "exact, started 0.1 degrees off"
    };
    for( int k = 0; k < 3; ++k ) {
      truth_row( names[k], score_of( truths[k], truths[0], c.links, c.length ), drop, 0, 0, false );
    }
    }
    chain_frame       *run        = arena.push_array<chain_frame>( frames + 1 );
    const run_settings before = settings_now();
    const avbd_options saved  = avbd_overrides;
    const uint32       count  =
      recording ? page_run_count : uint32( sizeof( setups ) / sizeof( setups[0] ) );
    // a recording leaves out the page's fine soft step, as it has the exact motion
    for( uint32 k = recording ? 1 : 0; k < count; ++k ) {
      const char *name = recording ? page_runs[k].name : setups[k].name;
      if( recording ) {
        set_page_run( page_runs[k], before );
      } else {
        const truth_setup &t      = setups[k];
        solver_now                = t.solver;
        step_rate                 = t.rate;
        avbd_overrides            = saved;
        avbd_overrides.iterations = t.iterations > 0 ? t.iterations : saved.iterations;
        const bool stops            = t.iterations == usual.iterations;
        avbd_overrides.stop_at      = stops ? saved.stop_at : 0;
        avbd_overrides.free_stop_at = stops ? saved.free_stop_at : 0;
        avbd_overrides.tree_solve   = t.tree;
        avbd_overrides.bdf2         = t.bdf2;
        avbd_overrides.trapezoid    = t.energy_momentum;
        avbd_overrides.shake = avbd_overrides.shake_average = t.energy_momentum;
        avbd_overrides.restore                              = t.restore;
        avbd_overrides.free_iterations                      = t.free_iterations;
      }
      sim s = make_sim( 32, 256, common_kind, arena );
      apply_mode( s );
      scene_shape( s, c, scratch );
      run[0]     = frame_of( s.w, 0, c.links );
      fp64 worst = 0;
      for( uint32 f = 1; f <= frames; ++f ) {
        for( uint32 i = 0; i < uint32( step_rate / 60 + 0.5 ); ++i ) {
          step( s, scratch );
          if( !rec.clock ) {
            worst = std::fmax( worst, joint_gap_mm( s ) );
          }
        }
        run[f] = frame_of( s.w, 0, c.links );
      }
      if( recording ) {
        record_chain( name, run, c.links, drop );
        end_run( rec, s );
        continue;
      }
      truth_row(
        name, score_of( run, truths[0], c.links, c.length ), drop, worst,
        solver_ms( s ) * step_rate / 60, true
      );
    }
    put_back( before );
  }

  // Chains that branch, and beside each the chain of its length without branches: all level at the
  // start but the second branch, which hangs down (two alike would move as one).
  void run_branches() {
    const fp64 down = -3.14159265358979323846 / 2, ratios[2] = { 1, 100 };
    for( int r = 0; r < 2; ++r ) {
      const uint32 trunks[3] = { 3, 5, 5 }, first[3] = { 3, 5, 5 }, second[3] = { 3, 5, 1 };
      const char  *names[3]  = {
        "3 links, then branches of 3 and 3", "5 links, then branches of 5 and 5",
        "5 links, then branches of 5 and 1"
      };
      for( int k = 0; k < 3; ++k ) {
        chain_shape c      = {};
        c.name             = names[k];
        c.heavy            = ratios[r];
        const uint32 split = add_links( c, truth_anchor, trunks[k], 0 );
        add_links( c, split, first[k], 0 );
        add_links( c, split, second[k], down );
        run_truth( c );
      }
      // every link carries two, 1 + 2 + 4 + 8
      chain_shape c = {};
      c.name        = "4 levels, two links from every end";
      c.heavy       = ratios[r];
      add_links( c, truth_anchor, 1, 0 );
      for( uint32 i = 0; i < 7; ++i ) {
        add_links( c, i, 1, c.angle[i] + 0.5 );
        add_links( c, i, 1, c.angle[i] - 0.7 );
      }
      run_truth( c );
      if( r == 0 ) {
        chain_shape plain = {};
        plain.heavy       = 1;
        add_links( plain, truth_anchor, 6, 0 );
        run_truth( plain );
      }
    }
  }

  // ---- Chains that touch things ----

  bool touch_hinges = false; // touchhinges: the links hinged about z instead of ball joints

  void join_links( sim &s, uint32 a, uint32 b, const vec3 &p ) {
    if( touch_hinges ) {
      add_hinge( s.w, a, b, p, vec3( 0, 0, 1 ), false, 0, 0 );
    } else {
      add_joint( s.w, a, b, p );
    }
  }

  // A chain of 1 m capsules from p along +x, hanging from a static anchor at p or loose; the
  // last link `heavy` times the others' density. Returns the body before its first link.
  uint32 add_chain(
    sim &s, const vec3 &p, int links, fp64 heavy, bool anchored, uint32 group, mem::arena_ref scratch
  ) {
    const quat   level  = quat::rotation_z( 3.14159265358979323846 / 2 );
    const uint32 before = s.w.count - 1;
    uint32       prev   = 0;
    if( anchored ) {
      prev                   = add_body( s.w, make_sphere( p, 0.05 ), 0, scratch );
      s.w.bodies[prev].group = group;
    }
    for( int i = 0; i < links; ++i ) {
      const fp64   density = i == links - 1 ? 1000 * heavy : 1000;
      const vec3   centre  = p + vec3( 0.5 + i, 0, 0 );
      const uint32 b       = add_body( s.w, make_segment( centre, level, 0.4, 0.1 ), density, scratch );
      s.w.bodies[b].group = group;
      if( i > 0 || anchored ) {
        join_links( s, prev, b, p + vec3( i, 0, 0 ) );
      }
      prev = b;
    }
    return anchored ? before + 1 : before;
  }

  // A chain of 1 m capsules, its links along `along` (made unit length) from p, whose links
  // collide with each other except neighbours. Returns the body before its first link.
  uint32 add_folding_chain(
    sim &s, const vec3 &p, const vec3 *along, int links, bool anchored, mem::arena_ref scratch
  ) {
    const uint32 before = s.w.count - 1;
    uint32       prev   = anchored ? add_body( s.w, make_sphere( p, 0.05 ), 0, scratch ) : 0;
    vec3         from   = p;
    for( int i = 0; i < links; ++i ) {
      const vec3   d    = norm( along[i] );
      const vec3   axis = cross( vec3( 0, 1, 0 ), d );
      const quat   q    = len( axis ) > 1e-9 ? turn( axis, std::atan2( len( axis ), d.y ) ) :
                                               quat::identity();
      const uint32 b = add_body( s.w, make_segment( from + d * 0.5, q, 0.4, 0.1 ), 1000, scratch );
      if( i > 0 || anchored ) {
        join_links( s, prev, b, from );
      }
      from = from + d;
      prev = b;
    }
    return anchored ? before + 1 : before;
  }

  struct touch_setup {
    const char *name;
    solver_kind solver;
    uint32      free_iterations;
    bool        tree, bdf2;
    fp64        restore;
    bool        touch_bdf2;
    fp64        impact_speed;
    fp64        rate;
  };

  const uint32 touch_scenes              = 7;
  const char  *touch_names[touch_scenes] = {
    "a stack of 10 beside 4 free chains of 5", "10 links swung into the ground",
    "5 links, the end 20 times heavier, into a stack of 5", "a loose chain of 10 dropped",
    "a hanging chain of 10 folded over itself, its links colliding",
    "a loose chain of 20 dropped on its end into a pile, its links colliding",
    "a chain of 10, 4 links resting on a box and 6 swinging over its edge, its links colliding"
  };

  // One run of a touch scene.
  struct touch_score {
    fp64 gap, last_gap; // mm, the worst and at the end
    fp64 depth;         // the deepest overlap, mm
    fp64 rise;          // the most the energy climbed above an earlier low, % of the start's
    fp64 off;           // scene 0: the first chain's distance from its exact motion, %
    fp64 stack;         // scene 0: how far the top box moved, mm
    fp64 ms;            // solver time per 1/60 s
    fp64 mean;          // the energy's mean over the run, % of the start's
    fp64 end;           // the energy at the end, % of the start's
    fp64 own;           // the share of steps with a contact between two links, %
    fp64 second;        // the share of the links' steps by BDF2, %
    fp64 pushed;        // scene 2: the boxes' most kinetic energy, % of the start's energy
    fp64 fallen;        // scene 2: how many boxes ended at least half a metre lower
    fp64 twisted;       // with hinges: the worst angle between joined axes, degrees
  };

  // take: with a recording, the run's name in the recording, and `bodies` on a scene's first run.
  touch_score run_touch_once(
    uint32 scene, const touch_setup &t, uint32 variant, const char *take = nullptr,
    bool bodies = false
  ) {
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    const avbd_options saved       = avbd_overrides;
    const fp64         saved_rate  = step_rate;
    step_rate                      = t.rate;
    avbd_overrides.touch_bdf2      = t.touch_bdf2;
    avbd_overrides.impact_speed    = t.impact_speed;
    solver_now                     = t.solver;
    avbd_overrides.free_iterations = t.free_iterations;
    avbd_overrides.tree_solve      = t.tree;
    avbd_overrides.bdf2            = t.bdf2;
    avbd_overrides.restore         = t.restore;
    sim s                          = make_sim( 64, 1024, common_kind, arena );
    apply_mode( s );
    avbd_overrides = saved;
    add_ground( s, scratch );
    // the chain's start moves a little from variant to variant
    const vec3 shift( 0.011 * variant, 0.017 * variant, 0 );
    uint32     top = 0, anchor = 0;
    if( scene == 0 || scene == 2 ) {
      for( int i = 0; i < ( scene == 0 ? 10 : 5 ); ++i ) {
        const vec3 centre( scene == 0 ? -10 : 0, 0.5 + i, 0 );
        top = add_body(
          s.w, make_box( centre, quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), 1000, scratch
        );
      }
    }
    switch( scene ) {
      case 0: {
        for( int i = 0; i < 4; ++i ) {
          const uint32 a =
            add_chain( s, vec3( 0, 20, 5 * i ), 5, 1, true, uint32( i + 1 ), scratch );
          anchor = i == 0 ? a : anchor;
        }
      } break;
      case 1: {
        anchor = add_chain( s, vec3( 0, 6, 0 ) + shift, 10, 1, true, 1, scratch );
      } break;
      case 2: {
        anchor = add_chain( s, vec3( 1, 7, 0 ) + shift, 5, 20, true, 1, scratch );
      } break;
      case 3: {
        anchor = add_chain( s, vec3( 0, 3, 0 ) + shift, 10, 1, false, 1, scratch );
      } break;
      case 4: {
        // out 5 links, then back over them, a little askew
        xor_shift::Rng32 rng( 77u + variant );
        vec3             along[10];
        for( int i = 0; i < 10; ++i ) {
          along[i] = ( i < 5 ? vec3( 1, 0, 0 ) : vec3( -1, i == 5 ? 0.5 : 0.0, 0 ) ) +
                     random_unit( rng ) * 0.05;
        }
        anchor = add_folding_chain( s, vec3( 0, 14, 0 ), along, 10, true, scratch );
      } break;
      case 5: {
        xor_shift::Rng32 rng( 177u + variant );
        vec3             along[20];
        for( int i = 0; i < 20; ++i ) {
          along[i] = vec3( 0, 1, 0 ) + random_unit( rng ) * 0.1;
        }
        anchor = add_folding_chain( s, vec3( 0, 1, 0 ), along, 20, false, scratch );
      } break;
      case 6: {
        // released 50 degrees out from hanging, the joint just past the edge
        xor_shift::Rng32 rng( 277u + variant );
        add_body(
          s.w, make_box( vec3( 1.675, 9.5, 0 ), quat::identity(), vec3( 2.175, 0.5, 2 ) ), 0, scratch
        );
        vec3 along[10];
        for( int i = 0; i < 10; ++i ) {
          along[i] = i < 4 ? vec3( 1, 0, 0 ) : vec3( 0.766, -0.643, 0 ) + random_unit( rng ) * 0.02;
        }
        anchor = add_folding_chain( s, vec3( 0, 10.1, 0 ), along, 10, true, scratch );
      } break;
    }
    truth_chain exact = {};
    if( scene == 0 ) {
      exact = make_truth_chain( s.w, anchor + 1, nullptr, 5, 0 );
    }
    touch_score  score = {};
    const fp64   e0    = energy( s.w );
    fp64         low   = e0;
    vec3         place( 0, 0, 0 );
    const uint32 total = steps_of( take != nullptr ? rec.seconds : 10 );
    const uint32 every = uint32( step_rate / 60 + 0.5 ); // steps per recorded frame
    if( take != nullptr ) {
      if( bodies ) {
        record_bodies( rec, s );
      }
      std::fprintf( rec.file, "run %s\n", take );
      start_frames( rec, total / every + 1, frame_values( s ) );
      record_frame( rec, s, e0, nullptr );
    }
    for( uint32 f = 1; f <= total; ++f ) {
      step( s, scratch );
      if( take != nullptr ) {
        if( f % every == 0 ) {
          record_frame( rec, s, e0, nullptr );
        }
        continue;
      }
      const fp64 e          = energy( s.w );
      low                   = std::fmin( low, e );
      score.rise            = std::fmax( score.rise, 100 * ( e - low ) / e0 );
      score.gap             = std::fmax( score.gap, joint_gap_mm( s ) );
      score.mean += 100 * e / e0 / total;
      if( scene == 2 ) {
        fp64 kinetic = 0, fallen = 0;
        for( uint32 i = 1; i <= 5; ++i ) {
          const body &b = s.w.bodies[i];
          kinetic += 0.5 * dot( b.velocity, b.velocity ) / b.inverse_mass + turning_energy( b );
          fallen += b.position.y < fp64( i ) - 1 ? 1 : 0;
        }
        score.pushed = std::fmax( score.pushed, 100 * kinetic / e0 );
        score.fallen = fallen;
      }
      score.twisted = std::fmax( score.twisted, hinge_error_deg( s ).misaligned );
      const contact_set &cs = s.w.contacts;
      bool               own = false;
      for( uint32 i = 0; i < cs.count && f > steps_of( 0.1 ); ++i ) {
        score.depth = std::fmax( score.depth, depth_mm( s, cs.items[i].a, cs.items[i].b ) );
        own         = own || ( cs.items[i].a > anchor && cs.items[i].b > anchor );
      }
      score.own += own ? 100.0 / total : 0;
      if( scene == 0 && f <= steps_of( 4 ) ) {
        for( int k = 0; k < 256; ++k ) {
          step_truth( exact, s.dt / 256 );
        }
        const chain_frame should = frame_of( exact, 10 ), is = frame_of( s.w, anchor, 5 );
        fp64              square = 0;
        for( uint32 i = 0; i < 5; ++i ) {
          const vec3 d = is.centre[i] - should.centre[i];
          square += dot( d, d ) / 5;
        }
        score.off += 100 * std::sqrt( square ) / 5 / steps_of( 4 );
      }
      if( scene == 0 && f == steps_of( 2 ) ) {
        place = s.w.bodies[top].position;
      }
    }
    if( take != nullptr ) {
      end_run( rec, s );
    }
    if( scene == 0 ) {
      score.stack = 1000 * len( s.w.bodies[top].position - place );
    }
    score.last_gap = joint_gap_mm( s );
    score.ms       = solver_ms( s ) * step_rate / 60;
    score.end      = 100 * energy( s.w ) / e0;
    const avbd_state &as = s.avbd_carried;
    score.second = as.jointed_steps > 0 ? 100.0 * fp64( as.second_steps ) / as.jointed_steps : 0;
    step_rate    = saved_rate;
    return score;
  }

  int    touch_only  = -1; // touchscene=N, one of the scenes
  uint32 touch_start = 0;  // touchstart=N, the start recorded

  // record=FILE with touch: one start of each scene, for playback.py.
  void record_touch() {
    const run_settings before = settings_now();
    const bool         hinges = touch_hinges;
    for( uint32 scene = 0; scene <= touch_scenes; ++scene ) {
      if( ( touch_only >= 0 && int( scene ) != touch_only ) || !take_scene( rec ) ) {
        continue;
      }
      // the last one: the pile again, its links joined by hinges, from a start where AVBD without
      // projected joints gains energy without the chain leaving the view at once
      touch_hinges      = scene == touch_scenes;
      const uint32 from = touch_hinges ? 5 : scene;
      std::fprintf(
        rec.file, "scene %u Chains touching things|%s%s\n", rec.seen - 1, touch_names[from],
        touch_hinges ? ", joined by hinges" : ""
      );
      const uint32 start = touch_start + ( touch_hinges ? 10 : 0 );
      bool         first = true;
      for( const page_run &r : page_runs ) {
        set_page_run( r, before );
        const avbd_options &o = avbd_overrides;
        const touch_setup   t = { r.name,    r.solver,     o.free_iterations, o.tree_solve, o.bdf2,
                                  o.restore, o.touch_bdf2, o.impact_speed,    r.rate };
        run_touch_once( from, t, start, r.name, first );
        first = false;
      }
    }
    put_back( before );
    touch_hinges = hinges;
  }

  void run_touch() {
    const touch_setup setups[] = {
      { "soft step", solver_soft, 0, false, false, 0, false, 0, 60 },
      { "implicit Euler", solver_avbd, 0, false, false, 0.2, false, 0, 60 },
      { "free 4, touching by the sweep", solver_avbd, 4, false, false, 0.2, false, 0, 60 },
      { "free 4, touching by tree solve", solver_avbd, 4, true, false, 0.2, false, 0, 60 },
      { "same, BDF2 but at impacts over 0.25 m/s", solver_avbd, 4, true, false, 0.2, true, 0.25, 60 },
      { "same, over 0.5 m/s", solver_avbd, 4, true, false, 0.2, true, 0.5, 60 },
      { "same, over 1 m/s", solver_avbd, 4, true, false, 0.2, true, 1, 60 },
      { "same, no impact test", solver_avbd, 4, true, false, 0.2, true, 1e9, 60 },
      { "fine: soft step at 960 Hz", solver_soft, 0, false, false, 0, false, 0, 960 },
      { "fine: tree solve, BDF2 at 960 Hz", solver_avbd, 4, true, false, 0.2, true, 0.5, 960 },
    };
    const uint32 variants = 24;
    std::printf(
      "\n### Chains that touch things\n\nOver 10 s, from %u starts a little apart (the first scene "
      "from one): the mean over the starts, and the worst of them where it says most. Gap: the "
      "joints' largest over the run, in mm, and at its end. Depth: the deepest overlap of any "
      "contact after 0.1 s, in mm. Rise: the most the energy climbed above an earlier low, in %% of "
      "what it started with (nothing here adds energy). Free: 4 is free_iterations, for the trees "
      "that touch nothing. Lower is better for all these. Energy mean and end: over the run and at "
      "its end, in %% of the start's, best close to the fine rows. Own: the share of steps with a "
      "contact between two of the chain's links; BDF2: the share of the links' steps it took, %%. "
      "Solver ms is per 1/60 s of motion.\n",
      variants
    );
    for( uint32 scene = 0; scene < touch_scenes; ++scene ) {
      if( touch_only >= 0 && int( scene ) != touch_only ) {
        continue;
      }
      std::printf(
        "\n%s\n\n| setup | gap mm | most | end gap mm | depth mm | most | rise %% | most | energy "
        "mean %% | end %% | own %% | BDF2 %% | solver ms "
        "|\n|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n",
        touch_names[scene]
      );
      for( const touch_setup &t : setups ) {
        if( quick && t.rate > 60 ) {
          continue;
        }
        const uint32 runs = scene == 0 ? 1 : variants;
        touch_score  mean = {}, most = {};
        for( uint32 v = 0; v < runs; ++v ) {
          const touch_score r = run_touch_once( scene, t, v );
          mean.gap += r.gap / runs;
          mean.last_gap += r.last_gap / runs;
          mean.depth += r.depth / runs;
          mean.rise += r.rise / runs;
          mean.ms += r.ms / runs;
          mean.off += r.off / runs;
          mean.stack += r.stack / runs;
          mean.mean += r.mean / runs;
          mean.end += r.end / runs;
          mean.own += r.own / runs;
          mean.pushed += r.pushed / runs;
          mean.fallen += r.fallen / runs;
          mean.twisted += r.twisted / runs;
          mean.second += r.second / runs;
          most.gap   = std::fmax( most.gap, r.gap );
          most.depth = std::fmax( most.depth, r.depth );
          most.rise  = std::fmax( most.rise, r.rise );
        }
        std::printf(
          "| %s | %.1f | %.1f | %.2f | %.1f | %.1f | %.2f | %.2f | %.2f | %.2f | %.0f | %.0f | %.3f |", t.name, mean.gap,
          most.gap, mean.last_gap, mean.depth, most.depth, mean.rise, most.rise,
          mean.mean, mean.end, mean.own, mean.second, mean.ms
        );
        if( scene == 0 ) {
          std::printf( " chain off %.2f %%, stack moved %.3f mm |", mean.off, mean.stack );
        }
        if( scene == 2 ) {
          std::printf(
            " boxes' most energy %.2f %%, %.1f of 5 fell |", mean.pushed, mean.fallen
          );
        }
        if( touch_hinges ) {
          std::printf( " hinge axes %.2f degrees apart |", mean.twisted );
        }
        std::printf( "\n" );
      }
    }
  }

  // ---- Everything at once ----

  // The kinds of things in the mixed scene, each the bodies from `from` to before `to`. Easy ones
  // are bodies alone or joint trees that touch nothing; in hard ones many bodies interact.
  struct mixed_zone {
    const char *name;
    bool        hard;
    uint32      from, to;
  };

  const uint32 mixed_bodies = 560, mixed_contacts = 8192;

  mixed_zone mixed_zones[32];
  uint32     mixed_zone_count = 0;

  // Names the bodies added since the last call.
  void end_zone( const sim &s, const char *name, bool hard ) {
    const uint32 from = mixed_zone_count > 0 ? mixed_zones[mixed_zone_count - 1].to : 1;
    mixed_zones[mixed_zone_count++] = mixed_zone{ name, hard, from, s.w.count };
  }

  uint32 add_cube( sim &s, const vec3 &p, fp64 density, mem::arena_ref scratch ) {
    return add_body(
      s.w, make_box( p, quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), density, scratch
    );
  }

  // A hull of the kind on its stable face, `up` above the ground.
  uint32 add_hull(
    sim &s, hull_kind k, uint32 seed, fp64 x, fp64 up, fp64 z, mem::arena_ref arena,
    mem::arena_ref scratch
  ) {
    const hull_data *h  = make_kind_hull( k, seed, arena, scratch );
    const quat       q  = resting_turn( h, 0.7 * seed );
    const hull_span  sp = span_of( h, q );
    return add_body( s.w, make_hull( vec3( x, up - sp.low, z ), q, h ), 1000, scratch );
  }

  // Every constraint the solvers have in one world: contacts of all the shapes with friction,
  // twist, rolling and restitution, ball joints, hinges with and without limits, and springs, on
  // bodies alone, in piles and in chains, far enough apart that most groups stay separate.
  void scene_mixed( sim &s, mem::arena_ref arena, mem::arena_ref scratch ) {
    const fp64 pi    = 3.14159265358979323846;
    mixed_zone_count = 0;
    add_ground( s, scratch );
    for( int i = 0; i < 100; ++i ) {
      add_cube( s, vec3( -45 + 2 * ( i % 10 ), 0.5, -45 + 2 * ( i / 10 ) ), 1000, scratch );
    }
    end_zone( s, "100 boxes, each alone", false );
    for( int i = 0; i < 20; ++i ) {
      add_hull(
        s, hull_kind( i % hull_kind_count ), uint32( 100 + i ), -20 + 1.8 * ( i % 10 ), 0.01,
        -45 + 2 * ( i / 10 ), arena, scratch
      );
    }
    end_zone( s, "20 hulls, each alone", false );
    for( int i = 0; i < 8; ++i ) {
      const uint32 b =
        add_body( s.w, make_ball( vec3( -45, 0.5, 30 + 2 * i ), i % 2 == 1 ), 1000, scratch );
      const fp64 speed               = 2 + 0.25 * i;
      s.w.bodies[b].velocity         = vec3( speed, 0, 0 );
      s.w.bodies[b].angular_velocity = vec3( 0, 0, -speed / 0.5 );
    }
    end_zone( s, "8 balls rolling", false );
    for( int i = 0; i < 8; ++i ) {
      const bool   spins = i >= 4;
      const uint32 b     = add_cube(
        s, vec3( spins ? -53 + 2 * i : -45, 0.5, spins ? 16 : 20 + 2 * i ), 1000, scratch
      );
      s.w.bodies[b].friction = 0.15; // 0.3 with the ground's 0.6
      if( spins ) {
        s.w.bodies[b].angular_velocity = vec3( 0, 10, 0 );
      } else {
        s.w.bodies[b].velocity = vec3( 10, 0, 0 );
      }
    }
    end_zone( s, "4 boxes sliding, 4 spinning", false );
    {
      const quat tilt = quat::rotation_z( pi / 6 );
      const vec3 centre( 30, 4, -40 ), n = rotate( vec3( 0, 1, 0 ), tilt );
      add_body( s.w, make_box( centre - n * 0.5, tilt, vec3( 6, 0.5, 5 ) ), 0, scratch );
      for( int i = 0; i < 4; ++i ) {
        const uint32 b = add_body(
          s.w,
          make_box( centre + n * 0.5 + vec3( 0, 0, 2 * i - 3 ), tilt, vec3( 0.5, 0.5, 0.5 ) ), 1000,
          scratch
        );
        // 0.58 holds on 30 degrees
        const fp64 mu          = i % 2 == 0 ? 0.65 : 0.5;
        s.w.bodies[b].friction = mu * mu / 0.6;
      }
    }
    end_zone( s, "4 boxes on a slope, 2 of them sliding", false );
    for( int i = 0; i < 8; ++i ) {
      const vec3   p( -20 + 2 * i, 2.5, -38 );
      const uint32 b = i % 2 == 0 ? add_body( s.w, make_sphere( p, 0.5 ), 1000, scratch ) :
                                    add_cube( s, p, 1000, scratch );
      s.w.bodies[b].restitution = 0.5;
    }
    end_zone( s, "4 balls and 4 boxes bouncing", false );
    add_chain( s, vec3( -30, 14, -10 ), 10, 10, true, 1, scratch );
    end_zone( s, "a chain of 10 swinging free", false );
    for( int i = 0; i < 4; ++i ) {
      const vec3   p( -10 + 3 * i, 5, -30 );
      const uint32 post = add_body( s.w, make_sphere( p, 0.05 ), 0, scratch );
      const uint32 bar  = add_body(
        s.w, make_box( p + vec3( 0.5, 0, 0 ), quat::identity(), vec3( 0.5, 0.1, 0.1 ) ), 1000,
        scratch
      );
      s.w.bodies[post].group = s.w.bodies[bar].group = 2;
      add_hinge( s.w, post, bar, p, vec3( 0, 0, 1 ), i >= 2, -pi / 3, pi );
    }
    end_zone( s, "4 bars on hinges, 2 of them with stops", false );
    {
      const vec3 p( 5, 3, -26 );
      uint32     prev          = add_body( s.w, make_sphere( p, 0.05 ), 0, scratch );
      s.w.bodies[prev].group = 3;
      for( int i = 0; i < 4; ++i ) {
        const uint32 b = add_body(
          s.w, make_box( p + vec3( 0.5 + i, 0, 0 ), quat::identity(), vec3( 0.5, 1, 0.05 ) ), 1000,
          scratch
        );
        s.w.bodies[b].group = 3;
        add_hinge( s.w, prev, b, p + vec3( i, 0, 0 ), vec3( 0, 1, 0 ), true, -pi / 4, pi / 4 );
        prev = b;
      }
      s.w.bodies[prev].velocity = vec3( 0, 0, 3 );
    }
    end_zone( s, "a door of 4 panels, each with stops", false );
    for( int i = 0; i < 4; ++i ) {
      const vec3   p( 12 + 2 * i, 10, -32 );
      const uint32 post      = add_body( s.w, make_sphere( p, 0.05 ), 0, scratch );
      const uint32 ball      = add_body( s.w, make_sphere( p, 0.25 ), 1000, scratch );
      s.w.bodies[post].group = s.w.bodies[ball].group = 4;
      add_spring( s.w, post, ball, p, i < 2 ? 1 : 5, i % 2 == 0 ? 0.1 : 0.5 );
    }
    end_zone( s, "4 balls on springs", false );
    {
      const vec3 p( 14, 14, -20 );
      const quat level         = quat::rotation_z( pi / 2 );
      uint32     prev          = add_body( s.w, make_sphere( p, 0.05 ), 0, scratch );
      s.w.bodies[prev].group = 5;
      for( int i = 0; i < 8; ++i ) {
        const uint32 b = add_body(
          s.w, make_segment( p + vec3( 0.5 + i, 0, 0 ), level, 0.4, 0.1 ), 1000, scratch
        );
        s.w.bodies[b].group = 5;
        add_spring( s.w, prev, b, p + vec3( i, 0, 0 ), 30, 1 );
        prev = b;
      }
    }
    end_zone( s, "a chain of 8 joined by springs", false );
    for( int r = 0; r < 12; ++r ) {
      for( int k = 0; k < 12 - r; ++k ) {
        add_cube( s, vec3( k - ( 11 - r ) * 0.5, 0.5 + r, 0 ), 1000, scratch );
      }
    }
    end_zone( s, "a pyramid of 12 rows", true );
    for( int i = 0; i < 30; ++i ) {
      add_cube( s, vec3( 15 + 3 * ( i / 10 ), 0.5 + i % 10, 0 ), 1000, scratch );
    }
    end_zone( s, "3 stacks of 10", true );
    add_cube( s, vec3( 28, 0.5, 0 ), 1000, scratch );
    add_cube( s, vec3( 28, 1.5, 0 ), 100000, scratch );
    end_zone( s, "a box 100 times heavier on a light one", true );
    for( int i = 0; i < 5; ++i ) {
      add_cube( s, vec3( 30, 0.5 + i, 10 ), 1000, scratch );
    }
    add_chain( s, vec3( 31, 7, 10 ), 5, 20, true, 6, scratch );
    end_zone( s, "a chain swung into a stack of 5", true );
    {
      xor_shift::Rng32 rng( 177u );
      vec3             along[12];
      for( int i = 0; i < 12; ++i ) {
        along[i] = vec3( 0, 1, 0 ) + random_unit( rng ) * 0.1;
      }
      add_folding_chain( s, vec3( 15, 1, 30 ), along, 12, false, scratch );
    }
    end_zone( s, "a chain of 12 dropped into a pile", true );
    {
      const bool hinges = touch_hinges;
      touch_hinges      = true;
      add_chain( s, vec3( 32, 6, -10 ), 10, 1, true, 7, scratch );
      touch_hinges = hinges;
    }
    end_zone( s, "a chain of 10 on hinges swung into the ground", true );
    {
      xor_shift::Rng32 rng( 77u );
      for( int i = 0; i < 64; ++i ) {
        const fp64 x = -22 + 1.05 * ( i % 4 ) + rng.drand( -0.02, 0.02 );
        const fp64 z = 4 + 1.05 * ( i / 4 % 4 ) + rng.drand( -0.02, 0.02 );
        const fp64 y = 0.3 + 1.2 * ( i / 16 );
        switch( i % 7 ) {
          case 0:
          case 1: {
            add_cube( s, vec3( x, y + 0.5, z ), 1000, scratch );
          } break;
          case 2: {
            add_body( s.w, make_ball( vec3( x, y + 0.5, z ), i % 2 == 0 ), 1000, scratch );
          } break;
          default: {
            add_hull(
              s, hull_kind( i % hull_kind_count ), uint32( 200 + i ), x, y, z, arena, scratch
            );
          } break;
        }
      }
    }
    end_zone( s, "a heap of 64 boxes, balls and hulls dropped", true );
  }

  // What a run of the mixed scene did, per zone and in all.
  struct mixed_run {
    fp64  ms, contacts;      // ms per step, the solver's and the contacts', of the fastest run
    fp64  iterations[33];    // per step and moving body, the last one over all bodies
    fp64  creep[32];         // how far the zone's bodies moved at most after 6 s, mm
    fp64  depth, gap;        // the deepest overlap and widest joint gap after 6 s, mm
    vec3 *at;                // each body's place, frame by frame
  };

  const fp64 mixed_seconds = 10, mixed_rest = 6;

  // joint_gap_mm without the springs, which are meant to stretch.
  fp64 stiff_gap_mm( const sim &s ) {
    fp64 most = 0;
    for( uint32 i = 0; i < s.w.joints.count; ++i ) {
      const joint &j = s.w.joints.items[i];
      const body  &a = s.w.bodies[j.a];
      const body  &b = s.w.bodies[j.b];
      if( j.hertz == 0 ) {
        const vec3 at_a = a.position + rotate( j.local_a, a.rotation );
        const vec3 at_b = b.position + rotate( j.local_b, b.rotation );
        most            = std::fmax( most, 1000 * len( at_a - at_b ) );
      }
    }
    return most;
  }

  mixed_run run_mixed_once( const page_run &run, uint32 times, mem::growing_arena &keep ) {
    const run_settings before = settings_now();
    set_page_run( run, before );
    const uint32 total        = steps_of( mixed_seconds );
    mixed_run    r            = {};
    r.at                      = keep.push_array<vec3>( usize( total ) * mixed_bodies );
    for( uint32 n = 0; n < times; ++n ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
        scratch( 1 << 20, 1 << 20, 1ull << 30 );
      sim s = make_sim( mixed_bodies, mixed_contacts, common_kind, arena );
      apply_mode( s );
      scene_mixed( s, arena, scratch );
      for( uint32 z = 0; z < 32; ++z ) {
        r.creep[z] = 0;
      }
      r.depth = r.gap = 0;
      const vec3 *rest = r.at + usize( steps_of( mixed_rest ) - 1 ) * mixed_bodies;
      for( uint32 f = 0; f < total; ++f ) {
        step( s, scratch );
        for( uint32 i = 0; i < s.w.count; ++i ) {
          r.at[usize( f ) * mixed_bodies + i] = s.w.bodies[i].position;
        }
        if( f < steps_of( mixed_rest ) ) {
          continue;
        }
        r.gap                 = std::fmax( r.gap, stiff_gap_mm( s ) );
        const contact_set &cs = s.w.contacts;
        for( uint32 i = 0; i < cs.count; ++i ) {
          r.depth = std::fmax( r.depth, depth_mm( s, cs.items[i].a, cs.items[i].b ) );
        }
        for( uint32 z = 0; z < mixed_zone_count; ++z ) {
          for( uint32 i = mixed_zones[z].from; i < mixed_zones[z].to; ++i ) {
            r.creep[z] = std::fmax( r.creep[z], 1000 * len( s.w.bodies[i].position - rest[i] ) );
          }
        }
      }
      if( n == 0 || solver_ms( s ) + contact_ms( s ) < r.ms + r.contacts ) {
        r.ms       = solver_ms( s );
        r.contacts = contact_ms( s );
      }
      fp64 all   = 0, bodies = 0;
      for( uint32 z = 0; z < mixed_zone_count; ++z ) {
        fp64 sum = 0, moving = 0;
        for( uint32 i = mixed_zones[z].from; i < mixed_zones[z].to; ++i ) {
          sum += fp64( s.avbd_carried.bodies[i].solves ) / total;
          moving += is_static( s.w.bodies[i] ) ? 0 : 1;
        }
        r.iterations[z] = sum / moving;
        all += sum;
        bodies += moving;
      }
      r.iterations[mixed_zone_count] = all / bodies;
    }
    put_back( before );
    return r;
  }

  // The page's levels in the mixed scene, and what stopping early changes.
  void run_mixed() {
    struct mixed_setup {
      page_run run;
      uint32   like; // the setup with the same cap that never stops early; itself for no comparison
    };
    const mixed_setup setups[] = {
      { page_runs[2], 0 },
      { page_runs[3], 1 },
      { page_runs[4], 5 },
      { page_runs[5], 3 },
      { page_runs[6], 6 },
      { { "middle: AVBD, never stops", solver_avbd, 0, 60, false, false }, 5 },
      { { "high: AVBD, never stops", solver_avbd, 17, 60, false, false }, 6 },
    };
    const uint32       count = sizeof( setups ) / sizeof( setups[0] );
    mixed_run          runs[count];
    mem::growing_arena keep( 1 << 20, 1 << 20, 1ull << 32 );
    for( uint32 k = 0; k < count; ++k ) {
      runs[k] = run_mixed_once( setups[k].run, quick ? 1 : 3, keep );
    }
    const uint32 total = steps_of( mixed_seconds );
    std::printf(
      "\n### Everything at once\n\n%u things of every kind in one world for %.0f s: the two "
      "solvers at three levels of cost, and AVBD's groups of touching bodies stopping early or "
      "not. "
      "Solver, contacts and whole: ms per step, from the fastest of %u runs. "
      "Iterations: per moving body and step. Overlap, "
      "joint gap: the largest after %.0f s, mm. Easy, hard moved: the mean distance over the run "
      "between the bodies here and with the same cap and no early stop, mm. Lower is better.\n\n"
      "| run | solver ms | contacts ms | whole ms | iterations used | overlap mm | "
      "joint gap mm | easy moved mm | hard moved mm |\n|---|---:|---:|---:|---:|---:|---:|---:|---:|\n",
      mixed_zones[mixed_zone_count - 1].to - 1, mixed_seconds, quick ? 1 : 3, mixed_rest
    );
    for( uint32 k = 0; k < count; ++k ) {
      const mixed_run &r = runs[k], &like = runs[setups[k].like];
      fp64             off[2] = { 0, 0 }, bodies[2] = { 0, 0 };
      for( uint32 z = 0; z < mixed_zone_count; ++z ) {
        const mixed_zone &q = mixed_zones[z];
        bodies[q.hard] += fp64( q.to - q.from ) * total;
        for( uint32 f = 0; f < total; ++f ) {
          for( uint32 i = q.from; i < q.to; ++i ) {
            const usize at = usize( f ) * mixed_bodies + i;
            off[q.hard] += 1000 * len( r.at[at] - like.at[at] );
          }
        }
      }
      std::printf(
        "| %s | %.3f | %.3f | %.3f | %.2f | %.2f | %.2f |", setups[k].run.name, r.ms, r.contacts,
        r.ms + r.contacts, r.iterations[mixed_zone_count], r.depth, r.gap
      );
      if( setups[k].like == k ) {
        std::printf( " - | - |\n" );
      } else {
        std::printf( " %.3f | %.3f |\n", off[0] / bodies[0], off[1] / bodies[1] );
      }
    }
    for( uint32 table = 0; table < 2; ++table ) {
      std::printf(
        table == 0 ? "\nIterations used per body and step.\n\n| group |" :
                     "\nHow far a body of the group moved at most after 6 s, mm (0 is best for what "
                     "should lie still).\n\n| group |"
      );
      for( uint32 k = 1 - table; k < count; ++k ) {
        std::printf( " %s |", setups[k].run.name );
      }
      std::printf( "\n|---|" );
      for( uint32 k = 1 - table; k < count; ++k ) {
        std::printf( "---:|" );
      }
      std::printf( "\n" );
      for( uint32 z = 0; z < mixed_zone_count; ++z ) {
        std::printf( "| %s |", mixed_zones[z].name );
        for( uint32 k = 1 - table; k < count; ++k ) {
          std::printf( " %.3g |", table == 0 ? runs[k].iterations[z] : runs[k].creep[z] );
        }
        std::printf( "\n" );
      }
    }
  }

  // ---- Hinges ----

  void run_pendulum( manifold_kind kind, bool header ) {
    const fp64 seconds = quick ? 3 : 10, deg = 180 / 3.14159265358979323846;
    if( header ) {
      std::printf(
        "\n### Hinges: pendulums and a door\n\nPendulum: a bar of 1 m hinged at one end, "
        "released level, swinging freely (free) or down into a stop at -60 degrees (stop; it "
        "hangs at -90 without one). Door: four panels of 1 m by 2 m hinged in a row to a post "
        "about vertical axes, each hinge held within +-45 degrees, the last panel pushed at 3 "
        "m/s; gravity loads the hinges across their axes. Over %.0f s. Misaligned: the largest "
        "angle between a hinge's two axes, in degrees; past: how far an angle went beyond its "
        "limit, in degrees, worst over the run and at the end; gap: the anchors' largest "
        "distance, in mm; sag: how far the door's free end dropped, in mm; energy: the free "
        "pendulum's change over the run, in %% of the potential energy it can lose (a hinge "
        "does no work); end: the last hinge's angle at the end, in degrees (the stop should "
        "hold it at -60). Lower is better but for end.\n\n| solver, scene | misaligned deg | "
        "worst past deg | final past deg | gap mm | sag mm | energy %% | end deg | solver ms "
        "|\n|---|---:|---:|---:|---:|---:|---:|---:|---:|\n",
        seconds
      );
    }
    const char *names[3] = { "free pendulum", "pendulum on a stop", "door" };
    for( int scene = 0; scene < 3; ++scene ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
        scratch( 1 << 20, 1 << 20, 1ull << 30 );
      sim s = make_sim( 16, 64, kind, arena );
      apply_mode( s );
      if( scene == 2 ) {
        scene_door( s, 4, 45, 3, scratch );
      } else {
        scene_pendulum( s, scene == 0 ? 0 : 60, scratch );
      }
      const fp64 y0 = s.w.bodies[s.watch[0]].position.y, e0 = energy( s.w );
      fp64       misaligned = 0, past = 0, gap = 0, sag = 0;
      for( uint32 i = 0; i < steps_of( seconds ); ++i ) {
        step( s, scratch );
        const hinge_error e = hinge_error_deg( s );
        misaligned          = std::fmax( misaligned, e.misaligned );
        past                = std::fmax( past, e.past );
        gap                 = std::fmax( gap, joint_gap_mm( s ) );
        sag                 = std::fmax( sag, 1000 * ( y0 - s.w.bodies[s.watch[0]].position.y ) );
      }
      char sag_text[32] = "-", energy_text[32] = "-";
      if( scene == 2 ) {
        std::snprintf( sag_text, sizeof( sag_text ), "%.2f", sag );
      }
      if( scene == 0 ) {
        // the bar's centre can drop 0.5 m below the hinge
        const fp64 drop = 10 * 0.5 / s.w.bodies[s.watch[0]].inverse_mass;
        std::snprintf(
          energy_text, sizeof( energy_text ), "%.2f", 100 * ( energy( s.w ) - e0 ) / drop
        );
      }
      std::printf(
        "| %s, %s | %.3f | %.3f | %.3f | %.3f | %s | %s | %.2f | %.3f |\n",
        solver_name( solver_now ), names[scene], misaligned, past, hinge_error_deg( s ).past, gap,
        sag_text, energy_text, hinge_angle( s.w, s.w.joints.items[s.w.joints.count - 1] ) * deg, solver_ms( s )
      );
    }
  }

  // ---- Springs ----

  void run_spring( manifold_kind kind, bool header ) {
    const fp64 seconds = quick ? 3 : 10, pi = 3.14159265358979323846;
    if( header ) {
      std::printf(
        "\n### Springs\n\nA ball hung from a static anchor by a spring (a soft ball joint), "
        "released at rest at the anchor so it drops and rings, over %.0f s. Period: the time "
        "between its upper peaks against the law's 2 pi / (w sqrt(1 - z^2)), as measured / law, "
        "1 is right; decay: the peak's ratio per period against the law's exp(-z w T), as "
        "measured / law, 1 is right (below 1 damps too much); rest: how far it ends from g / "
        "w^2 below the anchor, in mm, lower is better. Then the chain of 20 links with its "
        "joints springs of 30 Hz, critically damped: its gap and energy as in the chain "
        "table.\n\n| solver, spring | hz | zeta | period / law | decay / law | rest mm | solver "
        "ms |\n|---|---:|---:|---:|---:|---:|---:|\n",
        seconds
      );
    }
    const fp64 hertzes[4] = { 1, 1, 5, 5 }, zetas[4] = { 0, 0.1, 0.1, 0.5 };
    for( int c = 0; c < 4; ++c ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
        scratch( 1 << 20, 1 << 20, 1ull << 30 );
      sim s = make_sim( 8, 16, kind, arena );
      apply_mode( s );
      scene_spring( s, hertzes[c], zetas[c], scratch );
      const fp64 omega = 2 * pi * hertzes[c], z = zetas[c];
      const fp64 rest       = 10 - 10 / ( omega * omega );
      const fp64 law_period = 2 * pi / ( omega * std::sqrt( 1 - z * z ) );
      const fp64 law_decay  = std::exp( -z * omega * law_period );
      // upper peaks of the height above rest, the release counted as the first
      fp64         before = 10 - rest, now = before, first_peak = before, last_peak = before;
      fp64         last_time = 0;
      uint32       peaks     = 1;
      const uint32 total     = steps_of( seconds );
      for( uint32 i = 0; i < total; ++i ) {
        step( s, scratch );
        const fp64 next = s.w.bodies[s.watch[0]].position.y - rest;
        if( i > 0 && now > before && now >= next && now > 0 ) {
          last_peak = now;
          last_time = i * s.dt;
          ++peaks;
        }
        before = now;
        now    = next;
      }
      const fp64 period = peaks > 1 ? last_time / ( peaks - 1 ) : 0;
      const fp64 decay  = peaks > 1 ? std::pow( last_peak / first_peak, 1.0 / ( peaks - 1 ) ) : 0;
      std::printf(
        "| %s | %.0f | %.1f | %.4f | %.4f | %.3f | %.3f |\n", solver_name( solver_now ), hertzes[c],
        z, period / law_period, decay / law_decay,
        1000 * std::fabs( s.w.bodies[s.watch[0]].position.y - rest ), solver_ms( s )
      );
    }
  }

  void run_soft_chain( manifold_kind kind, fp64 heavy ) {
    const fp64         seconds = quick ? 3 : 10;
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 32, 256, kind, arena );
    apply_mode( s );
    scene_chain( s, 20, heavy, scratch, 30 );
    const fp64 e0   = energy( s.w );
    fp64       drop = 0;
    for( uint32 i = 1; i < s.w.count; ++i ) {
      drop += 10 * ( fp64( i ) - 0.5 ) / s.w.bodies[i].inverse_mass;
    }
    fp64 worst = 0;
    for( uint32 i = 0; i < steps_of( seconds ); ++i ) {
      step( s, scratch );
      worst = std::fmax( worst, joint_gap_mm( s ) );
    }
    std::printf(
      "| %s, soft chain 1:%.0f | worst gap %.1f mm | final gap %.1f mm | energy %.2f %% | | | %.3f "
      "|\n",
      solver_name( solver_now ), heavy, worst, joint_gap_mm( s ),
      100 * ( energy( s.w ) - e0 ) / drop, solver_ms( s )
    );
  }

  // ---- Sleep ----

  // The piles scene once with sleep and once without; the drop woken at 2 s.
  void run_piles( manifold_kind kind, bool header ) {
    const fp64 seconds = 10, wake_at = 2;
    if( header ) {
      std::printf(
        "\n### Islands and sleep: four piles\n\nFour piles of five boxes of 1 m on the ground, "
        "4 m apart, and a box held asleep 1 m above the first pile, woken at %.0f s so it drops "
        "on it; over %.0f s. Sleep: when all four piles were first asleep, s; hit pile: whether "
        "the first pile woke when hit, and when it slept again, s; others woke: how often a "
        "body of the other piles woke after they slept (0 is right); drift: the furthest one of "
        "the other piles' top boxes ended from where it fell asleep, mm (0 is right); from rest: "
        "the furthest one of the other piles' top boxes ended from where it started, exactly "
        "at rest, with and without sleep, mm, lower is better (with slop it sinks into it by "
        "design); solver ms: per step, with and without sleep, lower is better.\n\n| solver, "
        "manifold, contacts | sleep s | hit pile woke | asleep again s | others woke | drift mm | "
        "from rest mm | without sleep mm | solver ms | without sleep ms "
        "|\n|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n",
        wake_at, seconds
      );
    }
    fp64 from_rest[2] = { 0, 0 };
    fp64 ms[2]        = { 0, 0 };
    fp64 slept = -1, again = -1, drift = 0;
    bool hit_woke    = false;
    int  others_woke = 0;
    for( int with = 0; with < 2; ++with ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
        scratch( 1 << 20, 1 << 20, 1ull << 30 );
      sim s = make_sim( 32, 256, kind, arena );
      apply_mode( s );
      scene_piles( s, scratch );
      s.sleep.enabled   = with == 1;
      const uint32 drop = s.watch[20];
      if( with == 0 ) {
        wake_body( s.w.bodies[drop] );
        s.w.bodies[drop].position = vec3( -6, 6.5, 0 );
      }
      vec3 tops[4];
      for( int p = 0; p < 4; ++p ) {
        tops[p] = s.w.bodies[s.watch[5 * p + 4]].position;
      }
      bool was_asleep[32];
      for( uint32 k = 0; k < s.watch_count; ++k ) {
        was_asleep[k] = s.w.bodies[s.watch[k]].asleep;
      }
      const uint32 total = steps_of( seconds );
      for( uint32 i = 0; i < total; ++i ) {
        const fp64 t = ( i + 1 ) * s.dt;
        if( i == steps_of( wake_at ) ) {
          // held still until now: the drop starts from rest whichever way it was kept
          wake_body( s.w.bodies[drop] );
          if( with == 0 ) {
            s.w.bodies[drop].position = vec3( -6, 6.5, 0 );
            s.w.bodies[drop].velocity = vec3( 0, 0, 0 );
          }
        }
        if( with == 0 && i < steps_of( wake_at ) ) {
          s.w.bodies[drop].position = vec3( -6, 6.5, 0 );
          s.w.bodies[drop].velocity = vec3( 0, 0, 0 );
        }
        step( s, scratch );
        if( with == 0 ) {
          continue;
        }
        bool all = true;
        for( uint32 k = 0; k < 20; ++k ) {
          const bool now = s.w.bodies[s.watch[k]].asleep;
          all            = all && now;
          if( was_asleep[k] && !now ) {
            if( k < 5 ) {
              hit_woke = hit_woke || t > wake_at;
            } else {
              ++others_woke;
            }
          }
          was_asleep[k] = now;
        }
        if( all && slept < 0 ) {
          slept = t;
          for( int p = 0; p < 4; ++p ) {
            tops[p] = s.w.bodies[s.watch[5 * p + 4]].position;
          }
        }
        bool pile0 = true;
        for( uint32 k = 0; k < 5; ++k ) {
          pile0 = pile0 && s.w.bodies[s.watch[k]].asleep;
        }
        if( hit_woke && pile0 && again < 0 ) {
          again = t;
        }
      }
      // the piles start exactly stacked, so where their tops start is their rest
      for( int p = 1; p < 4; ++p ) {
        const vec3 start = vec3( -6 + 4 * p, 4.5, 0 );
        from_rest[with]  = std::fmax(
          from_rest[with], 1000 * len( s.w.bodies[s.watch[5 * p + 4]].position - start )
        );
      }
      if( with == 1 ) {
        for( int p = 1; p < 4; ++p ) {
          drift =
            std::fmax( drift, 1000 * len( s.w.bodies[s.watch[5 * p + 4]].position - tops[p] ) );
        }
      }
      ms[with] = solver_ms( s );
    }
    std::printf(
      "| %s | %.2f | %s | %.2f | %d | %.3f | %.3f | %.3f | %.3f | %.3f |\n", kind_name( kind ),
      slept, hit_woke ? "yes" : "no", again, others_woke, drift, from_rest[1], from_rest[0], ms[1],
      ms[0]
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
        "| solver, manifold, contacts | mu / tan 30 | slide m | law m | off m "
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

  // ---- The slide ----

  void run_slide( manifold_kind kind, fp64 speed, fp64 mu, bool header ) {
    if( header ) {
      std::printf(
        "\n### A box sliding to a stop\n\nA 1 m box resting on the ground, sent along it at a "
        "speed, with friction mu. Slide: how far it went before it stopped, against Coulomb's "
        "v^2 / ( 2 mu g ), and off by the difference, in mm; stop: when its speed fell below "
        "1 cm/s against v / ( mu g ), in s; side: how far it strayed sideways, in mm, and turn: "
        "how far it turned about the vertical, in degrees. Lower is better but for the "
        "law's columns.\n\n| solver, manifold, contacts | speed m/s | mu | slide m | law m | "
        "off mm | stop s | law s | side mm | turn deg |\n"
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"
      );
    }
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 8, 64, kind, arena );
    apply_mode( s );
    scene_slide( s, speed, mu, scratch );
    const body  &b    = s.w.bodies[s.watch[0]];
    const vec3   p0   = b.position;
    const fp64   law  = speed / ( mu * len( s.w.gravity ) );
    fp64         stop = -1;
    const uint32 n    = steps_of( law + 1 );
    for( uint32 i = 0; i < n; ++i ) {
      step( s, scratch );
      if( stop < 0 && len( b.velocity ) < 0.01 ) {
        stop = fp64( i + 1 ) * s.dt;
      }
    }
    const vec3 fwd  = rotate( vec3( 1, 0, 0 ), b.rotation );
    const fp64 turn = std::atan2( -fwd.z, fwd.x ) * 180 / 3.14159265358979323846;
    const fp64 went = b.position.x - p0.x;
    std::printf(
      "| %s | %.0f | %.1f | %.4f | %.4f | %.1f | %.3f | %.3f | %.2f | %.3f |\n", kind_name( kind ),
      speed, mu, went, s.expected, 1000 * std::fabs( went - s.expected ), stop, law,
      1000 * std::fabs( b.position.z - p0.z ), std::fabs( turn )
    );
  }

  // ---- Rolling balls ----

  void run_roll( manifold_kind kind, bool ellipsoid, bool header ) {
    const fp64 degrees = 20, mu = 0.6, seconds = 2, speed = 5, flat_seconds = 4;
    if( header ) {
      std::printf(
        "\n### Balls rolling\n\nA ball of radius 0.5 m, a sphere or a round ellipsoid (the cap "
        "manifold gives it a patch). Slope: "
        "from rest on a slope of 20 degrees with mu 0.6 for 2 s; roll: how far it went, in m, "
        "against rolling without slipping from its own inertia, and off by the difference in %%. "
        "Flat: rolling along the ground at 5 m/s for 4 s; kept: its speed at the end in %% of the "
        "start (100 is right, rolling loses nothing); slip: its speed less its spin times its "
        "radius, in %% of its speed. Lower is better for off and slip.\n\n| ball | solver, "
        "manifold, contacts | roll m | law m | off %% | kept %% | slip %% |\n"
        "|---|---|---:|---:|---:|---:|---:|\n"
      );
    }
    fp64 rolled = 0, law = 0, kept = 0, slip = 0;
    {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
        scratch( 1 << 20, 1 << 20, 1ull << 30 );
      sim s = make_sim( 8, 64, kind, arena );
      apply_mode( s );
      scene_roll_slope( s, ellipsoid, degrees, mu, seconds, scratch );
      const vec3 p0       = s.w.bodies[s.watch[0]].position;
      const quat tilt     = quat::rotation_z( degrees * 3.14159265358979323846 / 180 );
      const vec3 downhill = rotate( vec3( -1, 0, 0 ), tilt );
      run_steps( s, steps_of( seconds ), scratch );
      rolled = dot( s.w.bodies[s.watch[0]].position - p0, downhill );
      law    = s.expected;
    }
    {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
        scratch( 1 << 20, 1 << 20, 1ull << 30 );
      sim s = make_sim( 8, 64, kind, arena );
      apply_mode( s );
      scene_roll_flat( s, ellipsoid, speed, scratch );
      run_steps( s, steps_of( flat_seconds ), scratch );
      const body &b = s.w.bodies[s.watch[0]];
      kept          = 100 * b.velocity.x / speed;
      slip          = b.velocity.x != 0 ?
                        100 * std::fabs( b.velocity.x + b.angular_velocity.z * s.expected ) /
                          std::fabs( b.velocity.x ) :
                        0;
    }
    std::printf(
      "| %s | %s | %.4f | %.4f | %.2f | %.2f | %.2f |\n", ellipsoid ? "ellipsoid" : "sphere",
      kind_name( kind ), rolled, law, 100 * std::fabs( rolled - law ) / law, kept, slip
    );
  }

  // ---- A box spun on the ground ----

  void run_whirl( manifold_kind kind, fp64 spin, fp64 mu, bool header ) {
    if( header ) {
      std::printf(
        "\n### A box spun on the ground\n\nA 1 m box resting on the ground, spun about the "
        "vertical, with friction mu. Turn: how far it turned before it stopped, against the law "
        "for friction at the face's four corners, w^2 / ( 2 a ) with a = 3 sqrt(2) mu g, and off "
        "by the difference, in degrees; stop: when its spin fell below 0.01 rad/s against w / a, "
        "in s; drift: how far its centre moved sideways, in mm. Lower is better but for the law's "
        "columns.\n\n| solver, manifold, contacts | spin rad/s | mu | turn deg | law deg | off deg "
        "| stop s | law s | drift mm |\n|---|---:|---:|---:|---:|---:|---:|---:|---:|\n"
      );
    }
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 8, 64, kind, arena );
    apply_mode( s );
    scene_whirl( s, spin, mu, scratch );
    const body  &b    = s.w.bodies[s.watch[0]];
    const vec3   p0   = b.position;
    const fp64   rate = 3 * std::sqrt( 2.0 ) * mu * len( s.w.gravity );
    const fp64   law  = spin / rate;
    const fp64   deg  = 180 / 3.14159265358979323846;
    fp64         stop = -1, turned = 0;
    const uint32 n = steps_of( law + 1 );
    for( uint32 i = 0; i < n; ++i ) {
      step( s, scratch );
      turned += b.angular_velocity.y * s.dt;
      if( stop < 0 && len( b.angular_velocity ) < 0.01 ) {
        stop = fp64( i + 1 ) * s.dt;
      }
    }
    std::printf(
      "| %s | %.0f | %.1f | %.2f | %.2f | %.2f | %.3f | %.3f | %.2f |\n", kind_name( kind ), spin,
      mu, turned * deg, s.expected * deg, std::fabs( turned - s.expected ) * deg, stop, law,
      1000 * std::hypot( b.position.x - p0.x, b.position.z - p0.z )
    );
  }

  // ---- Boxes tipping about an edge ----

  // Whether `boxes` 1 m cubes on top of each other, turning as one block about a bottom edge at
  // `omega` rad/s, fall over.
  bool tips_over( manifold_kind kind, uint32 boxes, fp64 omega ) {
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 8, 64, kind, arena );
    apply_mode( s );
    add_ground( s, scratch );
    const uint32 first = s.w.count;
    for( uint32 i = 0; i < boxes; ++i ) {
      add_body(
        s.w, make_box( vec3( 0, 0.5 + i, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), 1000,
        scratch
      );
    }
    for( uint32 i = 0; i < steps_of( 0.5 ); ++i ) {
      step( s, scratch );
    }
    for( uint32 i = 0; i < boxes; ++i ) {
      body &b            = s.w.bodies[first + i];
      b.angular_velocity = vec3( 0, 0, omega );
      b.velocity         = cross( b.angular_velocity, b.position - vec3( -0.5, 0, 0 ) );
    }
    for( uint32 i = 0; i < steps_of( 6 ); ++i ) {
      step( s, scratch );
    }
    const vec3 top = s.w.bodies[first + boxes - 1].position;
    return top.y < fp64( boxes ) - 0.8 || std::fabs( top.x ) > 0.5;
  }

  void run_tip( manifold_kind kind, uint32 boxes, bool header ) {
    if( header ) {
      std::printf(
        "\n### Boxes tipping about an edge\n\nOne 1 m box, or three on top of each other, set "
        "turning as one block about a bottom edge. Falls: the slowest turning that tips it over, "
        "in rad/s, against the law, enough energy to lift the centre over the edge, and off by "
        "the difference in %%, closest to 0 is best: above it something brakes the tipping.\n\n"
        "| solver, manifold, contacts | boxes | falls rad/s | law rad/s | off %% |\n"
        "|---|---:|---:|---:|---:|\n"
      );
    }
    fp64 stays = 0.2, falls = 6;
    for( int i = 0; i < 11; ++i ) {
      const fp64 omega = ( stays + falls ) / 2;
      if( tips_over( kind, boxes, omega ) ) {
        falls = omega;
      } else {
        stays = omega;
      }
    }
    // the block's half height, the centre's distance from the edge, the inertia about it per mass
    const fp64 half = fp64( boxes ) / 2, reach = std::hypot( half, 0.5 );
    const fp64 inertia = ( 1 + 4 * half * half ) / 12 + reach * reach;
    const fp64 law     = std::sqrt( 2 * 10 * ( reach - half ) / inertia );
    std::printf(
      "| %s | %u | %.3f | %.3f | %.1f |\n", kind_name( kind ), boxes, falls, law,
      100 * ( falls / law - 1 )
    );
  }

  // ---- A box spawned deep in the ground ----

  void run_deep( manifold_kind kind, fp64 depth, bool header ) {
    if( header ) {
      std::printf(
        "\n### A box spawned deep in the ground\n\nA 1 m box placed overlapping the ground by a "
        "depth, at rest. Out: how long until the overlap is under 1 mm (beyond the slop), in s; "
        "speed: the fastest it moved up, in m/s; over: how far above its resting height it rose, "
        "in mm. A pop shows as speed and over; lower is better for both.\n\n| solver, manifold, "
        "contacts | depth m | out s | speed m/s | over mm |\n|---|---:|---:|---:|---:|\n"
      );
    }
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 8, 64, kind, arena );
    apply_mode( s );
    add_ground( s, scratch );
    const uint32 b = add_body(
      s.w, make_box( vec3( 0, 0.5 - depth, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), 1000,
      scratch
    );
    const body &bb   = s.w.bodies[b];
    const fp64  rest = 0.5 - s.solver.soft.slop;
    fp64        out = -1, speed = 0, top = 0;
    for( uint32 i = 0; i < steps_of( 3 ); ++i ) {
      step( s, scratch );
      speed = std::fmax( speed, bb.velocity.y );
      top   = std::fmax( top, bb.position.y );
      if( out < 0 && bb.position.y > rest - 0.001 ) {
        out = fp64( i + 1 ) * s.dt;
      }
    }
    std::printf(
      "| %s | %.2f | %.3f | %.3f | %.2f |\n", kind_name( kind ), depth, out, speed,
      1000 * std::fmax( top - rest, 0.0 )
    );
  }

  // ---- The bounce ----

  void run_bounce( manifold_kind kind, bool ball, bool header ) {
    const fp64 e = 0.5;
    if( header ) {
      std::printf(
        "\n### A drop from 2 m, restitution %.1f\n\nThe body's lowest point dropped from 2 m onto "
        "the ground. Bounce: the height its lowest point reaches after the first bounce, in m, "
        "against e^2 times the drop; off by the difference, lower is better.\n\n| solver, "
        "manifold, "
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

  // ---- The basics: a free fall, a spin, a tumble and a landing ----

  // Euler's equations in the body frame, I w' = -w x I w.
  vec3 euler_rate( const mat3 &in, const mat3 &inv, const vec3 &w ) {
    return inv * ( -cross( w, in * w ) );
  }

  // How often the angular velocity about the body's y axis changes sign over t seconds, from w0
  // in the body frame, by RK4 at a fine step: the reference for the tumble.
  uint32 reference_flips( const mat3 &in, const vec3 &w0, fp64 t ) {
    const mat3   inv   = inverse( in );
    const fp64   h     = 1e-4;
    vec3         w     = w0;
    uint32       flips = 0;
    const uint32 n     = uint32( t / h );
    for( uint32 i = 0; i < n; ++i ) {
      const vec3 k1   = euler_rate( in, inv, w );
      const vec3 k2   = euler_rate( in, inv, w + k1 * ( 0.5 * h ) );
      const vec3 k3   = euler_rate( in, inv, w + k2 * ( 0.5 * h ) );
      const vec3 k4   = euler_rate( in, inv, w + k3 * h );
      const vec3 next = w + ( k1 + k2 * 2 + k3 * 2 + k4 ) * ( h / 6 );
      flips += ( next.y < 0 ) != ( w.y < 0 ) ? 1 : 0;
      w = next;
    }
    return flips;
  }

  void run_basics( bool header ) {
    if( header ) {
      std::printf(
        "\n### Free fall, a spin and a landing\n\nFall: a box falls for 1 s; the error is its "
        "drop less 5 m (g t^2 / 2), in mm. Spin: a box of 1 x 2 x 3 m with no gravity turning at "
        "1 rad/s about each axis, over 10 s; the change of its kinetic energy and of its angular "
        "momentum, in percent. Tumble: the same box turning at 2 rad/s about its middle axis "
        "(y) with 0.01 rad/s about the others, which flips over and back (the intermediate axis "
        "theorem); how often its turn about y changes sign in 10 s against a fine RK4 solution of "
        "Euler's equations, and the change of its energy and momentum, in percent. Landing: a 1 m "
        "box dropped from 10 cm onto the ground (face "
        "manifold); after 2 s its height less the resting height, in mm (below 0 = sunk), and its "
        "jitter over the next second, in mm per frame. Closer to 0 is better for all.\n\n"
        "| solver, contacts | fall error mm | spin energy %% | spin momentum %% | tumble flips "
        "| tumble energy %% | tumble momentum %% | landing error mm | landing jitter mm |\n"
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|\n"
      );
    }
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    fp64   fall = 0, spin_e = 0, spin_l = 0, land = 0, jitter = 0, tumble_e = 0, tumble_l = 0;
    uint32 flips = 0, flips_ref = 0;
    {
      sim s = make_sim( 4, 16, common_kind, arena );
      apply_mode( s );
      const uint32 b = add_body(
        s.w, make_box( vec3( 0, 100, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), 1000, scratch
      );
      run_steps( s, steps_of( 1 ), scratch );
      fall = 1000 * ( ( 100 - s.w.bodies[b].position.y ) - 5 );
    }
    {
      sim s = make_sim( 4, 16, common_kind, arena );
      apply_mode( s );
      s.w.gravity    = vec3( 0, 0, 0 );
      const uint32 b = add_body(
        s.w, make_box( vec3( 0, 0, 0 ), quat::identity(), vec3( 0.5, 1, 1.5 ) ), 1000, scratch
      );
      s.w.bodies[b].angular_velocity = vec3( 1, 1, 1 );
      const body &bb                 = s.w.bodies[b];
      const mat3  r0                 = mat3( bb.rotation );
      const vec3  l0 = r0 * bb.inertia_local * transpose( r0 ) * bb.angular_velocity;
      const fp64  e0 = energy( s.w );
      run_steps( s, steps_of( 10 ), scratch );
      const mat3 r1 = mat3( bb.rotation );
      const vec3 l1 = r1 * bb.inertia_local * transpose( r1 ) * bb.angular_velocity;
      spin_e        = 100 * ( energy( s.w ) - e0 ) / e0;
      spin_l        = 100 * len( l1 - l0 ) / len( l0 );
    }
    {
      sim s = make_sim( 4, 16, common_kind, arena );
      apply_mode( s );
      s.w.gravity    = vec3( 0, 0, 0 );
      const uint32 b = add_body(
        s.w, make_box( vec3( 0, 0, 0 ), quat::identity(), vec3( 0.5, 1, 1.5 ) ), 1000, scratch
      );
      const vec3 w0                  = vec3( 0.01, 2, 0.01 );
      s.w.bodies[b].angular_velocity = w0;
      const body &bb                 = s.w.bodies[b];
      flips_ref                      = reference_flips( bb.inertia_local, w0, 10 );
      const vec3 l0                  = bb.inertia_local * w0;
      const fp64 e0                  = energy( s.w );
      fp64       last                = w0.y;
      for( uint32 i = 0; i < steps_of( 10 ); ++i ) {
        step( s, scratch );
        const fp64 now = rotate( bb.angular_velocity, conj( bb.rotation ) ).y;
        flips += ( now < 0 ) != ( last < 0 ) ? 1 : 0;
        last = now;
      }
      const mat3 r1 = mat3( bb.rotation );
      const vec3 l1 = r1 * bb.inertia_local * transpose( r1 ) * bb.angular_velocity;
      tumble_e      = 100 * ( energy( s.w ) - e0 ) / e0;
      tumble_l      = 100 * len( l1 - l0 ) / len( l0 );
    }
    {
      sim s = make_sim( 4, 16, common_kind, arena );
      apply_mode( s );
      add_ground( s, scratch );
      const uint32 b = add_body(
        s.w, make_box( vec3( 0, 0.6, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), 1000, scratch
      );
      s.watch[s.watch_count++] = b;
      run_steps( s, steps_of( 2 ), scratch );
      land         = 1000 * ( s.w.bodies[b].position.y - 0.5 );
      rest_track t = start_rest( s );
      for( uint32 i = 0; i < steps_of( 1 ); ++i ) {
        step( s, scratch );
        track_rest( t, s );
      }
      jitter = jitter_mm( t, 0 );
    }
    std::printf(
      "| %s, %s | %.3f | %.3f | %.3f | %u of %u | %.3f | %.3f | %.3f | %.4f |\n",
      solver_name( solver_now ), mode.name, fall, spin_e, spin_l, flips, flips_ref, tumble_e,
      tumble_l, land, jitter
    );
  }

  // ---- The rest of the scenes, to watch ----

  enum watch_kind : uint32 {
    watch_rest,   // should stay where it stands
    watch_moving, // slides, rolls, tips or bounces
    watch_joints  // hangs from joints, touching nothing
  };

  struct watch_scene {
    const char *name;
    watch_kind  kind;
    fp64        seconds; // 0: as long as the recorder says
    bool        above;   // best seen a little from above
  };

  const watch_scene watch_scenes[] = {
    { "a stack of 10 boxes", watch_rest, 0, false },
    { "a pyramid of 20 rows", watch_rest, 0, false },
    { "a box 100 times heavier on a light one", watch_rest, 0, false },
    { "a box 1000 times heavier on a light one", watch_rest, 0, false },
    { "5 noisy boxes stacked", watch_rest, 0, false },
    { "5 prisms stacked", watch_rest, 0, false },
    { "8 hulls of 256 points on a sphere", watch_rest, 0, true },
    { "8 hulls of 128 points on an ellipsoid", watch_rest, 0, true },
    { "8 hulls of points in a cube", watch_rest, 0, true },
    { "8 noisy boxes", watch_rest, 0, true },
    { "8 prisms", watch_rest, 0, true },
    { "4 piles that fall asleep, a box dropped on the first", watch_rest, 0, false },
    { "a box on a slope of 30 degrees, friction 10 % above what holds it", watch_rest, 0, false },
    { "a box on a slope of 30 degrees, friction 10 % below what holds it", watch_moving, 5, false },
    { "a box sliding at 10 m/s, friction 0.3", watch_moving, 5, false },
    { "a box spinning on the ground at 10 rad/s, friction 0.3", watch_moving, 5, true },
    { "a ball dropped from 2 m, restitution 0.5", watch_moving, 5, false },
    { "a box dropped from 2 m, restitution 0.5", watch_moving, 5, false },
    { "a sphere rolling down 20 degrees", watch_moving, 3, false },
    { "an ellipsoid rolling down 20 degrees", watch_moving, 3, false },
    { "a sphere rolling at 5 m/s", watch_moving, 10, false },
    { "an ellipsoid rolling at 5 m/s", watch_moving, 10, false },
    { "a box pushed just hard enough to tip over", watch_moving, 5, false },
    { "3 stacked boxes pushed just hard enough to tip over", watch_moving, 8, false },
    { "a box starting 20 cm deep in the ground", watch_moving, 3, false },
    { "a box starting 50 cm deep in the ground", watch_moving, 3, false },
    { "a box turning about its middle axis, no gravity", watch_joints, 0, true },
    { "a bar on a hinge", watch_joints, 0, false },
    { "a bar on a hinge, falling onto its stop", watch_joints, 0, false },
    { "a door of 4 panels", watch_joints, 0, true },
    { "a ball on a spring, 1 Hz, no damping", watch_joints, 0, false },
    { "a ball on a spring, 1 Hz, damping ratio 0.1", watch_joints, 0, false },
    { "a ball on a spring, 5 Hz, damping ratio 0.1", watch_joints, 0, false },
    { "a ball on a spring, 5 Hz, damping ratio 0.5", watch_joints, 0, false },
    { "a chain of 20 links on springs of 30 Hz", watch_joints, 0, false },
    { "a chain of 20 links on springs of 30 Hz, the end 100 times heavier", watch_joints, 0, false },
    { "a chain of 20 links, the end 1000 times heavier", watch_joints, 0, false },
    { "a pyramid of 20 rows leaning 50 mm out", watch_rest, 15, true },
    { "a pyramid of 30 rows leaning 50 mm out", watch_rest, 15, true },
    { "things of every kind in one world", watch_moving, 10, true },
  };

  const uint32 watch_piles = 11, watch_tip_one = 22, watch_tip_three = 23,
               watch_lean_20 = 37, watch_lean_30 = 38, watch_mixed = 39;

  // The scene's bodies, in the order of watch_scenes.
  void set_watch_scene( sim &s, uint32 k, mem::arena_ref arena, mem::arena_ref scratch ) {
    const fp64 slope = std::tan( 30 * 3.14159265358979323846 / 180 );
    switch( k ) {
      case 0: {
        scene_stack( s, scratch );
      } break;
      case 1: {
        scene_pyramid( s, 20, scratch );
      } break;
      case 2: {
        scene_ratio( s, 100, scratch );
      } break;
      case 3: {
        scene_ratio( s, 1000, scratch );
      } break;
      case 4: {
        scene_hull_stack( s, hull_noisy_box, 5, arena, scratch );
      } break;
      case 5: {
        scene_hull_stack( s, hull_prism, 5, arena, scratch );
      } break;
      case 6:
      case 7:
      case 8:
      case 9:
      case 10: {
        scene_hull_row( s, hull_kind( k - 6 ), 8, arena, scratch );
      } break;
      case watch_piles: {
        scene_piles( s, scratch );
      } break;
      case 12: {
        scene_slope( s, 30, 1.1 * slope, 5, scratch );
      } break;
      case 13: {
        scene_slope( s, 30, 0.9 * slope, 5, scratch );
      } break;
      case 14: {
        scene_slide( s, 10, 0.3, scratch );
      } break;
      case 15: {
        scene_whirl( s, 10, 0.3, scratch );
      } break;
      case 16: {
        scene_bounce( s, true, 0.5, scratch );
      } break;
      case 17: {
        scene_bounce( s, false, 0.5, scratch );
      } break;
      case 18: {
        scene_roll_slope( s, false, 20, 0.6, 3, scratch );
      } break;
      case 19: {
        scene_roll_slope( s, true, 20, 0.6, 3, scratch );
      } break;
      case 20: {
        scene_roll_flat( s, false, 5, scratch );
      } break;
      case 21: {
        scene_roll_flat( s, true, 5, scratch );
      } break;
      case watch_tip_one:
      case watch_tip_three: {
        add_ground( s, scratch );
        for( int i = 0; i < ( k == watch_tip_one ? 1 : 3 ); ++i ) {
          add_body(
            s.w, make_box( vec3( 0, 0.5 + i, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), 1000,
            scratch
          );
        }
      } break;
      case 24:
      case 25: {
        add_ground( s, scratch );
        add_body(
          s.w,
          make_box( vec3( 0, k == 24 ? 0.3 : 0.0, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) ),
          1000, scratch
        );
      } break;
      case 26: {
        s.w.gravity    = vec3( 0, 0, 0 );
        const uint32 b = add_body(
          s.w, make_box( vec3( 0, 0, 0 ), quat::identity(), vec3( 0.5, 1, 1.5 ) ), 1000, scratch
        );
        s.w.bodies[b].angular_velocity = vec3( 0.01, 2, 0.01 );
      } break;
      case 27: {
        scene_pendulum( s, 0, scratch );
      } break;
      case 28: {
        scene_pendulum( s, 60, scratch );
      } break;
      case 29: {
        scene_door( s, 4, 45, 3, scratch );
      } break;
      case 30: {
        scene_spring( s, 1, 0, scratch );
      } break;
      case 31: {
        scene_spring( s, 1, 0.1, scratch );
      } break;
      case 32: {
        scene_spring( s, 5, 0.1, scratch );
      } break;
      case 33: {
        scene_spring( s, 5, 0.5, scratch );
      } break;
      case 34: {
        scene_chain( s, 20, 1, scratch, 30 );
      } break;
      case 35: {
        scene_chain( s, 20, 100, scratch, 30 );
      } break;
      case watch_lean_20:
      case watch_lean_30: {
        // bent, so the top is 50 mm out of its plane and the lowest rows stand upright
        const fp64 rows = k == watch_lean_20 ? 20 : 30;
        scene_pyramid( s, int( rows ), scratch );
        for( uint32 i = 0; i < s.w.count; ++i ) {
          body &b = s.w.bodies[i];
          if( b.inverse_mass > 0 ) {
            b.position.z += 0.05 * ( b.position.y / rows ) * ( b.position.y / rows );
          }
        }
      } break;
      case watch_mixed: {
        scene_mixed( s, arena, scratch );
      } break;
      default: {
        scene_chain( s, 20, 1000, scratch );
      } break;
    }
  }

  // What starts later: the dropped box of the piles after 2 s, the push that tips boxes over after
  // 0.5 s, 6 % faster than the law for one box and for three.
  void push_watch_scene( sim &s, uint32 k, uint32 at ) {
    if( k == watch_piles && at == steps_of( 2 ) ) {
      wake_body( s.w.bodies[s.watch[20]] );
    }
    if( ( k == watch_tip_one || k == watch_tip_three ) && at == steps_of( 0.5 ) ) {
      const fp64 omega = k == watch_tip_one ? 1.06 * 2.493 : 1.06 * 0.698;
      for( uint32 i = 1; i < s.w.count; ++i ) {
        body &b            = s.w.bodies[i];
        b.angular_velocity = vec3( 0, 0, omega );
        b.velocity         = cross( b.angular_velocity, b.position - vec3( -0.5, 0, 0 ) );
      }
    }
  }

  // record=FILE with watch: every scene above, for playback.py.
  void record_watch() {
    const char        *groups[3]  = { "At rest", "Sliding, rolling, tipping", "Joints and springs" };
    const char        *all_group  = "Everything at once"; // playback.html opens on this one
    const run_settings before     = settings_now();
    for( uint32 k = 0; k < sizeof( watch_scenes ) / sizeof( watch_scenes[0] ); ++k ) {
      if( !take_scene( rec ) ) {
        continue;
      }
      const watch_scene &w = watch_scenes[k];
      std::fprintf(
        rec.file, "scene %u %s|%s\n", rec.seen - 1, k == watch_mixed ? all_group : groups[w.kind],
        w.name
      );
      if( w.above ) {
        std::fprintf( rec.file, "above\n" );
      }
      if( w.kind == watch_rest ) {
        std::fprintf( rec.file, "rest\n" );
      }
      const bool leans = k == watch_lean_20 || k == watch_lean_30;
      const bool all   = k == watch_mixed;
      for( uint32 i = 0; i < page_run_count; ++i ) {
        const page_run    &r    = page_runs[i];
        mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
          scratch( 1 << 20, 1 << 20, 1ull << 30 );
        set_page_run( r, before );
        sim s = all ? make_sim( mixed_bodies, mixed_contacts, common_kind, arena ) :
                k == 1 || leans ? make_sim( 512, 8192, common_kind, arena ) :
                                  make_sim( 64, 1024, common_kind, arena );
        apply_mode( s );
        set_watch_scene( s, k, arena, scratch );
        if( i == 0 ) {
          record_bodies( rec, s );
        }
        // the energy's share is of the start's, or for a box that starts sunk of what it has on
        // the ground
        fp64 whole = energy( s.w ), standing = 0;
        for( uint32 b = 0; b < s.w.count; ++b ) {
          if( !is_static( s.w.bodies[b] ) ) {
            standing += 0.5 * len( s.w.gravity ) / s.w.bodies[b].awake_inverse_mass;
          }
        }
        whole               = std::fmax( whole, standing );
        const uint32 total  = steps_of( w.seconds > 0 ? w.seconds : rec.seconds );
        const uint32 every  = uint32( r.rate / 60 + 0.5 );
        vec3        *places = arena.push_array<vec3>( s.w.count );
        for( uint32 b = 0; b < s.w.count; ++b ) {
          places[b] = s.w.bodies[b].position;
        }
        std::fprintf( rec.file, "run %s\n", r.name );
        start_frames( rec, total / every + 1, frame_values( s ) );
        record_frame( rec, s, whole, places );
        for( uint32 f = 1; f <= total; ++f ) {
          push_watch_scene( s, k, f - 1 );
          step( s, scratch );
          // where the bodies rest after settling, for how far they creep from there; the piles
          // once the dropped box lies still
          for( uint32 b = 0; f <= steps_of( k == watch_piles ? 4 : 2 ) && b < s.w.count; ++b ) {
            places[b] = s.w.bodies[b].position;
          }
          if( f % every == 0 ) {
            record_frame( rec, s, whole, places );
          }
        }
        end_run( rec, s );
      }
    }
    put_back( before );
  }

  // ---- AVBD's parameters and iterations ----

  // AVBD with the options on the common manifold and speculative contacts: the stack's top drift,
  // the pyramid's (20 rows), the chain's worst gap and energy at 1:100, the light box's drift
  // and the boxes' overlap at 1:1000, and the most colours a step needed.
  struct avbd_measures {
    fp64   stack, pyramid, chain_gap, chain_energy, ratio_drift, ratio_depth;
    uint32 colours;
    fp64   pyramid_ms;
  };

  fp64 rest_drift( sim &s, mem::growing_arena &scratch, uint32 watched ) {
    rest_track t = start_rest( s );
    for( uint32 i = 0; i < steps_of( quick ? 2 : rest_seconds_full ); ++i ) {
      step( s, scratch );
      track_rest( t, s );
    }
    return drift_mm( t, watched );
  }

  // The scenes of AVBD's tables, each measured alone with the current solver and options.
  enum measure_scene : uint32 {
    measure_stack   = 0, // the 10-box stack: the top box's drift
    measure_pyramid = 1, // the 20-row pyramid: the top box's drift
    measure_chain   = 2, // the chain at 1:100: the worst gap, and the energy change
    measure_ratio   = 3, // 1:1000: the light box's drift, and the boxes' overlap
    measure_scene_count
  };

  struct scene_result {
    fp64   value, second; // the scene's measures, as above
    fp64   ms;            // solver time per step over the measured stretch
    uint32 colours;
  };

  // Builds the scene into s; returns whether it settles before it is measured.
  bool build_measure_scene( sim &s, measure_scene k, mem::growing_arena &scratch ) {
    switch( k ) {
      case measure_stack: {
        scene_stack( s, scratch );
      } break;
      case measure_pyramid: {
        scene_pyramid( s, quick ? 8 : 20, scratch );
      } break;
      case measure_chain: {
        scene_chain( s, 20, 100, scratch );
        return false;
      } break;
      case measure_ratio: {
        scene_ratio( s, 1000, scratch );
      } break;
      case measure_scene_count: {
      } break;
    }
    return true;
  }

  scene_result measure_one( measure_scene k ) {
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 256, 4096, common_kind, arena );
    apply_mode( s );
    scene_result out = { 0, 0, 0, 0 };
    if( build_measure_scene( s, k, scratch ) ) {
      run_steps( s, steps_of( settle_seconds ), scratch );
      s.solver_seconds = 0;
      s.steps          = 0;
      out.value        = rest_drift( s, scratch, 0 );
      if( k == measure_ratio ) {
        out.second = depth_mm( s, s.watch[0], s.watch[1] );
      }
    } else {
      const fp64 e0   = energy( s.w );
      fp64       drop = 0;
      for( uint32 i = 1; i < s.w.count; ++i ) {
        drop += 10 * ( fp64( i ) - 0.5 ) / s.w.bodies[i].inverse_mass;
      }
      for( uint32 i = 0; i < steps_of( quick ? 3 : 10 ); ++i ) {
        step( s, scratch );
        out.value = std::fmax( out.value, joint_gap_mm( s ) );
      }
      out.second = 100 * ( energy( s.w ) - e0 ) / drop;
    }
    out.ms      = solver_ms( s );
    out.colours = s.avbd_carried.most_colours;
    return out;
  }

  avbd_measures measure_with( solver_kind v, const soft_options &so, const avbd_options &o ) {
    solver_now                   = v;
    const soft_options keep_soft = overrides;
    const avbd_options keep      = avbd_overrides;
    overrides                    = so;
    avbd_overrides               = o;
    mode                         = modes[0];
    const scene_result st        = measure_one( measure_stack );
    const scene_result py        = measure_one( measure_pyramid );
    const scene_result ch        = measure_one( measure_chain );
    const scene_result ra        = measure_one( measure_ratio );
    avbd_overrides               = keep;
    overrides                    = keep_soft;
    avbd_measures out;
    out.stack        = st.value;
    out.pyramid      = py.value;
    out.chain_gap    = ch.value;
    out.chain_energy = ch.second;
    out.ratio_drift  = ra.value;
    out.ratio_depth  = ra.second;
    out.colours      = py.colours;
    out.pyramid_ms   = py.ms;
    return out;
  }

  // ---- The same cost: x seconds of solver time per simulated second ----

  // Sets the solver's count (the soft step's substeps, AVBD's iterations).
  void set_count( uint32 n ) {
    if( solver_now == solver_soft ) {
      overrides.substeps = n;
    } else {
      avbd_overrides.iterations = n;
      avbd_overrides.stop_at = avbd_overrides.free_stop_at = 0;
      // free joint trees too, or the count would say nothing about the chain
      if( avbd_overrides.free_iterations > 0 ) {
        avbd_overrides.free_iterations = n;
      }
    }
  }

  // The solver's ms per step in the scene at count n: after 1 s, over the next half second.
  fp64 cost_at( measure_scene k, uint32 n ) {
    set_count( n );
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( 256, 4096, common_kind, arena );
    apply_mode( s );
    build_measure_scene( s, k, scratch );
    run_steps( s, steps_of( 1 ), scratch );
    s.solver_seconds = 0;
    s.steps          = 0;
    run_steps( s, steps_of( 0.5 ), scratch );
    return solver_ms( s );
  }

  // The count at which the solver spends x seconds per simulated second in the scene: from the
  // cost at a first guess, then once more at the count that gives (the cost isn't quite linear
  // in the count).
  uint32 count_for( measure_scene k, fp64 x ) {
    const fp64 budget = x * 1000.0 / 60; // ms per step
    uint32     n      = solver_now == solver_soft ? 4 : 10;
    for( int pass = 0; pass < 2; ++pass ) {
      const fp64 c = cost_at( k, n );
      const fp64 m = c > 0 ? std::round( n * budget / c ) : 1;
      n            = uint32( std::fmin( std::fmax( m, 1.0 ), 2000.0 ) );
    }
    return n;
  }

  // Each solver given x seconds of solver time per simulated second, scene by scene: the count
  // that meets it, then the scene measured at that count.
  void run_budget( fp64 x, bool header ) {
    if( header ) {
      std::printf(
        "\n### The soft step and AVBD at the same cost\n\nEach solver gets x seconds of solver "
        "time per simulated second in each scene (x = 0.1: 10 s simulated in 1 s); its count "
        "(the soft step's substeps, AVBD's iterations) is the one that meets it, found from its "
        "cost in that scene. The measures as in AVBD's tables, %s manifold, speculative "
        "contacts; n is the count used, x got the solver time it spent per simulated second. "
        "The contact search, the same for both, is not counted.\n\n| x | solver | stack mm | n "
        "| pyramid mm | n | chain gap mm | chain energy %% | n | 1:1000 overlap mm | 1:1000 drift "
        "mm | n | x got |\n|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n",
        common_kind == manifold_kind_cap ? "cap" : "face"
      );
    }
    // The soft step twice unless a share is given: its frequencies as tuned for 4 substeps,
    // then scaled with the substep rate (1/8 of it for contacts, Box3D's share at 4 substeps).
    const bool both_soft = overrides.hertz_share == 0;
    for( int row = solver_first; row < solver_end + ( both_soft && solver_first == 0 ? 1 : 0 );
         ++row ) {
      const bool scaled = both_soft && solver_first == 0 && row == 1;
      const int  v = scaled ? 0 : ( both_soft && solver_first == 0 && row > 1 ? row - 1 : row );
      solver_now   = solvers[v];
      mode         = modes[0];
      const soft_options keep_soft = overrides;
      if( scaled ) {
        overrides.hertz_share = 0.125;
      }
      const avbd_options keep = avbd_overrides;
      scene_result       r[measure_scene_count];
      uint32             n[measure_scene_count];
      fp64               spent = 0;
      for( uint32 k = 0; k < measure_scene_count; ++k ) {
        n[k] = count_for( measure_scene( k ), x );
        set_count( n[k] );
        r[k] = measure_one( measure_scene( k ) );
        spent += r[k].ms * 60 / 1000;
      }
      overrides      = keep_soft;
      avbd_overrides = keep;
      std::printf(
        "| %g | %s | %.3f | %u | %.3f | %u | %.2f | %.1f | %u | %.2f | %.3f | %u | %.3f |\n", x,
        scaled                    ? "soft, scaled" :
        solver_now == solver_soft ? ( overrides.hertz_share > 0 ? "soft, scaled" : "soft, 30 Hz" ) :
                                    solver_name( solver_now ),
        r[0].value, n[0], r[1].value, n[1], r[2].value, r[2].second, n[2], r[3].second, r[3].value,
        n[3], spent / measure_scene_count
      );
    }
  }

  avbd_measures measure_avbd( const avbd_options &o ) {
    return measure_with( solver_avbd, overrides, o );
  }

  void print_avbd_measures( const char *label, const avbd_measures &m ) {
    std::printf(
      "| %s | %.3f | %.3f | %.2f | %.1f | %.3f | %.2f | %u | %.3f |\n", label, m.stack, m.pyramid,
      m.chain_gap, m.chain_energy, m.ratio_drift, m.ratio_depth, m.colours, m.pyramid_ms
    );
  }

  void avbd_measures_header( const char *title, const char *first ) {
    std::printf(
      "\n### %s\n\nAVBD on the %s manifold with speculative contacts. Stack, pyramid: the top "
      "box's drift over 10 s after 2 s to settle, in mm; chain 1:100: the worst gap between "
      "joined anchors in mm, and the change of energy as a share of the potential energy it "
      "started with (the swing should lose little); 1:1000: the light box's drift and the "
      "overlap between the boxes at the end, in mm. Lower is better for all; energy nearer 0 is "
      "better. Colours: the most a step needed in the pyramid. ms: the solver's time per step in "
      "the pyramid.\n\n| %s | stack mm | pyramid mm | chain gap mm | chain energy %% | 1:1000 "
      "drift mm | 1:1000 overlap mm | colours | pyramid ms |\n"
      "|---|---:|---:|---:|---:|---:|---:|---:|---:|\n",
      title, common_kind == manifold_kind_cap ? "cap" : "face", first
    );
  }

  // The three parameter sets of plan 3-avbd.md (0.6), and the derived set's variants.
  void run_params() {
    avbd_measures_header( "AVBD's parameter sets", "parameters" );
    // the published sets and the earlier defaults without the projection they predate
    const project_options projected = avbd_overrides.project;
    avbd_overrides.project.enabled          = false;
    avbd_options o                  = avbd_overrides;
    set_avbd_params( o, avbd_params_paper );
    print_avbd_measures( "paper (beta 10, alpha 0.95)", measure_avbd( o ) );
    o = avbd_overrides;
    set_avbd_params( o, avbd_params_demo );
    print_avbd_measures( "demo (beta 1e5, alpha 0.99)", measure_avbd( o ) );
    o = avbd_overrides;
    set_avbd_params( o, avbd_params_derived );
    const avbd_options split = o;
    set_one_alpha( o, 0.95 );
    print_avbd_measures( "derived, one alpha 0.95, not projected", measure_avbd( o ) );
    set_one_alpha( o, 0.99 );
    print_avbd_measures( "derived, one alpha 0.99, not projected", measure_avbd( o ) );
    o                          = split;
    o.warm_alpha               = -1;
    o.warm_by_iterations       = true;
    o.joint_warm_by_iterations = false;
    print_avbd_measures( "derived, alphas split, warm rule, not projected", measure_avbd( o ) );
    avbd_overrides.project = projected;
    o = split;
    o.project = projected;
    print_avbd_measures( "derived (ramp 1000, alphas split, projected)", measure_avbd( o ) );
    o.post_stabilise = true;
    print_avbd_measures( "derived, post stabilised", measure_avbd( o ) );
    o.post_stabilise = false;
    o.per_side       = 0;
    print_avbd_measures( "derived, stiffness per row", measure_avbd( o ) );
    o.per_side = 1;
    print_avbd_measures( "derived, per side by mass", measure_avbd( o ) );
    o.per_side   = 3;
    o.beta_scale = 10;
    print_avbd_measures( "derived, ramp 10", measure_avbd( o ) );
    o.beta_scale = 1e4;
    print_avbd_measures( "derived, ramp 1e4", measure_avbd( o ) );
  }

  // AVBD's iterations against its stability.
  void run_sweep() {
    avbd_measures_header( "AVBD's iterations", "iterations" );
    const uint32 counts[6] = { 1, 2, 4, 10, 20, 40 };
    for( int i = 0; i < 6; ++i ) {
      avbd_options o = avbd_overrides;
      o.iterations   = counts[i];
      o.stop_at = o.free_stop_at = 0;
      if( o.free_iterations > 0 ) {
        o.free_iterations = counts[i];
      }
      char label[16];
      std::snprintf( label, sizeof( label ), "%u", counts[i] );
      print_avbd_measures( label, measure_avbd( o ) );
    }
  }

  // The budgets of the same-cost table: budget=x for one, else these.
  fp64 budget_only = 0;

  void run_fair() {
    const fp64 xs[4] = { 0.01, 0.03, 0.1, 0.3 };
    if( budget_only > 0 ) {
      run_budget( budget_only, true );
      return;
    }
    for( int i = 0; i < 4; ++i ) {
      run_budget( xs[i], i == 0 );
    }
  }

  // The scenes' names; every other argument is an option.
  // ---- Changing solver mid-run ----

  // How a run changes solver: not at all, or once, starting from the impulses that the other left
  // or, to compare, from none.
  enum swap_kind : uint32 {
    swap_never = 0,
    swap_warm  = 1,
    swap_cold  = 2,
    swap_slept = 3, // changed while all sleep, and woken a second later
  };

  // The half second after a change (or after the same moment without one), the mean over the runs.
  struct swap_jolt {
    fp64 moved;  // the furthest any body got from where it was, mm
    fp64 speed;  // the fastest any body went, mm/s
    fp64 gap;    // the largest joint gap, mm
    fp64 energy; // the largest change in energy, % of the swing's (the swinging chain)
  };

  void scene_hanging_chain( sim &s, int links, mem::arena_ref scratch ) {
    const fp64   y           = 25;
    const uint32 anchor      = add_body( s.w, make_sphere( vec3( 0, y, 0 ), 0.05 ), 0, scratch );
    s.w.bodies[anchor].group = 1;
    uint32 prev              = anchor;
    for( int i = 0; i < links; ++i ) {
      const uint32 b = add_body(
        s.w, make_segment( vec3( 0, y - 0.5 - i, 0 ), quat::identity(), 0.4, 0.1 ), 1000, scratch
      );
      s.w.bodies[b].group = 1;
      add_joint( s.w, prev, b, vec3( 0, y - i, 0 ) );
      prev = b;
    }
  }

  // The mean over runs that each go by the other solver (or, never swapping, by `into` itself)
  // until a moment, from 4 s and 0.15 s apart, and then by `into`: so a warm and a cold change
  // start from the same state.
  swap_jolt measure_swaps( int scene, solver_kind into, swap_kind swaps, uint32 runs ) {
    swap_jolt         mean = { 0, 0, 0, 0 };
    const solver_kind other = into == solver_soft ? solver_avbd : solver_soft;
    for( uint32 run = 0; run < runs; ++run ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
        scratch( 1 << 20, 1 << 20, 1ull << 30 );
      sim s = make_sim( 256, 4096, common_kind, arena );
      apply_mode( s );
      s.solver.kind = swaps == swap_never ? into : other;
      switch( scene ) {
        case 0: {
          scene_stack( s, scratch );
        } break;
        case 1: {
          scene_pyramid( s, quick ? 8 : 20, scratch );
        } break;
        case 2: {
          scene_hanging_chain( s, 10, scratch );
        } break;
        case 3: {
          scene_chain( s, 10, 1, scratch );
        } break;
      }
      fp64 swing = 0; // the energy that a swinging chain has from its level start to hanging
      for( uint32 i = 0; i < s.w.count; ++i ) {
        const body &b = s.w.bodies[i];
        swing += is_static( b ) ? 0 : 10 * b.position.x / b.inverse_mass;
      }
      run_steps( s, steps_of( 4 ) + run * steps_of( 0.15 ), scratch );
      s.solver.kind = into;
      for( uint32 i = 0; i < s.w.contacts.count && swaps == swap_cold; ++i ) {
        s.w.contacts.items[i].impulse = no_impulse();
      }
      for( uint32 i = 0; i < s.w.joints.count && swaps == swap_cold; ++i ) {
        s.w.joints.items[i].impulse = no_joint_impulse();
      }
      if( swaps == swap_slept ) {
        for( uint32 i = 0; i < s.w.count; ++i ) {
          if( !is_static( s.w.bodies[i] ) ) {
            sleep_body( s.w.bodies[i] );
          }
        }
        run_steps( s, steps_of( 1 ), scratch );
        for( uint32 i = 0; i < s.w.count; ++i ) {
          wake_body( s.w.bodies[i] );
        }
      }
      vec3 *from = arena.push_array<vec3>( s.w.count );
      for( uint32 i = 0; i < s.w.count; ++i ) {
        from[i] = s.w.bodies[i].position;
      }
      const fp64 e0   = energy( s.w );
      swap_jolt  most = { 0, 0, 0, 0 };
      for( uint32 f = 0; f < steps_of( 0.5 ); ++f ) {
        step( s, scratch );
        for( uint32 i = 0; i < s.w.count; ++i ) {
          most.moved = std::fmax( most.moved, 1000 * len( s.w.bodies[i].position - from[i] ) );
          most.speed = std::fmax( most.speed, 1000 * len( s.w.bodies[i].velocity ) );
        }
        most.gap = std::fmax( most.gap, joint_gap_mm( s ) );
        most.energy =
          std::fmax( most.energy, 100 * std::fabs( energy( s.w ) - e0 ) / std::fmax( swing, 1.0 ) );
      }
      mean.moved += most.moved / runs;
      mean.speed += most.speed / runs;
      mean.gap += most.gap / runs;
      mean.energy += most.energy / runs;
    }
    return mean;
  }

  // Runs at rest are all alike, so few do; a swinging chain's differ by the moment.
  void run_swap() {
    std::printf(
      "\n### Changing solver mid-run\n\nOne solver runs for 4 s or more, then the other takes "
      "over. The half second after: moved, how far any body got from where it was; speed, the "
      "fastest any went; gap, the largest joint gap; energy, the largest change, in %% of the "
      "swing's. The mean over 3 moments, 20 for the swinging chain; lower is better. none: the "
      "solver alone at the same moments. cold: the impulses thrown away at the change. "
      "slept: changed while all sleep, and woken a second later.\n\n"
      "| scene | into | change | moved mm | speed mm/s | gap mm | energy %% |\n"
      "|---|---|---|---:|---:|---:|---:|\n"
    );
    const char *names[4] = { "stack of 10", "pyramid", "chain hanging", "chain swinging" };
    const char *kinds[4] = { "none", "warm", "cold", "slept" };
    for( int scene = 0; scene < 4; ++scene ) {
      for( int into = 0; into < 2; ++into ) {
        // a swinging chain never sleeps
        for( uint32 k = 0; k < ( scene == 3 ? 3u : 4u ); ++k ) {
          const swap_jolt j = measure_swaps(
            scene, into == 0 ? solver_soft : solver_avbd, swap_kind( k ), scene == 3 ? 20 : 3
          );
          std::printf( "| %s | %s | %s |", names[scene], into == 0 ? "soft" : "avbd", kinds[k] );
          if( scene < 3 ) {
            std::printf( " %.2f | %.1f |", j.moved, j.speed );
          } else {
            std::printf( " | |" );
          }
          if( scene >= 2 ) {
            std::printf( " %.2f |", j.gap );
          } else {
            std::printf( " |" );
          }
          if( scene == 3 ) {
            std::printf( " %.2f |\n", j.energy );
          } else {
            std::printf( " |\n" );
          }
        }
      }
    }
  }


  const char *scene_names[] = {
    "watch", "mixed", "basics", "stack", "pyramid", "truth", "branch", "touch", "chain", "ratio",
    "slope", "slide", "whirl", "tip", "roll", "hinge", "spring", "piles", "overlap", "bounce",
    "hulls", "rows", "params", "sweep", "fair", "swap", "manifolds", "tall", "grow", "rough",
    "levels", "sizes"
  };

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

  // Whether the scene is named, for those that take minutes.
  bool named( int argc, char **argv, const char *name ) {
    for( int i = 1; i < argc; ++i ) {
      if( std::strcmp( argv[i], name ) == 0 ) {
        return true;
      }
    }
    return false;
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
    const contact_set &cs = s.w.contacts;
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
        "| hull | solver, manifold, contacts | drift mm | jitter mm | energy J | matched %% | "
        "contacts ms "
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

  // ---- How tall a stack stands ----

  // Whether a stack of `count` still stands after 20 s: no box half a box sideways from where it
  // started, or tipped by more than 25 degrees.
  bool stands( manifold_kind kind, tall_kind tall, uint32 count, uint32 seed ) {
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    sim s = make_sim( count + 1, 4 * count + 64, kind, arena );
    apply_mode( s );
    scene_tall( s, tall, count, arena, scratch, seed );
    vec3 *from = arena.push_array<vec3>( s.w.count );
    vec3 *up   = arena.push_array<vec3>( s.w.count );
    for( uint32 i = 0; i < s.w.count; ++i ) {
      from[i] = s.w.bodies[i].position;
      up[i]   = rotate( vec3( 0, 1, 0 ), conj( s.w.bodies[i].rotation ) );
    }
    const fp64 most = ( tall >= tall_noisy ? 0.3 : 0.5 ) * scene_size;
    for( uint32 f = 0; f < steps_of( ( quick ? 5 : 20 ) * scene_time() ); ++f ) {
      step( s, scratch );
      for( uint32 i = 0; i < s.w.count && f % 10 == 9; ++i ) {
        const vec3 d = s.w.bodies[i].position - from[i];
        // written so that a body gone to NaN has fallen too
        if(
          !( d.x * d.x + d.z * d.z < most * most ) ||
          !( rotate( up[i], s.w.bodies[i].rotation ).y > 0.9 )
        ) {
          return false;
        }
      }
    }
    return true;
  }

  void run_tall( tall_kind tall, bool header ) {
    const uint32 heights[] = { 10, 15, 20, 25, 30, 35, 40, 60, 100, 200 };
    const uint32 seeds     = tall == tall_exact ? 1 : quick ? 2 : 10;
    if( header ) {
      std::printf(
        "\n### How tall a stack stands\n\nHow many of 10 stacks still stand after 20 s, by their "
        "height in boxes (exact: the one stack there is); higher is better. exact: 1 m boxes "
        "exactly above each other; placed: each up to 1 cm and 3 degrees off; noisy: hulls of 1 x "
        "0.4 x 0.6 m with points off by up to 0.1 mm, as far off.\n\n"
        "| boxes | solver, manifold, contacts | 10 | 15 | 20 | 25 | 30 | 35 | 40 | 60 | 100 | "
        "200 |\n|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"
      );
    }
    const char *names[] = { "exact", "placed", "noisy", "1 mm rough", "4 mm rough" };
    for( int v = solver_first; v < solver_end; ++v ) {
      solver_now = v == 0 ? solver_soft : solver_avbd;
      for( int k = 0; k < 2; ++k ) {
        const manifold_kind kind = k == 0 ? manifold_kind_face : manifold_kind_cap;
        std::printf( "| %s | %s |", names[tall], kind_name( kind ) );
        // two heights where none stands end the row
        uint32 none = 0;
        for( uint32 h = 0; h < 10; ++h ) {
          uint32 standing = 0;
          for( uint32 seed = 0; seed < seeds && none < 2; ++seed ) {
            standing += stands( kind, tall, heights[h], seed ) ? 1 : 0;
          }
          none = standing > 0 ? 0 : none + 1;
          std::printf( " %u |", standing );
        }
        std::printf( "\n" );
        std::fflush( stdout );
      }
    }
  }

  // ---- A stack built by dropping boxes ----

  fp64 drop_gap  = 0.03; // m above the stack
  fp64 drop_wait = 2;    // s before the next one

  // A stack that boxes are dropped on one at a time, each above the box on top at the time.
  struct growing_stack {
    sim              s;
    tall_kind        tall;
    uint32           seed, count; // the boxes dropped so far, bodies 1 to count
    fp64             half;        // the top box's height above its centre
    vec3            *up;          // each box's own direction that was up when it was dropped
    xor_shift::Rng32 rng;
  };

  growing_stack start_growing(
    manifold_kind kind, tall_kind tall, uint32 seed, uint32 most, mem::growing_arena &arena,
    mem::growing_arena &scratch
  ) {
    growing_stack g = { make_sim( most + 1, 4 * most + 64, kind, arena ),
                        tall,
                        seed,
                        0,
                        0,
                        arena.push_array<vec3>( most + 1 ),
                        xor_shift::Rng32( 13579u + seed * 1000 ) };
    apply_mode( g.s );
    add_ground( g.s, scratch );
    return g;
  }

  void drop_box( growing_stack &g, mem::growing_arena &arena, mem::growing_arena &scratch ) {
    vec3 at = g.count > 0 ? g.s.w.bodies[g.count].position : vec3( 0, 0, 0 );
    at.y += g.half + drop_gap * scene_size;
    fp64 yaw = 0;
    if( g.tall != tall_exact ) {
      at.x += g.rng.drand( -0.01, 0.01 ) * scene_size;
      at.z += g.rng.drand( -0.01, 0.01 ) * scene_size;
      yaw = g.rng.drand( -0.05, 0.05 );
    }
    quat q = quat::rotation_y( yaw );
    ++g.count;
    if( g.tall >= tall_noisy ) {
      const hull_data *h =
        make_kind_hull( tall_hull( g.tall ), g.seed * 1000 + g.count, arena, scratch );
      q                  = resting_turn( h, yaw );
      const hull_span sp = span_of( h, q );
      at.y -= sp.low;
      g.half = sp.high;
      add_body( g.s.w, make_hull( at, q, h ), 1000, scratch );
    } else {
      at.y += 0.5 * scene_size;
      g.half = 0.5 * scene_size;
      add_body( g.s.w, make_box( at, q, vec3( 0.5, 0.5, 0.5 ) * scene_size ), 1000, scratch );
    }
    g.up[g.count] = rotate( vec3( 0, 1, 0 ), conj( q ) );
  }

  // Whether the stack has collapsed: a box is more than half a box beside the one below it, or
  // tips by more than 25 degrees.
  bool has_collapsed( const growing_stack &g ) {
    const fp64 reach = ( g.tall >= tall_noisy ? 0.3 : 0.5 ) * scene_size;
    for( uint32 i = 1; i <= g.count; ++i ) {
      const body &b = g.s.w.bodies[i];
      const vec3  d = b.position - g.s.w.bodies[i > 1 ? i - 1 : 1].position;
      // written so that a body gone to NaN has fallen too
      if(
        !( d.x * d.x + d.z * d.z < reach * reach ) || !( rotate( g.up[i], b.rotation ).y > 0.9 )
      ) {
        return true;
      }
    }
    return false;
  }

  struct grown {
    uint32 stood; // the boxes before the drop that ended the stack, at most `most`
    fp64   us;    // the whole step's time, contacts too, while the stack had at most 10 boxes
  };

  // Drops boxes until the stack collapses.
  grown grow_stack( manifold_kind kind, tall_kind tall, uint32 seed, uint32 most ) {
    mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
      scratch( 1 << 20, 1 << 20, 1ull << 30 );
    growing_stack g = start_growing( kind, tall, seed, most, arena, scratch );
    grown r = { most, 0 };
    while( g.count < most ) {
      drop_box( g, arena, scratch );
      for( uint32 f = 0; f < steps_of( drop_wait * scene_time() ); ++f ) {
        step( g.s, scratch );
        if( f % 10 == 9 && has_collapsed( g ) ) {
          r.stood = g.count - 1;
          return r;
        }
      }
      if( g.count <= 10 ) {
        r.us = 1e6 * ( g.s.solver_seconds + g.s.contact_seconds ) / g.s.steps;
      }
    }
    return r;
  }

  // record=FILE with grow: stacks of the first seed for playback.py, at most 75 boxes. A run
  // stands still from 6 s after its collapse.
  void record_grow() {
    struct grow_scene {
      const char   *name;
      tall_kind     tall;
      manifold_kind kind;
    };
    const grow_scene scenes[] = {
      { "1 m boxes", tall_placed, common_kind },
      { "uneven hulls, face manifold", tall_noisy, manifold_kind_face },
      { "uneven hulls, cap manifold", tall_noisy, manifold_kind_cap },
    };
    const uint32       most   = quick ? 6 : 75;
    const uint32       frames = uint32( 60 * ( most * drop_wait + 6 ) );
    const run_settings before = settings_now();
    for( const grow_scene &w : scenes ) {
      if( !take_scene( rec ) ) {
        continue;
      }
      std::fprintf(
        rec.file, "scene %u Stacks built box by box|%s\ngrows\n", rec.seen - 1, w.name
      );
      for( uint32 i = 0; i < page_run_count; ++i ) {
        const page_run    &r = page_runs[i];
        mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
          scratch( 1 << 20, 1 << 20, 1ull << 30 );
        set_page_run( r, before );
        if( i == 0 ) {
          // every box the runs may drop, for its shape
          growing_stack all = start_growing( w.kind, w.tall, 0, most, arena, scratch );
          while( all.count < most ) {
            drop_box( all, arena, scratch );
          }
          record_bodies( rec, all.s );
        }
        growing_stack g     = start_growing( w.kind, w.tall, 0, most, arena, scratch );
        const uint32  every = uint32( r.rate / 60 + 0.5 ), wait = uint32( 60 * drop_wait + 0.5 );
        uint32        fell  = 0; // frames since the collapse
        std::fprintf( rec.file, "run %s\n", r.name );
        start_frames( rec, frames, frame_values( g.s, most ) );
        for( uint32 f = 0; f < frames; ++f ) {
          if( fell == 0 && f % wait == 0 && g.count < most ) {
            drop_box( g, arena, scratch );
          }
          for( uint32 k = 0; k < every && fell < 360; ++k ) {
            step( g.s, scratch );
          }
          if( fell > 0 || has_collapsed( g ) ) {
            ++fell;
          }
          // the boxes that stand, or less than 0: those that stood before the last drop
          const fp64 stood = fell > 0 ? -fp64( g.count - 1 ) : fp64( g.count );
          record_frame( rec, g.s, 1, nullptr, most - g.count, stood );
        }
        end_run( rec, g.s );
      }
    }
    put_back( before );
  }

  void run_grow( tall_kind tall, bool header, int first_kind = 0, uint32 highest_stack = 150 ) {
    const uint32 most  = quick ? 12 : highest_stack;
    const uint32 seeds = tall == tall_exact ? 1 : quick ? 2 : 10;
    if( header ) {
      std::printf(
        "\n### A stack built by dropping boxes\n\nBoxes dropped one at a time from %.0f mm above "
        "the stack, %.0f s apart, until it collapses: how many stood before the drop that ended "
        "it, at most %u; higher is better. The mean, fewest and most of 10 stacks (exact: the one "
        "there is). The boxes as in the tall stacks.\n\n"
        "| boxes | solver, manifold, contacts | mean | fewest | most |\n"
        "|---|---|---:|---:|---:|\n",
        1000 * drop_gap, drop_wait, most
      );
    }
    const char *names[] = { "exact", "placed", "noisy", "1 mm rough", "4 mm rough" };
    for( int v = solver_first; v < solver_end; ++v ) {
      solver_now = v == 0 ? solver_soft : solver_avbd;
      for( int k = first_kind; k < 2; ++k ) {
        const manifold_kind kind   = k == 0 ? manifold_kind_face : manifold_kind_cap;
        uint32              fewest = ~0u, highest = 0, sum = 0;
        for( uint32 seed = 0; seed < seeds; ++seed ) {
          const uint32 n = grow_stack( kind, tall, seed, most ).stood;
          fewest         = std::min( fewest, n );
          highest        = std::max( highest, n );
          sum += n;
        }
        std::printf(
          "| %s | %s | %.1f | %u | %u |\n", names[tall], kind_name( kind ), fp64( sum ) / seeds,
          fewest, highest
        );
        std::fflush( stdout );
      }
    }
  }

  // The same at the page's three levels of cost, on the cap manifold.
  void run_grow_levels() {
    const uint32       most = quick ? 12 : 150, seeds = quick ? 2 : 10;
    const run_settings before = settings_now();
    std::printf(
      "\n### A stack built by dropping boxes, at three levels of cost\n\nAs above, on the cap "
      "manifold, with the page's settings: the boxes that stood, the mean of %u stacks and the "
      "fewest and most, higher is better; and the whole step's time, contacts too, while the "
      "stack had at most 10 boxes, us, lower is better.\n\n"
      "| run | placed | uneven | us, placed | us, uneven |\n|---|---:|---:|---:|---:|\n",
      seeds
    );
    for( uint32 k = 2; k < page_run_count; ++k ) {
      const tall_kind kinds[2] = { tall_placed, tall_noisy };
      uint32          sum[2] = { 0, 0 }, fewest[2] = { most, most }, highest[2] = { 0, 0 };
      fp64            us[2] = { 0, 0 };
      set_page_run( page_runs[k], before );
      for( uint32 t = 0; t < 2; ++t ) {
        for( uint32 seed = 0; seed < seeds; ++seed ) {
          const grown g = grow_stack( manifold_kind_cap, kinds[t], seed, most );
          sum[t] += g.stood;
          us[t] += g.us / seeds;
          fewest[t]  = std::min( fewest[t], g.stood );
          highest[t] = std::max( highest[t], g.stood );
        }
      }
      std::printf(
        "| %s | %.1f (%u-%u) | %.1f (%u-%u) | %.1f | %.1f |\n", page_runs[k].name,
        fp64( sum[0] ) / seeds, fewest[0], highest[0], fp64( sum[1] ) / seeds, fewest[1],
        highest[1], us[0], us[1]
      );
      std::fflush( stdout );
    }
    put_back( before );
  }

  // ---- The two manifolds over many random hulls ----

  // One solver on one manifold over the seeds of a scene.
  struct manifold_score {
    fp64   drift, worst; // the furthest any hull drifted while measured, mm: its mean and most
    uint32 moved;        // the seeds where one drifted more than 10 mm
    fp64   speed;        // the bodies' mean speed while measured, mm/s
    fp64   depth;        // the deepest overlap at the end, mm: its mean
    fp64   contact_us, solver_us; // per step while measured
    fp64   landing_us;            // contacts per step before that, while things fall and settle
    fp64   points;                // per touching pair
  };

  // scene: a hull kind for its stack, ten more for its row, 20 for the pit, 21 for the pit of
  // rough boxes, 22 for small hulls on a large one, 23 with small ones under it too.
  manifold_score score_manifold( manifold_kind kind, uint32 scene, uint32 seeds ) {
    manifold_score r = {};
    for( uint32 seed = 0; seed < seeds; ++seed ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1ull << 32 ),
        scratch( 1 << 20, 1 << 20, 1ull << 30 );
      sim s = make_sim( 64, 1024, kind, arena );
      apply_mode( s );
      if( scene >= 22 ) {
        scene_size_mix( s, arena, scratch, seed, scene == 23 );
      } else if( scene >= 20 ) {
        scene_hull_pit( s, arena, scratch, seed, scene == 21 );
      } else if( scene >= 10 ) {
        scene_hull_row( s, hull_kind( scene - 10 ), 8, arena, scratch, seed );
      } else {
        scene_hull_stack( s, hull_kind( scene ), 5, arena, scratch, seed );
      }
      const uint32 settle = steps_of( ( scene >= 20 ? 8 : settle_seconds ) * scene_time() );
      const uint32 steps  = steps_of( ( quick ? 2 : rest_seconds_full ) * scene_time() );
      run_steps( s, settle, scratch );
      const fp64 contacts = s.contact_seconds, solving = s.solver_seconds;
      vec3      *from  = arena.push_array<vec3>( s.w.count );
      fp64       speed = 0, moving = 0;
      for( uint32 i = 0; i < s.w.count; ++i ) {
        from[i] = s.w.bodies[i].position;
        moving += is_static( s.w.bodies[i] ) ? 0 : 1;
      }
      for( uint32 f = 0; f < steps; ++f ) {
        step( s, scratch );
        for( uint32 i = 0; i < s.w.count; ++i ) {
          speed += 1000 * len( s.w.bodies[i].velocity ) / ( moving * steps );
        }
      }
      fp64 drift = 0, depth = 0, points = 0, pairs = 0;
      for( uint32 i = 0; i < s.w.count; ++i ) {
        drift = std::fmax( drift, 1000 * len( s.w.bodies[i].position - from[i] ) );
      }
      for( uint32 i = 0; i < s.w.contacts.count; ++i ) {
        const contact_pair &c = s.w.contacts.items[i];
        depth                 = std::fmax( depth, depth_mm( s, c.a, c.b ) );
        points += c.m.count;
        pairs += c.m.count > 0 ? 1 : 0;
      }
      r.drift += drift / seeds;
      r.worst = std::fmax( r.worst, drift );
      r.moved += drift > 10 * scene_size ? 1 : 0;
      r.speed += speed / seeds;
      r.depth += depth / seeds;
      r.contact_us += 1e6 * ( s.contact_seconds - contacts ) / ( steps * seeds );
      r.solver_us += 1e6 * ( s.solver_seconds - solving ) / ( steps * seeds );
      r.landing_us += 1e6 * contacts / ( settle * seeds );
      r.points += points / ( std::fmax( pairs, 1.0 ) * seeds );
    }
    return r;
  }

  void run_manifolds( uint32 scene, uint32 seeds, bool header, int first_kind = 0 ) {
    if( header ) {
      std::printf(
        "\n### The two manifolds over random hulls\n\nEach row over %u sets of random hulls "
        "(the pit %u), measured for %.0f s after settling (stacks and rows %.0f s, the pit 8). "
        "Drift: the furthest any hull got, mm, the mean over the sets and the most. Moved: the "
        "sets where one got further than 10 mm. Speed: the mean, mm/s. Overlap: the deepest at "
        "the end, mm. Times: us per step. Lower is better in all but points, per touching "
        "pair.\n\n| scene | solver, manifold, contacts | drift | most | moved | speed | overlap | "
        "contacts us | while landing | solver us | points |\n"
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n",
        seeds, ( seeds + 1 ) / 2, quick ? 2.0 : rest_seconds_full, settle_seconds
      );
    }
    char name[64];
    if( scene >= 20 ) {
      std::snprintf( name, sizeof( name ),
        scene == 23 ? "small on and under a large" :
        scene == 22 ? "small on a large" :
        scene == 21 ? "pit of 48, rough" :
                      "pit of 48"
      );
    } else {
      std::snprintf(
        name, sizeof( name ), "%s, %s", scene >= 10 ? "row" : "stack",
        hull_kind_name( hull_kind( scene % 10 ) )
      );
    }
    const manifold_kind kinds[2] = { manifold_kind_face, manifold_kind_cap };
    for( int v = solver_first; v < solver_end; ++v ) {
      solver_now = v == 0 ? solver_soft : solver_avbd;
      for( int k = first_kind; k < 2; ++k ) {
        const manifold_score r =
          score_manifold( kinds[k], scene, scene >= 20 ? ( seeds + 1 ) / 2 : seeds );
        std::printf(
          "| %s | %s | %.3f | %.2f | %u | %.3f | %.2f | %.2f | %.2f | %.2f | %.2f |\n", name,
          kind_name( kinds[k] ), r.drift, r.worst, r.moved, r.speed, r.depth, r.contact_us,
          r.landing_us, r.solver_us, r.points
        );
      }
    }
  }
} // namespace

int main( int argc, char **argv ) {
  for( int i = 1; i < argc; ++i ) {
    if( std::strcmp( argv[i], "library" ) == 0 ) {
      compare_library = true;
    }
    if( std::strcmp( argv[i], "quick" ) == 0 ) {
      quick = true;
    }
    if( std::strncmp( argv[i], "size=", 5 ) == 0 ) {
      scene_size = std::atof( argv[i] + 5 );
    }
    if( std::strncmp( argv[i], "sizescene=", 10 ) == 0 ) {
      size_scene = std::atoi( argv[i] + 10 );
    }
    if( std::strncmp( argv[i], "stillangle=", 11 ) == 0 ) {
      contact_overrides.face.still_angle = std::atof( argv[i] + 11 );
      contact_overrides.cap.still_angle  = std::atof( argv[i] + 11 );
    }
    if( std::strncmp( argv[i], "dropgap=", 8 ) == 0 ) {
      drop_gap = std::atof( argv[i] + 8 ) / 1000;
    }
    if( std::strncmp( argv[i], "dropwait=", 9 ) == 0 ) {
      drop_wait = std::atof( argv[i] + 9 );
    }
    if( std::strncmp( argv[i], "seeds=", 6 ) == 0 ) {
      manifold_seeds = uint32( std::atoi( argv[i] + 6 ) );
    }
    if( std::strcmp( argv[i], "frozen" ) == 0 ) {
      frozen = true;
    }
    if( std::strncmp( argv[i], "substeps=", 9 ) == 0 ) {
      overrides.substeps = uint32( std::atoi( argv[i] + 9 ) );
    }
    if( std::strncmp( argv[i], "hertzshare=", 11 ) == 0 ) {
      overrides.hertz_share = std::atof( argv[i] + 11 );
    }
    if( std::strncmp( argv[i], "hertz=", 6 ) == 0 ) {
      overrides.contact_hertz = std::atof( argv[i] + 6 );
    }
    if( std::strncmp( argv[i], "damping=", 8 ) == 0 ) {
      overrides.contact_damping = std::atof( argv[i] + 8 );
    }
    if( std::strncmp( argv[i], "contactreach=", 13 ) == 0 ) {
      reach_given = std::atof( argv[i] + 13 );
    }
    if( std::strncmp( argv[i], "jointdamping=", 13 ) == 0 ) {
      overrides.joint_damping = std::atof( argv[i] + 13 );
    }
    if( std::strncmp( argv[i], "lanes=", 6 ) == 0 ) {
      overrides.lanes = avbd_overrides.lanes = uint32( std::atoi( argv[i] + 6 ) );
    }
    if( std::strncmp( argv[i], "stopat=", 7 ) == 0 ) {
      avbd_overrides.stop_at = 1e-3 * std::atof( argv[i] + 7 );
    }
    if( std::strncmp( argv[i], "freestopat=", 11 ) == 0 ) {
      avbd_overrides.free_stop_at = 1e-3 * std::atof( argv[i] + 11 );
    }
    if( std::strcmp( argv[i], "notwist" ) == 0 ) {
      overrides.twist = false;
    }
    // the manifolds' history options: nohistory, nostill (no pose shortcut), coldquery (no warm
    // contact query), noseed (the cap's warm choice off)
    if( std::strcmp( argv[i], "nohistory" ) == 0 ) {
      contact_overrides.history = false;
    }
    if( std::strcmp( argv[i], "nostill" ) == 0 ) {
      contact_overrides.face.still_move = 0;
      contact_overrides.cap.still_move  = 0;
    }
    if( std::strcmp( argv[i], "coldquery" ) == 0 ) {
      contact_overrides.face.warm_query = false;
      contact_overrides.cap.warm_query  = false;
    }
    if( std::strcmp( argv[i], "noseed" ) == 0 ) {
      contact_overrides.cap.warm_reach = 0;
    }
    // the cap's candidates from the deep part only (cap_candidates_deep)
    // the manifold grown by the whole reach, its margin on top (before 2026-12-21)
    if( std::strcmp( argv[i], "unfit" ) == 0 ) {
      contact_overrides.fit_band = false;
    }
    if( std::strcmp( argv[i], "jolt" ) == 0 ) {
      contact_overrides.face.far_pick = far_pick_jolt;
      contact_overrides.cap.far_pick  = far_pick_jolt;
    }
    if( std::strcmp( argv[i], "box3d" ) == 0 ) {
      contact_overrides.face.far_pick = far_pick_box3d;
      contact_overrides.cap.far_pick  = far_pick_box3d;
    }
    // the solver cores: one only, and AVBD's options (plan 3-avbd.md)
    if( std::strcmp( argv[i], "soft" ) == 0 ) {
      solver_first = 0;
      solver_end   = 1;
    }
    if( std::strcmp( argv[i], "avbd" ) == 0 ) {
      solver_first = 1;
      solver_end   = 2;
    }
    if( std::strncmp( argv[i], "rolling=", 8 ) == 0 ) {
      overrides.rolling      = std::atof( argv[i] + 8 );
      avbd_overrides.rolling = overrides.rolling;
    }
    if( std::strncmp( argv[i], "softrolling=", 12 ) == 0 ) {
      overrides.rolling = std::atof( argv[i] + 12 );
    }
    if( std::strncmp( argv[i], "rollingreach=", 13 ) == 0 ) {
      avbd_overrides.rolling_reach = std::atof( argv[i] + 13 );
    }
    if( std::strncmp( argv[i], "avbdrolling=", 12 ) == 0 ) {
      avbd_overrides.rolling = std::atof( argv[i] + 12 );
    }
    if( std::strncmp( argv[i], "stickreach=", 11 ) == 0 ) {
      avbd_overrides.stick_reach = std::atof( argv[i] + 11 );
    }
    if( std::strcmp( argv[i], "manifoldfriction" ) == 0 ) {
      avbd_overrides.friction_per_manifold = true;
    }
    if( std::strcmp( argv[i], "pointfriction" ) == 0 ) {
      avbd_overrides.friction_per_manifold = false;
    }
    if( std::strcmp( argv[i], "staticslast" ) == 0 ) {
      avbd_overrides.statics_last = true;
    }
    if( std::strcmp( argv[i], "nostaticslast" ) == 0 ) {
      avbd_overrides.statics_last = false;
    }
    if( std::strcmp( argv[i], "restitution" ) == 0 ) {
      avbd_overrides.restitution = true;
    }
    if( std::strcmp( argv[i], "norestitution" ) == 0 ) {
      avbd_overrides.restitution = false;
    }
    if( std::strcmp( argv[i], "gyro" ) == 0 ) {
      avbd_overrides.gyroscopic = true;
    }
    if( std::strcmp( argv[i], "nogyro" ) == 0 ) {
      avbd_overrides.gyroscopic = false;
    }
    if( std::strcmp( argv[i], "exact" ) == 0 ) {
      avbd_overrides.exact_rotation = true;
    }
    if( std::strcmp( argv[i], "noexact" ) == 0 ) {
      avbd_overrides.exact_rotation = false;
    }
    if( std::strncmp( argv[i], "avbdsteps=", 10 ) == 0 ) {
      avbd_overrides.steps = uint32( std::atoi( argv[i] + 10 ) );
    }
    if( std::strncmp( argv[i], "iterations=", 11 ) == 0 ) {
      avbd_overrides.iterations = uint32( std::atoi( argv[i] + 11 ) );
    }
    if( std::strcmp( argv[i], "params=paper" ) == 0 ) {
      set_avbd_params( avbd_overrides, avbd_params_paper );
    }
    if( std::strcmp( argv[i], "params=demo" ) == 0 ) {
      set_avbd_params( avbd_overrides, avbd_params_demo );
    }
    if( std::strcmp( argv[i], "params=derived" ) == 0 ) {
      set_avbd_params( avbd_overrides, avbd_params_derived );
    }
    if( std::strncmp( argv[i], "perside=", 8 ) == 0 ) {
      avbd_overrides.per_side = uint32( std::atoi( argv[i] + 8 ) );
    }
    if( std::strncmp( argv[i], "budget=", 7 ) == 0 ) {
      budget_only = std::atof( argv[i] + 7 );
    }
    if( std::strncmp( argv[i], "frictionramp=", 13 ) == 0 ) {
      avbd_overrides.friction_ramp = std::atof( argv[i] + 13 );
    }
    if( std::strcmp( argv[i], "nomatchmoving" ) == 0 ) {
      contact_overrides.match_moving = false;
    }
    if( std::strcmp( argv[i], "noslipmemory" ) == 0 ) {
      avbd_overrides.slip_memory = false;
    }
    if( std::strcmp( argv[i], "nostick" ) == 0 ) {
      avbd_overrides.stick = false;
    }
    if( std::strcmp( argv[i], "post" ) == 0 ) {
      avbd_overrides.post_stabilise = true;
    }
    if( std::strncmp( argv[i], "alpha=", 6 ) == 0 ) {
      set_one_alpha( avbd_overrides, std::atof( argv[i] + 6 ) );
    }
    if( std::strncmp( argv[i], "contactalpha=", 13 ) == 0 ) {
      avbd_overrides.contact_alpha = std::atof( argv[i] + 13 );
    }
    if( std::strncmp( argv[i], "frictionalpha=", 14 ) == 0 ) {
      avbd_overrides.friction_alpha = std::atof( argv[i] + 14 );
    }
    if( std::strncmp( argv[i], "jointalpha=", 11 ) == 0 ) {
      avbd_overrides.joint_alpha = std::atof( argv[i] + 11 );
    }
    if( std::strncmp( argv[i], "links=", 6 ) == 0 ) {
      chain_links = std::atoi( argv[i] + 6 );
    }
    if( std::strcmp( argv[i], "manifold=face" ) == 0 ) {
      common_kind = manifold_kind_face;
    }
    if( std::strcmp( argv[i], "manifold=cap" ) == 0 ) {
      common_kind = manifold_kind_cap;
    }
    if( std::strncmp( argv[i], "rate=", 5 ) == 0 ) {
      step_rate = std::atof( argv[i] + 5 );
    }
    if( std::strcmp( argv[i], "shakeavg" ) == 0 ) {
      avbd_overrides.shake         = true;
      avbd_overrides.shake_average = true;
    }
    if( std::strncmp( argv[i], "thetabeta=", 10 ) == 0 ) {
      avbd_overrides.trapezoid  = true;
      avbd_overrides.theta_beta = std::atof( argv[i] + 10 );
    }
    if( std::strncmp( argv[i], "free=", 5 ) == 0 ) {
      avbd_overrides.free_iterations = uint32( std::atoi( argv[i] + 5 ) );
    }
    if( std::strncmp( argv[i], "restore=", 8 ) == 0 ) {
      avbd_overrides.restore = std::atof( argv[i] + 8 );
    }
    if( std::strcmp( argv[i], "trapezoid" ) == 0 ) {
      avbd_overrides.trapezoid = true;
    }
    if( std::strcmp( argv[i], "shake" ) == 0 ) {
      avbd_overrides.shake = true;
    }
    if( std::strcmp( argv[i], "midpoint" ) == 0 ) {
      avbd_overrides.midpoint = true;
    }
    if( std::strcmp( argv[i], "notouchtree" ) == 0 ) {
      avbd_overrides.touch_bdf2 = avbd_overrides.tree_solve = false;
    }
    if( std::strcmp( argv[i], "touchbdf2" ) == 0 ) {
      avbd_overrides.touch_bdf2 = avbd_overrides.tree_solve = true;
    }
    if( std::strncmp( argv[i], "impact=", 7 ) == 0 ) {
      avbd_overrides.impact_speed = std::atof( argv[i] + 7 );
    }
    if( std::strncmp( argv[i], "touchstart=", 11 ) == 0 ) {
      touch_start = uint32( std::atoi( argv[i] + 11 ) );
    }
    if( std::strcmp( argv[i], "touchhinges" ) == 0 ) {
      touch_hinges = true;
    }
    if( std::strncmp( argv[i], "touchscene=", 11 ) == 0 ) {
      touch_only = std::atoi( argv[i] + 11 );
    }
    if( std::strcmp( argv[i], "treesolve" ) == 0 ) {
      avbd_overrides.tree_solve = true;
    }
    if( std::strcmp( argv[i], "bdf2" ) == 0 ) {
      avbd_overrides.bdf2 = true;
    }
    if( std::strcmp( argv[i], "noproject" ) == 0 ) {
      project_soft = avbd_overrides.project.enabled = false;
    }
    if( std::strcmp( argv[i], "project" ) == 0 ) {
      project_soft = avbd_overrides.project.enabled = true;
    }
    if( std::strcmp( argv[i], "avbdproject" ) == 0 ) {
      avbd_overrides.project.enabled = true;
    }
    if( std::strcmp( argv[i], "softproject" ) == 0 ) {
      project_soft = true;
    }
    if( std::strcmp( argv[i], "projectnospeed" ) == 0 ) {
      avbd_overrides.project.speed = false;
    }
    if( std::strcmp( argv[i], "projectnohold" ) == 0 ) {
      avbd_overrides.project.hold = false;
    }
    if( std::strncmp( argv[i], "projectjointshare=", 18 ) == 0 ) {
      avbd_overrides.project.joint_share = std::atof( argv[i] + 18 );
    }
    if( std::strcmp( argv[i], "projectnotrees" ) == 0 ) {
      avbd_overrides.project.joint_trees = false;
    }
    if( std::strncmp( argv[i], "projectjoints=", 14 ) == 0 ) {
      avbd_overrides.project.joint_passes = uint32( std::atoi( argv[i] + 14 ) );
    }
    if( std::strncmp( argv[i], "projectshare=", 13 ) == 0 ) {
      avbd_overrides.project.share = std::atof( argv[i] + 13 );
    }
    if( std::strncmp( argv[i], "projectkeep=", 12 ) == 0 ) {
      avbd_overrides.project.keep = std::atof( argv[i] + 12 );
    }
    if( std::strncmp( argv[i], "jointwarm=", 10 ) == 0 ) {
      avbd_overrides.joint_warm_alpha = std::atof( argv[i] + 10 );
    }
    if( std::strcmp( argv[i], "jointwarmrule" ) == 0 ) {
      avbd_overrides.joint_warm_by_iterations = true;
    }
    if( std::strcmp( argv[i], "warmrule" ) == 0 ) {
      avbd_overrides.warm_by_iterations = true;
      avbd_overrides.warm_alpha         = -1;
    }
    if( std::strcmp( argv[i], "warmfixed" ) == 0 ) {
      avbd_overrides.warm_by_iterations = false;
    }
    if( std::strncmp( argv[i], "warmalpha=", 10 ) == 0 ) {
      avbd_overrides.warm_alpha = std::atof( argv[i] + 10 );
    }
    if( std::strncmp( argv[i], "normalfade=", 11 ) == 0 ) {
      avbd_overrides.normal_fade = std::atof( argv[i] + 11 );
    }
    if( std::strncmp( argv[i], "frictionfade=", 13 ) == 0 ) {
      avbd_overrides.friction_fade = std::atof( argv[i] + 13 );
    }
    if( std::strncmp( argv[i], "beta=", 5 ) == 0 ) {
      avbd_overrides.beta = std::atof( argv[i] + 5 );
    }
    if( std::strncmp( argv[i], "kstart=", 7 ) == 0 ) {
      avbd_overrides.start_scale = std::atof( argv[i] + 7 );
    }
    if( std::strncmp( argv[i], "knormal=", 8 ) == 0 ) {
      avbd_overrides.normal_start = std::atof( argv[i] + 8 );
    }
    if( std::strncmp( argv[i], "kramp=", 6 ) == 0 ) {
      avbd_overrides.beta_scale = std::atof( argv[i] + 6 );
    }
    if( std::strncmp( argv[i], "kmax=", 5 ) == 0 ) {
      avbd_overrides.max_scale = std::atof( argv[i] + 5 );
    }
    if( std::strcmp( argv[i], "deep" ) == 0 ) {
      contact_overrides.cap.candidates = cap_candidates_deep;
    }
    if( std::strncmp( argv[i], "rough=", 6 ) == 0 ) {
      contact_overrides.cap.rough_limit = std::atof( argv[i] + 6 );
    }
    if( std::strncmp( argv[i], "touch=", 6 ) == 0 ) {
      contact_overrides.cap.touch_tilt = std::atof( argv[i] + 6 );
    }
    if( std::strncmp( argv[i], "toucharea=", 10 ) == 0 ) {
      contact_overrides.cap.touch_area = std::atof( argv[i] + 10 );
    }
    if( std::strncmp( argv[i], "points=", 7 ) == 0 ) {
      contact_overrides.cap.point_limit = uint32( std::atoi( argv[i] + 7 ) );
    }
    if( std::strncmp( argv[i], "carry=", 6 ) == 0 ) {
      contact_overrides.cap.carry_sink = std::atof( argv[i] + 6 );
    }
    if( std::strncmp( argv[i], "deep=", 5 ) == 0 ) {
      contact_overrides.cap.candidates = cap_candidates_deep;
      contact_overrides.cap.deep_share = std::atof( argv[i] + 5 );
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
  const avbd_options &ao       = avbd_overrides;
  char                warm[48];
  if( ao.warm_by_iterations && ao.warm_alpha < 0 ) {
    std::snprintf( warm, sizeof( warm ), "1 - 1/iterations" );
  } else if( ao.warm_by_iterations ) {
    std::snprintf( warm, sizeof( warm ), "1 - 1/iterations, at most %g", ao.warm_alpha );
  } else {
    std::snprintf( warm, sizeof( warm ), "%g", alpha_or( ao.warm_alpha, ao ) );
  }
  char joint_warm[32];
  if( ao.joint_warm_alpha >= 0 ) {
    std::snprintf( joint_warm, sizeof( joint_warm ), "%g", ao.joint_warm_alpha );
  } else if( ao.joint_warm_by_iterations ) {
    std::snprintf( joint_warm, sizeof( joint_warm ), "1 - 1/iterations" );
  } else {
    std::snprintf( joint_warm, sizeof( joint_warm ), "as contacts" );
  }
  char projected[96];
  if( avbd_overrides.project.enabled || project_soft ) {
    std::snprintf(
      projected, sizeof( projected ), "; overlaps projected apart before %s, share %g, past %g mm",
      avbd_overrides.project.enabled && project_soft ? "both" :
      avbd_overrides.project.enabled                           ? "avbd" :
                                                         "soft",
      avbd_overrides.project.share, avbd_overrides.project.keep * 1000
    );
  } else {
    projected[0] = 0;
  }
  std::printf(
    "## The soft step and AVBD\n\nsoft: Box3D's soft step at 60 Hz with 4 substeps; contacts at "
    "30 Hz, damping ratio 10. avbd: one step at 60 Hz, %u iterations (%u by BDF2 for free joint trees), the %s parameters (alpha: "
    "contact %g, friction %g, joint %g, warm %s, joint warm %s; beta %g)%s%s.\n",
    ao.iterations, ao.free_iterations, avbd_params_name( ao.params ), alpha_or( ao.contact_alpha, ao ),
    alpha_or( ao.friction_alpha, ao ), alpha_or( ao.joint_alpha, ao ), warm, joint_warm,
    ao.params == avbd_params_derived ? ao.beta_scale : ao.beta,
    ao.post_stabilise ? ", post stabilised" : "", projected
  );
  for( int m = 0; m < 2; ++m ) {
    mode = modes[m];
    if( wants( argc, argv, "basics" ) ) {
      for( int v = solver_first; v < solver_end; ++v ) {
        solver_now = solvers[v];
        run_basics( m == 0 && v == solver_first );
      }
    }
    if( wants( argc, argv, "stack" ) ) {
      for( int k = 0; k < 2; ++k ) {
        for( int v = solver_first; v < solver_end; ++v ) {
          solver_now = solvers[v];
          run_stack( kinds[k], m == 0 && k == 0 && v == solver_first );
        }
      }
    }
    if( wants( argc, argv, "pyramid" ) ) {
      for( int k = 0; k < 2; ++k ) {
        for( int v = solver_first; v < solver_end; ++v ) {
          solver_now = solvers[v];
          run_pyramid( kinds[k], m == 0 && k == 0 && v == solver_first );
        }
      }
    }
    if( wants( argc, argv, "chain" ) ) {
      const fp64 ratios[3] = { 1, 100, 1000 };
      for( int k = 0; k < 2; ++k ) {
        for( int r = 0; r < 3; ++r ) {
          for( int v = solver_first; v < solver_end; ++v ) {
            solver_now = solvers[v];
            run_chain( kinds[k], ratios[r], m == 0 && k == 0 && r == 0 && v == solver_first );
          }
        }
      }
    }
    if( wants( argc, argv, "ratio" ) ) {
      const fp64 ratios[3] = { 1, 100, 1000 };
      for( int k = 0; k < 2; ++k ) {
        for( int r = 0; r < 3; ++r ) {
          for( int v = solver_first; v < solver_end; ++v ) {
            solver_now = solvers[v];
            run_ratio( kinds[k], ratios[r], m == 0 && k == 0 && r == 0 && v == solver_first );
          }
        }
      }
    }
    if( wants( argc, argv, "slope" ) ) {
      const fp64 shares[2] = { 1.1, 0.9 };
      for( int k = 0; k < 2; ++k ) {
        for( int r = 0; r < 2; ++r ) {
          for( int v = solver_first; v < solver_end; ++v ) {
            solver_now = solvers[v];
            run_slope( kinds[k], shares[r], m == 0 && k == 0 && r == 0 && v == solver_first );
          }
        }
      }
    }
    if( wants( argc, argv, "overlap" ) ) {
      const fp64 depths[3] = { 0.05, 0.2, 0.5 };
      for( int k = 0; k < 2; ++k ) {
        for( int r = 0; r < 3; ++r ) {
          for( int v = solver_first; v < solver_end; ++v ) {
            solver_now = solvers[v];
            run_deep( kinds[k], depths[r], m == 0 && k == 0 && r == 0 && v == solver_first );
          }
        }
      }
    }
    if( wants( argc, argv, "piles" ) ) {
      for( int v = solver_first; v < solver_end; ++v ) {
        solver_now = solvers[v];
        for( int k = 0; k < 2; ++k ) {
          run_piles( kinds[k], m == 0 && k == 0 && v == solver_first );
        }
      }
    }
    if( m == 0 && wants( argc, argv, "spring" ) ) {
      for( int v = solver_first; v < solver_end; ++v ) {
        solver_now = solvers[v];
        run_spring( kinds[0], v == solver_first );
      }
      for( int v = solver_first; v < solver_end; ++v ) {
        solver_now = solvers[v];
        run_soft_chain( kinds[0], 1 );
        run_soft_chain( kinds[0], 100 );
      }
    }
    // the hinges touch nothing, so the contact modes would only repeat them
    if( m == 0 && wants( argc, argv, "hinge" ) ) {
      for( int v = solver_first; v < solver_end; ++v ) {
        solver_now = solvers[v];
        run_pendulum( kinds[0], v == solver_first );
      }
    }
    if( wants( argc, argv, "roll" ) ) {
      for( int e = 0; e < 2; ++e ) {
        for( int k = 0; k < 2; ++k ) {
          for( int v = solver_first; v < solver_end; ++v ) {
            solver_now = solvers[v];
            run_roll( kinds[k], e == 1, m == 0 && e == 0 && k == 0 && v == solver_first );
          }
        }
      }
    }
    if( wants( argc, argv, "tip" ) ) {
      bool header = true;
      for( int k = 0; k < 2; ++k ) {
        for( uint32 boxes = 1; boxes <= 3; boxes += 2 ) {
          for( int v = solver_first; v < solver_end; ++v ) {
            solver_now = solvers[v];
            run_tip( kinds[k], boxes, m == 0 && k == 0 && boxes == 1 && v == solver_first );
          }
        }
      }
    }
    if( wants( argc, argv, "whirl" ) ) {
      const fp64 spins[3] = { 2, 5, 10 };
      const fp64 mus[2]   = { 0.3, 0.6 };
      for( int k = 0; k < 2; ++k ) {
        for( int u = 0; u < 2; ++u ) {
          for( int r = 0; r < 3; ++r ) {
            for( int v = solver_first; v < solver_end; ++v ) {
              solver_now = solvers[v];
              run_whirl(
                kinds[k], spins[r], mus[u],
                m == 0 && k == 0 && u == 0 && r == 0 && v == solver_first
              );
            }
          }
        }
      }
    }
    if( wants( argc, argv, "slide" ) ) {
      const fp64 speeds[3] = { 1, 5, 10 };
      const fp64 mus[2]    = { 0.3, 0.6 };
      for( int k = 0; k < 2; ++k ) {
        for( int u = 0; u < 2; ++u ) {
          for( int r = 0; r < 3; ++r ) {
            for( int v = solver_first; v < solver_end; ++v ) {
              solver_now = solvers[v];
              run_slide(
                kinds[k], speeds[r], mus[u],
                m == 0 && k == 0 && u == 0 && r == 0 && v == solver_first
              );
            }
          }
        }
      }
    }
    if( wants( argc, argv, "hulls" ) ) {
      // the flat-sided kinds only: a hull on another's curved top falls on any manifold
      for( uint32 h = hull_noisy_box; h < hull_kind_count; ++h ) {
        for( int k = 0; k < 2; ++k ) {
          for( int v = solver_first; v < solver_end; ++v ) {
            solver_now = solvers[v];
            run_hulls(
              kinds[k], hull_kind( h ), true,
              m == 0 && h == hull_noisy_box && k == 0 && v == solver_first
            );
          }
        }
      }
    }
    if( wants( argc, argv, "rows" ) ) {
      for( uint32 h = 0; h < hull_kind_count; ++h ) {
        for( int k = 0; k < 2; ++k ) {
          for( int v = solver_first; v < solver_end; ++v ) {
            solver_now = solvers[v];
            run_hulls(
              kinds[k], hull_kind( h ), false, m == 0 && h == 0 && k == 0 && v == solver_first
            );
          }
        }
      }
    }
    if( named( argc, argv, "tall" ) ) {
      run_tall( tall_exact, m == 0 );
      run_tall( tall_placed, false );
      run_tall( tall_noisy, false );
    }
    if( rec.file == nullptr && named( argc, argv, "grow" ) ) {
      run_grow( tall_exact, m == 0 );
      run_grow( tall_placed, false );
      run_grow( tall_noisy, false );
    }
    if( rec.file == nullptr && named( argc, argv, "rough" ) ) {
      run_grow( tall_rough_1, m == 0 );
      run_grow( tall_rough_4, false );
      const uint32 scenes[5] = {
        hull_rough_box_1, hull_rough_box_4, 10 + hull_rough_box_1, 10 + hull_rough_box_4, 21
      };
      for( int i = 0; i < 5; ++i ) {
        run_manifolds( scenes[i], quick ? 2 : manifold_seeds, m == 0 && i == 0 );
      }
    }
    if( m == 0 && named( argc, argv, "sizes" ) ) {
      const uint32 scenes[6] = {
        hull_noisy_box, hull_rough_box_4, 10 + hull_rough_box_4, 20, 22, 23
      };
      for( int i = 0; i < 6; ++i ) {
        if( size_scene < 0 || uint32( size_scene ) == scenes[i] ) {
          run_manifolds( scenes[i], quick ? 2 : manifold_seeds, i == 0, 1 );
        }
      }
      if( size_scene < 0 || size_scene == 30 ) {
        run_grow( tall_noisy, true, 1, 60 );
      }
      if( size_scene < 0 || size_scene == 31 ) {
        run_grow( tall_rough_4, size_scene == 31, 1, 60 );
      }
    }
    if( named( argc, argv, "manifolds" ) ) {
      const uint32 scenes[8] = { hull_noisy_box,      hull_prism,          10 + hull_sphere,
                                 10 + hull_ellipsoid, 10 + hull_cloud,     10 + hull_noisy_box,
                                 10 + hull_prism,     20 };
      for( int i = 0; i < 8; ++i ) {
        run_manifolds( scenes[i], quick ? 2 : manifold_seeds, m == 0 && i == 0 );
      }
    }
    if( wants( argc, argv, "bounce" ) ) {
      for( int k = 0; k < 2; ++k ) {
        for( int v = solver_first; v < solver_end; ++v ) {
          solver_now = solvers[v];
          run_bounce( kinds[k], true, m == 0 && k == 0 && v == solver_first );
          run_bounce( kinds[k], false, false );
        }
      }
    }
  }
  if( compare_library ) {
    mode = modes[0]; // the library has no slop
  }
  // Only when named: the chain against its exact motion
  for( int i = 1; i < argc; ++i ) {
    if( std::strncmp( argv[i], "record=", 7 ) == 0 ) {
      rec.file = std::fopen( argv[i] + 7, "wb" );
      if( rec.file == nullptr ) {
        std::printf( "can't write %s\n", argv[i] + 7 );
        return 1;
      }
    }
    if( std::strcmp( argv[i], "clock" ) == 0 ) {
      rec.clock = true;
    }
    if( std::strncmp( argv[i], "part=", 5 ) == 0 ) {
      const char *of = std::strchr( argv[i], '/' );
      rec.part       = uint32( std::atoi( argv[i] + 5 ) );
      rec.parts      = of != nullptr ? uint32( std::fmax( std::atoi( of + 1 ), 1 ) ) : 1;
    }
    if( std::strncmp( argv[i], "recordseconds=", 14 ) == 0 ) {
      rec.seconds = std::atof( argv[i] + 14 );
    }
  }
  for( int i = 1; i < argc; ++i ) {
    if( std::strcmp( argv[i], "truth" ) == 0 ) {
      if( rec.file == nullptr ) {
        run_truth_checks();
      }
      const int  links[5]  = { 1, 2, 5, 10, 20 };
      const fp64 ratios[2] = { 1, 100 };
      for( int r = 0; r < 2; ++r ) {
        for( int k = 0; k < 5; ++k ) {
          chain_shape c = {};
          c.heavy       = ratios[r];
          add_links( c, truth_anchor, uint32( links[k] ), 0 );
          run_truth( c );
        }
      }
    }
  }
  for( int i = 1; i < argc; ++i ) {
    if( std::strcmp( argv[i], "branch" ) == 0 ) {
      run_branches();
    }
  }
  for( int i = 1; i < argc; ++i ) {
    if( std::strcmp( argv[i], "touch" ) == 0 && rec.file != nullptr ) {
      record_touch();
    } else if( std::strcmp( argv[i], "touch" ) == 0 ) {
      run_touch();
    }
  }
  for( int i = 1; i < argc; ++i ) {
    if( std::strcmp( argv[i], "mixed" ) == 0 ) {
      run_mixed();
    }
  }
  for( int i = 1; i < argc; ++i ) {
    if( std::strcmp( argv[i], "watch" ) == 0 && rec.file != nullptr ) {
      record_watch();
    }
    if( std::strcmp( argv[i], "grow" ) == 0 && rec.file != nullptr ) {
      record_grow();
    }
  }
  if( rec.file != nullptr ) {
    std::fclose( rec.file );
  }
  if( named( argc, argv, "levels" ) ) {
    run_grow_levels();
  }
  if( solver_end == 2 && solver_first == 0 && wants( argc, argv, "swap" ) ) {
    run_swap();
  }
  // Either or both solvers at the same cost
  if( wants( argc, argv, "fair" ) ) {
    run_fair();
  }
  // AVBD alone, on its own tables
  if( solver_end == 2 ) {
    if( wants( argc, argv, "params" ) ) {
      run_params();
    }
    if( wants( argc, argv, "sweep" ) ) {
      run_sweep();
    }
  }
  if( compare_library ) {
    report_library();
  }
  return 0;
}
