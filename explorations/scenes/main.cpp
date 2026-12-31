// Scenes: a small set of larger scenes on the physics layer, each run with both solvers, and with
// fine steps of both to compare with, timed, and recorded for a page to watch them on. See
// README.md.
//
// Arguments:
//   NAMES          the scenes to run (all without any); list gives their names
//   record=FILE    a recording for playback.py instead of the table
//   clock          with record: no motion, only what each step took
//   threads=N      the steps share their work among N threads (0: one per CPU); all on one without
//   cores          with threads=N: ties each thread to a core of its own, for steadier times
//   trees          instead of the table: how good the broad phase's trees are (trees.h)
//   ladder=N       instead of the table: each scene from N starts on every rung of the ladder of
//                  cheaper steps, a line of numbers per run for ladder.py
//   rung=N         with ladder: only that rung, from 0
//   first=N        with ladder: the first of the starts, 0 if not given

// How often a step gave bodies far more energy than they could have (physics/helpers/hooks.inl).
static unsigned energy_rises = 0;
#define STYX_HOOK_ENERGY_RISE( w, body, count, had, has, moved ) ++energy_rises

#include "scenes.h"
#include "trees.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace styx;
using namespace scenes;

// ---- The runs ----

struct run_kind {
  const char          *name;
  physics::solver_kind solver;
  uint32               per_frame; // steps in 1/60 s
};
static const run_kind runs[] = {
  { "soft step", physics::solver_soft, 1 },
  { "AVBD", physics::solver_avbd, 1 },
  { "fine: soft step at 960 Hz", physics::solver_soft, 16 },
  { "fine: AVBD at 960 Hz", physics::solver_avbd, 16 },
};

enum part : uint32 { part_pairs, part_contacts, part_islands, part_solver, part_grid, part_count };

struct step_times {
  fp64 ms[part_count];
};

// physics::step, its parts timed.
static step_times timed_step(
  stage &s, physics::avbd_state &state, fp64 dt, const physics::step_options &o
) {
  step_times   t    = {};
  const usize  mark = s.scratch.pos();
  timer::Timer clock;
  clock.tick();
  if( s.trip != nullptr ) {
    roam( s.w, *s.trip, o.contacts, s.scratch );
    physics::freeze_outside( s.w, s.scratch );
  }
  t.ms[part_grid]                            = clock.tick();
  const fp64                           ahead = o.contacts.look_ahead ? dt : 0;
  const col::slice<physics::body_pair> pairs =
    physics::find_pairs( s.w, o.contacts.reach, ahead, s.scratch, s.threads );
  t.ms[part_pairs] = clock.tick();
  physics::find_contacts( s.w, pairs, o.contacts, ahead, s.scratch, s.threads );
  t.ms[part_contacts]  = clock.tick();
  const uint32 *island = o.sleep.enabled ? physics::wake_islands( s.w, s.scratch ) : nullptr;
  physics::drop_covered_contacts( s.w, o.seams, s.scratch );
  t.ms[part_islands] = clock.tick();
  if( o.solver == physics::solver_avbd ) {
    physics::avbd_step( s.w, state, dt, o.avbd, s.scratch, s.threads );
  } else {
    physics::soft_step( s.w, dt, o.soft, s.scratch, s.threads );
  }
  t.ms[part_solver] = clock.tick();
  if( island != nullptr ) {
    physics::sleep_islands( s.w, island, dt, o.sleep, s.scratch );
  }
  s.scratch.pop( s.scratch.pos() - mark );
  t.ms[part_islands] += clock.tick();
  physics::update_boxes( s.w, s.scratch, s.threads );
  t.ms[part_pairs] += clock.tick();
  for( fp64 &ms : t.ms ) {
    ms *= 1000;
  }
  return t;
}

// ---- What a frame shows ----

struct readings {
  fp64   gap, overlap; // mm: the widest joint gap, and the deepest contact as the step found it
  uint32 awake, contacts;
  bool   lost; // a body nowhere, or far below
  fp64   done; // the scene's own count
};

static readings read_stage( stage &s ) {
  const physics::world &w = s.w;
  readings              r = {};
  if( s.trip != nullptr ) {
    look_round( w, *s.trip );
  }
  r.done = s.done.count( s );
  for( uint32 i = 0; i < w.joint_count; ++i ) {
    const physics::joint &j = w.joints[i];
    if( !j.used || j.hertz > 0 ) {
      continue;
    }
    const physics::body &a = w.bodies[j.a], &b = w.bodies[j.b];
    const vec3           d =
      a.position + rotate( j.local_a, a.rotation ) - b.position - rotate( j.local_b, b.rotation );
    r.gap = std::fmax( r.gap, 1000 * len( d ) );
  }
  for( uint32 i = 0; i < w.contacts.count; ++i ) {
    for( uint32 k = 0; k < w.contacts.keys[i].count; ++k ) {
      r.overlap = std::fmax( r.overlap, -1000 * w.contacts.manifolds[i].points[k].distance );
    }
  }
  r.contacts = w.contacts.count;
  for( uint32 i = 0; i < w.body_count; ++i ) {
    const physics::body &b = w.bodies[i];
    r.awake += b.used && b.inverse_mass > 0 ? 1 : 0;
    r.lost = r.lost || !( len( b.position ) < 1000 ) || b.position.y < -100;
  }
  return r;
}

// ---- The recording: lines of text, and each run's frames as int32s between them ----

struct recorder {
  FILE  *file;
  bool   clock;
  int32 *now, *last, *before, *out; // `room` each
  uint32 values, frames, room;
};

static void put( recorder &r, fp64 v ) {
  if( r.values == r.room ) {
    mem::helpers::fail( "scenes: a frame has more numbers than there is room for" );
  }
  const fp64 most   = 1e8; // a run that blew up stays readable
  r.now[r.values++] = v > most  ? int32( most ) :
                      v > -most ? int32( std::lround( v ) ) :
                                  -int32( most );
}

static void put_place( recorder &r, const vec3 &p ) {
  put( r, 1000 * p.x );
  put( r, 1000 * p.y );
  put( r, 1000 * p.z );
}

// Each number less its straight course from the two frames before, mostly 0, which packs well.
static void end_frame( recorder &r ) {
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

// Whether a body is recorded in each frame, instead of once: it moves, or is taken away. In a
// world that is loaded in parts all are.
static bool is_shown( const stage &s, uint32 slot ) {
  return s.trip != nullptr || slot == s.gate || !physics::is_static( s.w.bodies[slot] );
}

static void write_shape( FILE *f, const geometric::shape_core &c ) {
  const geometric::shape_params &p = c.params;
  switch( c.type ) {
    case geometric::shape_box: {
      std::fprintf( f, "box %g %g %g", p.box.half_x, p.box.half_y, p.box.half_z );
    } break;
    case geometric::shape_segment: {
      std::fprintf( f, "capsule %g %g", p.segment.half_length, c.radius );
    } break;
    case geometric::shape_cylinder: {
      std::fprintf( f, "cylinder %g %g", p.cylinder.half_height, p.cylinder.radius );
    } break;
    case geometric::shape_hull: {
      const geometric::hull_data &h = *p.hull.data;
      std::fprintf( f, "hull" );
      for( uint32 v = 0; v < h.vertex_count; ++v ) {
        std::fprintf( f, " %.4f %.4f %.4f", fp64( h.x[v] ), fp64( h.y[v] ), fp64( h.z[v] ) );
      }
    } break;
    default: { // a sphere; the scenes have no others
      std::fprintf( f, "ball %g", c.radius );
    } break;
  }
}

// `threads` how many the steps had, where they had a pool; `fixed` a body that stays, its colour,
// position, rotation and shape; `body` one that the frames place, its colour and shape, in their
// order. `part` lines follow the body whose shape is `combined`: position and rotation in it, and
// shape.
static void record_scene( recorder &r, const stage &s, const scene &which ) {
  const camera &v = s.view;
  std::fprintf( r.file, "scene %s|%s\ncounts %s\n", which.name, which.title, s.done.name );
  std::fprintf(
    r.file, "view %g %g %g %g %g %g\n", v.at.x, v.at.y, v.at.z, v.distance, v.yaw, v.pitch
  );
  if( s.threads != nullptr ) {
    std::fprintf( r.file, "threads %u\n", s.threads->of->threads );
  }
  if( s.trip != nullptr ) {
    std::fprintf( r.file, "roams\n" );
  }
  for( uint32 i = 0; i < s.w.body_count; ++i ) {
    const physics::body &b = s.w.bodies[i];
    const vec3           p = b.position;
    const quat           q = b.rotation;
    if( is_shown( s, i ) ) {
      std::fprintf( r.file, "body %u ", s.colour[i] );
    } else {
      std::fprintf(
        r.file, "fixed %u %g %g %g %g %g %g %g ", s.colour[i], p.x, p.y, p.z, q.x, q.y, q.z, q.w
      );
    }
    if( !is_combined( b.core ) ) {
      write_shape( r.file, b.core );
      std::fprintf( r.file, "\n" );
      continue;
    }
    std::fprintf( r.file, "combined\n" );
    for( uint32 k = 0; k < geometric::part_count( b.core ); ++k ) { // where each is in the body
      const shape &part = combined_of( b.core ).parts[k];
      const vec3   at   = part.position;
      const quat   turn = part.rotation;
      std::fprintf(
        r.file, "part %.4f %.4f %.4f %.6f %.6f %.6f %.6f ", at.x, at.y, at.z, turn.x, turn.y,
        turn.z, turn.w
      );
      write_shape( r.file, part.core );
      std::fprintf( r.file, "\n" );
    }
  }
}

// The gap and overlap in 0.1 mm, the bodies awake, the contacts, the scene's count in tenths; then
// for each shown body its state (body_state in roaming.h), its position in mm and its rotation in
// 1/10000. In a scene that `roams` the focus's position and the loaded part's borders, its lower x
// and z and its upper, come before the bodies, in mm.
static void record_frame(
  recorder &r, const stage &s, const readings &now, const uint32 *shown, uint32 count
) {
  put( r, 10 * now.gap );
  put( r, 10 * now.overlap );
  put( r, now.awake );
  put( r, now.contacts );
  put( r, 10 * now.done );
  if( s.trip != nullptr ) {
    const vec3                 origin = moved_origin( *s.trip );
    const geometric::axis_box &in     = s.w.loaded;
    put_place( r, physics::find_body( s.w, s.trip->focus )->position + origin );
    put( r, 1000 * ( in.lower.a[0] + origin.x ) );
    put( r, 1000 * ( in.lower.a[2] + origin.z ) );
    put( r, 1000 * ( in.upper.a[0] + origin.x ) );
    put( r, 1000 * ( in.upper.a[2] + origin.z ) );
  }
  for( uint32 i = 0; i < count; ++i ) {
    const physics::body &b  = s.w.bodies[shown[i]];
    const last_seen      at = s.trip != nullptr ? s.trip->seen[shown[i]] :
                                                  last_seen{
                                                    b.position, b.rotation,
                                                    !b.used  ? state_gone :
                                                    b.asleep ? state_asleep :
                                                               state_awake
                                                  };
    put( r, at.state );
    put_place( r, at.position );
    put( r, 1e4 * at.rotation.x );
    put( r, 1e4 * at.rotation.y );
    put( r, 1e4 * at.rotation.z );
    put( r, 1e4 * at.rotation.w );
  }
  end_frame( r );
}

// ---- Whether what sleeps would stay where it is ----

struct woken {
  uint32 asleep, moved; // the bodies that slept, and those that went further than 10 mm
  fp64   furthest;      // mm
};

// Wakes everything, goes on for a second without sleep, and says how far what slept has gone. A
// body that fell asleep with nothing below it falls. One that something hits in that second counts
// too.
static woken wake_all(
  stage &s, physics::avbd_state &state, fp64 dt, uint32 per_second, physics::step_options o
) {
  physics::world &w     = s.w;
  const uint32    count = w.body_count;
  vec3           *from  = s.arena.push_array<vec3>( count );
  uint8          *slept = s.arena.push_array<uint8>( count );
  woken           r     = {};
  for( uint32 i = 0; i < count; ++i ) {
    from[i]  = w.bodies[i].position;
    slept[i] = w.bodies[i].used && w.bodies[i].asleep ? 1 : 0;
    r.asleep += slept[i];
  }
  o.sleep.enabled = false; // which wakes them
  for( uint32 n = 0; n < per_second; ++n ) {
    act( s, s.seconds + n * dt, dt );
    physics::step( w, &state, dt, o, s.scratch, s.threads );
  }
  for( uint32 i = 0; i < count; ++i ) {
    if( slept[i] && w.bodies[i].used ) {
      const fp64 way = 1000 * len( w.bodies[i].position - from[i] );
      r.moved += way > 10 ? 1 : 0;
      r.furthest = std::fmax( r.furthest, way );
    }
  }
  return r;
}

// ---- Running ----

// What a run lies in.
struct run_memory {
  static constexpr usize room = usize( 1 ) << 32;
  mem::growing_arena     memory, scratch, contacts_a, contacts_b, resting, cells, swapped;
  mem::growing_arena     avbd_a, avbd_b, avbd_resting;

  run_memory()
  : memory( 1 << 20, 1 << 20, room ), scratch( 1 << 20, 1 << 20, room ),
    contacts_a( 1 << 20, 1 << 20, room ), contacts_b( 1 << 20, 1 << 20, room ),
    resting( 1 << 20, 1 << 20, room ), cells( 1 << 20, 1 << 20, room ),
    swapped( 1 << 20, 1 << 20, room ), avbd_a( 1 << 20, 1 << 20, room ),
    avbd_b( 1 << 20, 1 << 20, room ), avbd_resting( 1 << 20, 1 << 20, room ) {}

  void reset() {
    memory.reset();
    scratch.reset();
    contacts_a.reset();
    contacts_b.reset();
    resting.reset();
    cells.reset();
    swapped.reset();
    avbd_a.reset();
    avbd_b.reset();
    avbd_resting.reset();
  }
};

// trees: count those of the first run, and leave out the others.
static void run_scene( const scene &which, recorder *r, bool trees, thr::worker *threads ) {
  run_memory m;
  for( const run_kind &k : runs ) {
    m.reset();
    stage s( m.memory, m.scratch, m.contacts_a, m.contacts_b, m.resting, m.cells, m.swapped );
    energy_rises = 0;
    s.threads    = threads;
    which.build( s );
    for( uint32 i = 0; i < s.w.body_count; ++i ) {
      s.start[i] = s.w.bodies[i].position;
    }
    const uint32        frames = uint32( s.seconds * 60 ), steps = k.per_frame;
    physics::avbd_state state =
      physics::make_avbd_state( s.w, m.memory, m.avbd_a, m.avbd_b, m.avbd_resting );
    physics::step_options o;
    o.solver         = k.solver;
    o.sleep.enabled  = s.sleep;
    const fp64 dt    = 1.0 / ( 60 * steps );
    uint32    *shown = s.arena.push_array<uint32>( s.w.body_count );
    uint32     count = 0;
    for( uint32 i = 0; i < s.w.body_count; ++i ) {
      if( is_shown( s, i ) ) {
        shown[count++] = i;
      }
    }
    const bool   motion = r != nullptr && !r->clock;
    const uint32 parts  = s.trip != nullptr ? part_count : part_grid; // the grid's own is last
    if( r != nullptr ) {
      if( &k == runs ) {
        record_scene( *r, s, which );
      }
      const uint32 values = motion ? ( s.trip != nullptr ? 12 : 5 ) + 8 * count : parts;
      std::fprintf( r->file, "run %s\nframes %u %u\n", k.name, frames, values );
      r->values = r->frames = 0;
    }
    step_times mean  = {};
    fp64       worst = 0, gap = 0, overlap = 0;
    bool       lost     = false;
    fp64       done     = 0;
    tree_tally tally[2] = {};
    for( uint32 f = 0; f < frames; ++f ) {
      step_times spent = {};
      for( uint32 n = 0; n < steps; ++n ) {
        act( s, f / 60.0 + n * dt, dt );
        const step_times t = timed_step( s, state, dt, o );
        for( uint32 p = 0; p < part_count; ++p ) {
          spent.ms[p] += t.ms[p];
        }
        if( trees ) {
          tally_trees( s.w, tally );
        }
      }
      fp64 whole = 0;
      for( uint32 p = 0; p < part_count; ++p ) {
        mean.ms[p] += spent.ms[p] / frames;
        whole += spent.ms[p];
      }
      worst              = std::fmax( worst, whole );
      const readings now = read_stage( s );
      gap                = std::fmax( gap, now.gap );
      overlap            = std::fmax( overlap, now.overlap );
      lost               = lost || now.lost;
      done               = now.done;
      if( motion ) {
        record_frame( *r, s, now, shown, count );
      } else if( r != nullptr ) { // us
        for( uint32 p = 0; p < parts; ++p ) {
          put( *r, 1000 * spent.ms[p] );
        }
        end_frame( *r );
      }
    }
    if( trees ) {
      print_trees( which.name, tally );
      return;
    }
    if( r == nullptr || motion ) {
      const unsigned rises = energy_rises;
      const woken    after = wake_all( s, state, dt, 60 * steps, o );
      if( motion ) {
        std::fprintf( r->file, "woken %u %u %.1f\n", after.asleep, after.moved, after.furthest );
        std::fprintf( r->file, "rises %u\n", rises );
        continue;
      }
      fp64 whole = 0;
      for( fp64 ms : mean.ms ) {
        whole += ms;
      }
      std::printf(
        "| %s | %u | %s | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.1f | %.1f | %u of %u, "
        "%.0f | "
        "%s: %.1f | %u |%s\n",
        which.name, count, k.name, mean.ms[part_pairs], mean.ms[part_contacts],
        mean.ms[part_islands], mean.ms[part_solver], mean.ms[part_grid], whole, worst, gap, overlap,
        after.moved, after.asleep, after.furthest, s.done.name, done, rises,
        lost ? " LOST A BODY" : ""
      );
      std::fflush( stdout );
    }
  }
}

// ---- The ladder ----

// What a game gives up, one rung at a time, when its steps take too long: passes over the contacts
// (the soft step's substeps, AVBD's iterations), then steps. The first of each solver is the
// default. AVBD's last is no rung, as piles then don't come to rest: it shows what goes wrong first
// when too few iterations are left.
struct rung {
  physics::solver_kind solver;
  uint32               passes, per_second;
};
static const rung ladder[] = {
  { physics::solver_soft, 22, 60 }, { physics::solver_soft, 16, 60 },
  { physics::solver_soft, 11, 60 }, { physics::solver_soft, 22, 45 },
  { physics::solver_soft, 22, 30 }, { physics::solver_soft, 16, 30 },
  { physics::solver_soft, 11, 30 }, { physics::solver_avbd, 6, 60 },
  { physics::solver_avbd, 6, 45 },  { physics::solver_avbd, 6, 30 },
  { physics::solver_avbd, 6, 20 },  { physics::solver_avbd, 3, 60 },
};

constexpr uint32 all_rungs = 0xFFFFFFFFu;

// One run on a rung. The starts differ by a push to a side of up to 0.5 % of gravity,
// enough for two runs to go different ways. Prints: scene, solver, passes, steps a second, start;
// bodies lost, rises, the widest gap and the deepest overlap, mm, the fastest body, m/s, the bodies
// awake at the end, those that slept and moved when woken, the furthest, mm, the scene's count, and
// the mean ms for 1/60 s.
static void run_rung( const scene &which, const rung &on, uint32 start, run_memory &m ) {
  m.reset();
  stage s( m.memory, m.scratch, m.contacts_a, m.contacts_b, m.resting, m.cells, m.swapped );
  which.build( s );
  for( uint32 i = 0; i < s.w.body_count; ++i ) {
    s.start[i] = s.w.bodies[i].position;
  }
  const fp64 push = start == 0 ? 0 : 0.01 + 0.04 * std::fmod( 0.618 * start, 1.0 );
  s.w.gravity.x += push * std::cos( 2.4 * start );
  s.w.gravity.z += push * std::sin( 2.4 * start );
  energy_rises = 0;
  physics::avbd_state state =
    physics::make_avbd_state( s.w, m.memory, m.avbd_a, m.avbd_b, m.avbd_resting );
  physics::step_options o;
  o.solver           = on.solver;
  o.sleep.enabled    = s.sleep;
  o.soft.substeps    = on.passes;
  o.avbd.iterations  = on.passes;
  const fp64   dt    = 1.0 / on.per_second;
  const uint32 steps = uint32( s.seconds * on.per_second );
  readings     now   = {};
  fp64         gap = 0, overlap = 0, fastest = 0, ms = 0;
  bool         lost = false;
  for( uint32 n = 0; n < steps && !lost; ++n ) {
    act( s, n * dt, dt );
    const step_times t = timed_step( s, state, dt, o );
    for( const fp64 part : t.ms ) {
      ms += part;
    }
    now     = read_stage( s );
    gap     = std::fmax( gap, now.gap );
    overlap = std::fmax( overlap, now.overlap );
    lost    = now.lost;
    for( uint32 i = 0; i < s.w.body_count; ++i ) {
      fastest = std::fmax( fastest, s.w.bodies[i].used ? len( s.w.bodies[i].velocity ) : 0 );
    }
  }
  const unsigned rises = energy_rises;
  const woken    after = lost ? woken{} : wake_all( s, state, dt, on.per_second, o );
  std::printf(
    "%s %s %u %u %u %d %u %.3f %.3f %.3f %u %u %.2f %.3f %.4f\n", which.name,
    on.solver == physics::solver_soft ? "soft" : "avbd", on.passes, on.per_second, start,
    lost ? 1 : 0, rises, gap, overlap, fastest, now.awake, after.moved, after.furthest, now.done,
    ms / ( s.seconds * 60 )
  );
  std::fflush( stdout );
}

static void run_ladder( const scene &which, uint32 first, uint32 starts, uint32 only ) {
  run_memory m;
  for( const rung &on : ladder ) {
    if( only != all_rungs && &on != ladder + only ) {
      continue;
    }
    for( uint32 start = first; start < first + starts; ++start ) {
      run_rung( which, on, start, m );
    }
  }
}

int main( int argc, char **argv ) {
  const char       *path  = nullptr;
  bool              clock = false, named = false, shared = false, trees = false;
  uint32            starts = 0; // of the ladder, 0 for the table
  uint32            first  = 0;
  uint32            only   = all_rungs;
  thr::pool_options on;
  for( int i = 1; i < argc; ++i ) {
    if( std::strcmp( argv[i], "list" ) == 0 ) {
      for( const scene &s : all_scenes ) {
        std::printf( "%s\n", s.name );
      }
      return 0;
    }
    if( std::strncmp( argv[i], "record=", 7 ) == 0 ) {
      path = argv[i] + 7;
    } else if( std::strcmp( argv[i], "clock" ) == 0 ) {
      clock = true;
    } else if( std::strcmp( argv[i], "cores" ) == 0 ) {
      on.own_cores = true;
    } else if( std::strcmp( argv[i], "trees" ) == 0 ) {
      trees = true;
    } else if( std::strncmp( argv[i], "ladder=", 7 ) == 0 ) {
      starts = uint32( std::strtoul( argv[i] + 7, nullptr, 10 ) );
    } else if( std::strncmp( argv[i], "first=", 6 ) == 0 ) {
      first = uint32( std::strtoul( argv[i] + 6, nullptr, 10 ) );
    } else if( std::strncmp( argv[i], "rung=", 5 ) == 0 ) {
      only = uint32( std::strtoul( argv[i] + 5, nullptr, 10 ) );
    } else if( std::strncmp( argv[i], "threads=", 8 ) == 0 ) {
      shared     = true;
      on.threads = uint32( std::strtoul( argv[i] + 8, nullptr, 10 ) );
    } else {
      bool known = false;
      for( const scene &s : all_scenes ) {
        known = known || std::strcmp( argv[i], s.name ) == 0;
      }
      if( !known ) {
        std::printf( "no scene %s; list gives their names\n", argv[i] );
        return 1;
      }
      named = true;
    }
  }
  if( trees && path != nullptr ) {
    std::printf( "trees prints a table, it doesn't go with record\n" );
    return 1;
  }
  recorder           r = {};
  mem::growing_arena memory( 1 << 20, 1 << 20, 1 << 26 );
  if( path != nullptr ) {
    r.file = std::fopen( path, "wb" );
    if( r.file == nullptr ) {
      std::printf( "can't write %s\n", path );
      return 1;
    }
    r.clock  = clock;
    r.room   = 12 + 8 * 2000;
    r.now    = memory.push_array<int32>( r.room );
    r.last   = memory.push_array<int32>( r.room );
    r.before = memory.push_array<int32>( r.room );
    r.out    = memory.push_array<int32>( r.room );
  } else if( trees ) {
    print_trees_head();
  } else if( starts == 0 ) {
    std::printf(
      "ms per frame of 1/60 s, the mean of each part, and all together the mean and the worst; the "
      "widest joint gap and the deepest overlap of the run, mm. Lower is better. Woken: how many "
      "of the "
      "bodies asleep at the end go further than 10 mm in a second when all are woken, and the "
      "furthest way, mm; many or far means that they slept where nothing held them. Rises: how "
      "often a step gave bodies far more energy than they could have, which AVBD takes back.\n\n"
      "| scene | bodies | run | pairs | contacts | islands and seams | solver | grid | all | worst "
      "| gap "
      "| "
      "overlap | woken | at the end | rises "
      "|\n|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|\n"
    );
  }
  if( !shared ) {
    on.threads   = 1;
    on.own_cores = false;
  }
  mem::growing_arena pool_memory( 1 << 16, 1 << 16, 1 << 24 );
  thr::pool          pool( pool_memory, on );
  for( const scene &s : all_scenes ) {
    bool run = !named;
    for( int i = 1; i < argc; ++i ) {
      run = run || std::strcmp( argv[i], s.name ) == 0;
    }
    if( run && starts > 0 ) {
      run_ladder( s, first, starts, only );
    } else if( run ) {
      run_scene( s, path != nullptr ? &r : nullptr, trees, shared ? &pool.outside : nullptr );
    }
  }
  if( r.file != nullptr ) {
    std::fclose( r.file );
  }
  return 0;
}
