// What it costs to take a part of a world out of memory and put another in: by hand, by the grid
// round a moving focus, and moving the origin. See the README.
//
//   swaps [hand] [grid] [origin]     all without a name
#include "../../src/styx.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

using namespace styx;
using namespace styx::physics;
namespace geo = geometric;

constexpr fp64 step_time = 1.0 / 60;

struct room {
  mem::growing_arena memory, contacts_a, contacts_b, resting, scratch, grid, out, store;
  room()
  : memory( 1 << 20, 1 << 20, size ), contacts_a( 1 << 20, 1 << 20, size ),
    contacts_b( 1 << 20, 1 << 20, size ), resting( 1 << 20, 1 << 20, size ),
    scratch( 1 << 20, 1 << 20, size ), grid( 1 << 20, 1 << 20, size ),
    out( 1 << 20, 1 << 20, size ), store( 1 << 20, 1 << 20, size ) {}
  static constexpr usize size = usize( 1 ) << 34;
};

static fp64 ms_since( timer::Timer &clock ) { return 1000 * clock.tick(); }

// Columns 3 m apart, each a tile of ground and four boxes on it, simulated until they sleep.
static world build( room &r, uint32 along, uint32 across, uint32 capacity, bool sleep = true ) {
  world w = make_world( capacity, 1, r.memory, r.contacts_a, r.contacts_b, r.resting );
  for( uint32 i = 0; i < along * across * 5; ++i ) {
    const uint32 column = i / 5, high = i % 5;
    const vec3   p( 3.0 * ( column / across ) + 1.5, high - 0.5, 3.0 * ( column % across ) + 1.5 );
    const vec3   half             = high > 0 ? vec3( 0.5, 0.5, 0.5 ) : vec3( 1.499, 0.5, 1.499 );
    const geo::shape s            = geo::make_box( p, quat::identity(), half );
    const body_id    b            = add_body( w, s, high > 0 ? 1000 : 0, r.scratch );
    find_body( w, b )->lasting_id = i + 1;
  }
  step_options o;
  o.sleep.enabled = sleep;
  for( uint32 n = 0; n < 60 || ( sleep && w.active.count > 0 && n < 300 ); ++n ) {
    step( w, nullptr, step_time, o, r.scratch );
  }
  if( sleep && w.active.count > 0 ) {
    std::printf(
      "%u bodies are still awake, so the times are of something else\n", w.active.count
    );
  }
  return w;
}

// ---- By hand ----

static void by_hand() {
  std::printf(
    "## By hand\n\nA third of a sleeping world goes out and comes back, 500 bodies per step. ms, "
    "the "
    "median of 9 times, and the slowest call of all; lower is better.\n\n"
    "| bodies | taken out | find | save | remove | check | load | slowest load of 500 | bytes per "
    "body |\n|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"
  );
  constexpr uint32 times   = 9;
  const uint32     sides[] = { 45, 141 };
  for( const uint32 side : sides ) {
    room               r;
    const uint32       count = side * side * 5;
    world              w     = build( r, side, side, count + count / 2 );
    const step_options o;
    fp64               spent[5][times], slowest = 0;
    usize              gone = 0, bytes = 0;
    for( uint32 n = 0; n < times; ++n ) {
      const geometric::axis_box box =
        { { side * 1.0, -unbounded, -unbounded }, { unbounded, unbounded, unbounded } };
      r.out.reset();
      timer::Timer clock;
      clock.tick();
      const col::slice<body_id> out = find_outside( w, box, r.out, r.scratch );
      spent[0][n]                   = ms_since( clock );
      const saved_bodies s =
        save_bodies( w, out.data, uint32( out.count ), { nullptr, 0 }, r.out, r.scratch );
      spent[1][n] = ms_since( clock );
      remove_bodies( w, out.data, uint32( out.count ), r.scratch );
      spent[2][n] = ms_since( clock );
      gone        = out.count;
      bytes       = s.bytes.count;
      w.loaded    = box;
      step( w, nullptr, step_time, o, r.scratch );

      clock.tick();
      body_load l = start_load( s.bytes, { nullptr, 0 }, r.out );
      spent[3][n] = ms_since( clock );
      spent[4][n] = 0;
      for( bool more = true; more; ) {
        clock.tick();
        more            = load_some( w, l, 500, o.contacts, r.scratch );
        const fp64 call = ms_since( clock );
        spent[4][n] += call;
        slowest = std::fmax( slowest, call );
        step( w, nullptr, step_time, o, r.scratch );
      }
      w.loaded = geometric::axis_box{
        { -unbounded, -unbounded, -unbounded }, { unbounded, unbounded, unbounded }
      };
      step( w, nullptr, step_time, o, r.scratch );
      if( s.status != storing_ok || l.loaded != gone || w.active.count > 0 ) {
        std::printf(
          "something was lost or woken: %u of %u, %u awake\n", l.loaded, uint32( gone ),
          w.active.count
        );
      }
    }
    std::printf( "| %u | %u |", count, uint32( gone ) );
    for( fp64 *part : spent ) {
      std::sort( part, part + times );
      std::printf( " %.2f |", part[times / 2] );
    }
    std::printf( " %.2f | %.0f |\n", slowest, fp64( bytes ) / fp64( gone ) );
  }
  std::printf( "\n" );
}

// ---- The grid ----

// What is stored, by place: x and z from -1 up.
struct place_store {
  col::slice<const uint8> *kept;
  uint32                   across, deep;
  mem::arena_ref           memory;

  col::slice<const uint8> &at( place_id p ) {
    const bool inside =
      p.x >= -1 && p.x < int64( across ) - 1 && p.z >= -1 && p.z < int64( deep ) - 1;
    return inside ? kept[usize( p.x + 1 ) * deep + usize( p.z + 1 )] : kept[usize( across ) * deep];
  }
  void add( const stored_place &s ) {
    col::slice<const uint8> &k     = at( s.place );
    uint8                   *bytes = memory.push_array<uint8>( k.count + s.bytes.count );
    if( k.count > 0 ) {
      std::memcpy( bytes, k.data, k.count );
    }
    std::memcpy( bytes + k.count, s.bytes.data, s.bytes.count );
    k = col::slice<const uint8>{ bytes, k.count + s.bytes.count };
  }
};

struct travel {
  room       &r;
  world      &w;
  cell_grid  &g;
  place_store store;
  uint32      asked; // places

  // One call and what goes with it. The time is move_grid's alone, ms.
  grid_work move( const vec3 &focus, fp64 &spent ) {
    const step_options o;
    r.out.reset();
    timer::Timer clock;
    clock.tick();
    const grid_work now = move_grid( w, g, focus, { nullptr, 0 }, o.contacts, r.out, r.scratch );
    spent               = ms_since( clock );
    for( const stored_place &s : now.stored ) {
      store.add( s );
    }
    for( const done_place &d : now.done ) {
      if( d.result == place_came ) {
        store.at( d.place ) = col::slice<const uint8>{ nullptr, 0 };
      }
    }
    for( const place_id &p : now.wanted ) {
      give_place( g, p, store.at( p ) );
    }
    asked += uint32( now.wanted.count );
    return now;
  }
};

static void by_grid() {
  constexpr uint32 along = 150, across = 70;
  constexpr fp64   to_edge = 50, from = 80, to = 370, speed = 20;
  std::printf(
    "## The grid\n\nA focus goes %.0f m at %.0f m/s over a sleeping world of %u bodies. %.0f m "
    "from "
    "the middle cell's centre to the edge, less half a cell; at most 500 bodies per step. Lower is "
    "better, but for the closest edge.\n\n"
    "| N | side (m) | bodies in memory | steps per swap, most | move_grid, mean (ms) | 99 of 100 "
    "under (ms) | slowest (ms) | closest edge (m) | places read |\n"
    "|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n",
    to - from, speed, along * across * 5, to_edge
  );
  const uint32 arounds[] = { 1, 2, 4, 8 };
  for( const uint32 around : arounds ) {
    grid_options go;
    go.around = around;
    go.side   = to_edge / around;
    room         whole, part;
    const uint32 cells_x = uint32( along * 3 / go.side ) + 2,
                 cells_z = uint32( across * 3 / go.side ) + 2;
    place_store  store{ nullptr, 2 * cells_x + 2, 2 * cells_z + 2, part.store };
    const usize  places = usize( store.across ) * store.deep + 1;
    store.kept          = part.store.push_array_zeroed<col::slice<const uint8>>( places );
    fp64 spent          = 0;
    { // the whole world into the store
      world        w      = build( whole, along, across, along * across * 5 );
      grid_options all    = go;
      all.bodies_per_step = w.body_count;
      cell_grid g         = make_grid( all, whole.grid );
      g.closing           = true;
      travel t{ whole, w, g, store, 0 };
      while( !t.move( vec3( 0, 0, 0 ), spent ).settled ) {
      }
      if( w.body_count != w.free_body_count ) {
        std::printf( "not all of the world was stored\n" );
      }
    }
    world w = make_world( 60000, 1, part.memory, part.contacts_a, part.contacts_b, part.resting );
    cell_grid g = make_grid( go, part.grid );
    travel    t{ part, w, g, store, 0 };
    vec3      focus( from, 1, across * 1.5 );
    for( bool settled = false; !settled; ) {
      const grid_work now = t.move( focus, spent );
      focus += now.shift;
      settled = now.settled;
    }
    t.asked            = 0;
    const uint32 count = uint32( ( to - from ) / speed * 60 );
    fp64        *calls = part.memory.push_array<fp64>( count );
    fp64         sum = 0, bodies = 0, closest = unbounded;
    uint32       swap = 0, longest = 0;
    step_options o;
    for( uint32 n = 0; n < count; ++n ) {
      const grid_work now = t.move( focus, calls[n] );
      focus += now.shift + vec3( speed * step_time, 0, 0 );
      sum += calls[n];
      bodies += w.body_count - w.free_body_count;
      closest = std::fmin( closest, now.to_edge );
      swap    = now.settled ? 0 : swap + 1;
      longest = swap > longest ? swap : longest;
      step( w, nullptr, step_time, o, part.scratch );
    }
    std::sort( calls, calls + count );
    std::printf(
      "| %u | %g | %.0f | %u | %.3f | %.2f | %.2f | %.1f | %u |\n", 2 * around + 1, go.side,
      bodies / count, longest, sum / count, calls[count * 99 / 100], calls[count - 1], closest,
      t.asked
    );
    std::fflush( stdout );
  }
  std::printf( "\n" );
}

// ---- The origin ----

static void by_origin() {
  std::printf(
    "## Moving the origin\n\nms, the median of 25; lower is better.\n\n"
    "| bodies | | move_origin | the step after | a step without |\n|---:|---|---:|---:|---:|\n"
  );
  constexpr uint32 times = 25;
  struct setup {
    uint32 side;
    bool   awake;
  };
  const setup setups[] =
    { { 36, false }, { 36, true }, { 50, false }, { 50, true }, { 142, false } };
  for( const setup &c : setups ) {
    room         r;
    world        w = build( r, c.side, c.side, c.side * c.side * 5, !c.awake );
    step_options o;
    o.sleep.enabled = !c.awake;
    fp64 spent[3][times];
    for( uint32 n = 0; n < times; ++n ) {
      timer::Timer clock;
      clock.tick();
      move_origin( w, vec3( n % 2 == 0 ? 50 : -50, 0, 0 ) );
      spent[0][n] = ms_since( clock );
      step( w, nullptr, step_time, o, r.scratch );
      spent[1][n] = ms_since( clock );
      step( w, nullptr, step_time, o, r.scratch );
      spent[2][n] = ms_since( clock );
    }
    for( fp64 *part : spent ) {
      std::sort( part, part + times );
    }
    std::printf(
      "| %u | %s | %.2f | %.3f | %.3f |\n", w.body_count, c.awake ? "awake" : "asleep",
      spent[0][times / 2], spent[1][times / 2], spent[2][times / 2]
    );
    std::fflush( stdout );
  }
}

int main( int argc, char **argv ) {
  struct part {
    const char *name;
    void ( *run )();
  };
  const part parts[] = { { "hand", by_hand }, { "grid", by_grid }, { "origin", by_origin } };
  bool       ran     = false;
  for( const part &p : parts ) {
    bool named = argc == 1;
    for( int i = 1; i < argc; ++i ) {
      named = named || std::strcmp( argv[i], p.name ) == 0;
    }
    if( named ) {
      p.run();
      ran = true;
    }
  }
  if( !ran ) {
    std::printf( "swaps [hand] [grid] [origin]\n" );
  }
  return ran ? 0 : 1;
}
