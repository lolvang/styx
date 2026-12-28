#pragma once
// A world of which only a part is in memory: the grid round a focus (src/physics/grid.h), a store
// for what has left, and where each body was last, for the recording.
#include "../../src/styx.h"
#include <cstring>
#include <new>

namespace scenes {
  using namespace styx;

  // What was stored for a place. A game would have it on disk.
  struct kept_place {
    physics::place_id       place;
    col::slice<const uint8> bytes;
  };

  enum body_state : uint8 {
    state_gone   = 0,
    state_awake  = 1,
    state_asleep = 2,
    state_stored = 3, // not in memory
    state_frozen = 4, // in memory, but reaches over the border: stands still, its speed kept
  };

  // A body as it was when it was last in memory, in the world as it was built: the grid moves the
  // origin.
  struct last_seen {
    vec3       position;
    quat       rotation;
    body_state state;
  };

  struct roaming {
    physics::cell_grid           grid;
    mem::arena_ref               memory, swapped;
    kept_place                  *kept;
    uint32                       kept_count, room;
    const geometric::named_hull *hulls;
    uint32                       hull_count;
    physics::body_id             focus;
    last_seen                   *seen; // by lasting id - 1
    uint32                       total;
  };

  // How far the origin has moved since the world was built.
  inline vec3 moved_origin( const roaming &r ) {
    const int64 *at = r.grid.middle.at;
    return vec3( fp64( at[0] ), fp64( at[1] ), fp64( at[2] ) ) * r.grid.options.side;
  }

  inline kept_place &kept_at( roaming &r, physics::place_id place ) {
    for( uint32 i = 0; i < r.kept_count; ++i ) {
      if( r.kept[i].place == place ) {
        return r.kept[i];
      }
    }
    if( r.kept_count == r.room ) {
      mem::helpers::fail( "scenes: more places than there is room for" );
    }
    r.kept[r.kept_count] = kept_place{ place, { nullptr, 0 } };
    return r.kept[r.kept_count++];
  }

  // Notes where the bodies in memory are.
  inline void look_round( const physics::world &w, roaming &r ) {
    for( uint32 i = 0; i < r.total; ++i ) {
      r.seen[i].state = state_stored;
    }
    const vec3 origin = moved_origin( r );
    for( uint32 i = 0; i < w.body_count; ++i ) {
      const physics::body &b = w.bodies[i];
      if( b.used ) {
        last_seen &at = r.seen[b.lasting_id - 1];
        at.position   = b.position + origin;
        at.rotation   = b.rotation;
        at.state      = b.frozen ? state_frozen : b.asleep ? state_asleep : state_awake;
      }
    }
  }

  // Numbers all bodies of a built world and puts a grid in it. The first call of roam stores all
  // that is too far from the focus.
  inline roaming *make_roaming(
    physics::world &w, const physics::grid_options &o, physics::body_id focus,
    const geometric::named_hull *hulls, uint32 hull_count, mem::arena_ref memory,
    mem::arena_ref grid_memory, mem::arena_ref swapped
  ) {
    const usize size = sizeof( roaming );
    roaming    *r    = new( memory.push_bytes( size, alignof( roaming ) ) ) roaming{
      physics::make_grid( o, grid_memory ),
      memory,
      swapped,
      nullptr,
      0,
      4000,
      hulls,
      hull_count,
      focus,
      nullptr,
      w.body_count
    };
    r->kept = memory.push_array<kept_place>( r->room );
    r->seen = memory.push_array_zeroed<last_seen>( r->total );
    for( uint32 i = 0; i < w.body_count; ++i ) {
      w.bodies[i].lasting_id = i + 1;
    }
    look_round( w, *r );
    return r;
  }

  // Before each step.
  inline void roam(
    physics::world &w, roaming &r, const physics::contact_options &o, mem::arena_ref scratch
  ) {
    const usize                                   mark = r.swapped.pos();
    const col::slice<const geometric::named_hull> hulls{ r.hulls, r.hull_count };
    const physics::grid_work                      now = physics::move_grid(
      w, r.grid, physics::find_body( w, r.focus )->position, hulls, o, r.swapped, scratch
    );
    for( const physics::stored_place &s : now.stored ) {
      kept_place &k     = kept_at( r, s.place );
      uint8      *bytes = r.memory.push_array<uint8>( k.bytes.count + s.bytes.count );
      if( k.bytes.count > 0 ) {
        std::memcpy( bytes, k.bytes.data, k.bytes.count );
      }
      std::memcpy( bytes + k.bytes.count, s.bytes.data, s.bytes.count );
      k.bytes = col::slice<const uint8>{ bytes, k.bytes.count + s.bytes.count };
    }
    for( const physics::done_place &d : now.done ) {
      if( d.result == physics::place_came ) {
        kept_at( r, d.place ).bytes = col::slice<const uint8>{ nullptr, 0 };
      } else if( d.result != physics::place_dropped ) {
        mem::helpers::fail( "scenes: a stored place is refused" );
      }
    }
    for( const physics::place_id &p : now.wanted ) {
      physics::give_place( r.grid, p, kept_at( r, p ).bytes );
    }
    r.swapped.pop( r.swapped.pos() - mark );
  }
} // namespace scenes
