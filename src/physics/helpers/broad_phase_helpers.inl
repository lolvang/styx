#pragma once
#include <cmath>
#include <cstring>

#include "active_helpers.inl"
#include "box_tree_helpers.inl"
#include "world_helpers.inl"

// What the broad phase does with a world's bodies (namespace styx::physics::helpers, not part of
// the API).

namespace styx {
  namespace physics {
    namespace helpers {
      // ---- Boxes of shapes ----

      // Whether the core is the same seen from the opposite side of its origin.
      inline bool is_symmetric( geometric::shape_type type ) {
        return type != geometric::shape_frustum && type != geometric::shape_hull &&
               type != geometric::shape_polygon_hull && type != geometric::shape_hullf &&
               type != geometric::shape_polygon_hullf;
      }

      inline axis_box box_of(
        const vec3 &position, const quat &rotation, const geometric::shape_core &core
      ) {
        const quat back      = conj( rotation );
        const fp64 at[3]     = { position.x, position.y, position.z };
        const vec3 axis[3]   = { vec3( 1, 0, 0 ), vec3( 0, 1, 0 ), vec3( 0, 0, 1 ) };
        const bool symmetric = is_symmetric( core.type );
        axis_box   r;
        for( uint32 k = 0; k < 3; ++k ) {
          const vec3 u    = rotate( axis[k], back ); // the world's axis in the body's frame
          const fp64 up   = dot( support( core, u ), u );
          const fp64 down = symmetric ? up : -dot( support( core, -u ), u );
          r.upper[k]      = at[k] + up;
          r.lower[k]      = at[k] - down;
        }
        return r;
      }

      inline axis_box grown( axis_box b, fp64 by ) {
        for( uint32 k = 0; k < 3; ++k ) {
          b.lower[k] -= by;
          b.upper[k] += by;
        }
        return b;
      }

      // Boxes whose shapes are compared within a reach are grown by half of it each.
      inline axis_box box_of( const body &b, fp64 reach ) {
        return grown( box_of( b.position, b.rotation, b.core ), reach / 2 );
      }

      inline axis_box box_of( const geometric::shape &s, fp64 reach ) {
        return grown( box_of( s.position, s.rotation, s.core ), reach / 2 );
      }

      // A box with all it passes over as it goes d.
      inline axis_box swept( axis_box b, const vec3 &d ) {
        const fp64 by[3] = { d.x, d.y, d.z };
        for( uint32 k = 0; k < 3; ++k ) {
          b.lower[k] += by[k] < 0 ? by[k] : 0;
          b.upper[k] += by[k] > 0 ? by[k] : 0;
        }
        return b;
      }

      inline axis_box around( axis_box a, const axis_box &b ) {
        for( uint32 k = 0; k < 3; ++k ) {
          a.lower[k] = std::fmin( a.lower[k], b.lower[k] );
          a.upper[k] = std::fmax( a.upper[k], b.upper[k] );
        }
        return a;
      }

      // How far a body goes in the time `ahead` as it moves now, and at most how far its turning
      // takes its surface beside that: not at all for a ball, nor for a wheel about its axle.
      struct travel {
        vec3 along;
        fp64 turned;
      };
      inline travel travel_of( const body &b, fp64 ahead ) {
        if( b.inverse_mass == 0 ) {
          return travel{ vec3( 0, 0, 0 ), 0 };
        }
        vec3 turn = b.angular_velocity;
        if( is_round( b.core.type ) ) {
          const vec3 axle = rotate( vec3( 0, 1, 0 ), b.rotation );
          turn            = turn - axle * dot( turn, axle );
        }
        // the radius is around the core whichever way that is turned
        const fp64 arm = std::fmax( b.bound - b.core.radius, 0.0 );
        return travel{ b.velocity * ahead, len( turn ) * arm * ahead };
      }

      inline bool boxes_meet( const axis_box &a, const axis_box &b ) {
        bool meet = true;
        for( uint32 k = 0; k < 3; ++k ) {
          meet = meet & ( a.lower[k] <= b.upper[k] ) & ( b.lower[k] <= a.upper[k] );
        }
        return meet;
      }

      // ---- The state ----

      inline broad_phase make_broad_phase(
        uint32 bodies, const broad_phase_options &o, mem::arena_ref memory
      ) {
        broad_phase p;
        std::memset( &p, 0, sizeof( p ) );
        p.options    = o;
        p.reach      = 0.02; // contact_options' own
        p.spare_node = no_box;
        p.rebuilding = 2;
        for( uint32 i = 0; i < 2; ++i ) {
          p.trees[i].root = no_box;
        }
        if( !o.enabled ) {
          return p;
        }
        p.pair_room = usize( bodies ) * o.pairs_per_body;
        p.nodes     = memory.push_array<box_node>( bodies );
        p.bodies    = memory.push_array<broad_body>( bodies );
        p.exact     = memory.push_array<axis_box>( bodies );
        p.pairs     = memory.push_array<body_pair>( p.pair_room );
        p.changed   = memory.push_array<uint32>( bodies );
        p.above     = memory.push_array<uint32>( bodies );
        p.area      = memory.push_array<fp32>( bodies );
        p.made_area = memory.push_array<fp32>( bodies );
        p.parts     = memory.push_array<uint32>( bodies );
        for( uint32 i = 0; i < bodies; ++i ) {
          p.bodies[i].tree    = 2;
          p.bodies[i].changed = false;
          p.bodies[i].moves   = false;
        }
        return p;
      }

      inline void mark_changed( broad_phase &p, uint32 slot ) {
        if( !p.bodies[slot].changed ) {
          p.bodies[slot].changed       = true;
          p.changed[p.changed_count++] = slot;
        }
      }

      // Whether the body lies as it did when last looked at. A false no costs time only, so the
      // bytes are compared, padding too.
      inline bool lies_still( const broad_body &k, const body &b ) {
        return std::memcmp( &k.position, &b.position, sizeof( vec3 ) ) == 0 &&
               std::memcmp( &k.rotation, &b.rotation, sizeof( quat ) ) == 0 &&
               std::memcmp( &k.core, &b.core, sizeof( geometric::shape_core ) ) == 0;
      }

      inline void look_at( broad_phase &p, uint32 slot, const body &b ) {
        broad_body &k = p.bodies[slot];
        std::memcpy( static_cast<void *>( &k.position ), &b.position, sizeof( vec3 ) );
        std::memcpy( static_cast<void *>( &k.rotation ), &b.rotation, sizeof( quat ) );
        std::memcpy( static_cast<void *>( &k.core ), &b.core, sizeof( geometric::shape_core ) );
        p.exact[slot] = box_of( b.position, b.rotation, b.core );
      }

      // The larger box, around the one `needed` now: a static body's leaves no more room.
      inline axis_boxf larger_box(
        const broad_phase &p, uint32 slot, const body &b, uint32 tree, const axis_box &needed
      ) {
        axis_box r = needed;
        if( tree == 1 ) {
          r = grown( p.exact[slot], p.reach / 2 + p.options.margin );
          // a number of the slot and the update that looks random, below 1
          const uint32 mixed = ( slot * 2654435761u ^ p.updates * 2246822519u ) * 2246822519u;
          const fp64   time  = p.options.ahead * ( 0.5 + ( mixed >> 16 ) / 65536.0 );
          r                  = around( swept( r, b.velocity * time ), needed );
        }
        return rounded_out( r );
      }

      // Bodies of one tree in a list.
      struct tree_list {
        uint32 *slots;
        uint32  count;
      };

      // Brings the trees up to date with where the active bodies are, or all when they are searched
      // for further away than before, and lists those whose larger boxes are new.
      inline void update_trees( world &w, fp64 reach, fp64 ahead, mem::arena_ref scratch ) {
        broad_phase &p     = w.broad;
        const usize  mark  = scratch.pos();
        const bool   wider = reach > p.reach;
        p.reach            = wider ? reach : p.reach;
        ++p.updates;
        tree_list moved[2], added[2];
        for( uint32 i = 0; i < 2; ++i ) {
          moved[i] = tree_list{ scratch.push_array<uint32>( w.body_count ), 0 };
          added[i] = tree_list{ scratch.push_array<uint32>( w.body_count ), 0 };
        }
        sort_active( w, scratch );
        const uint32 looked = wider ? w.body_count : w.active.count;
        uint32       kept   = 0;
        for( uint32 at = 0; at < looked; ++at ) {
          const uint32 i = wider ? at : w.active.slots[at];
          const body  &b = w.bodies[i];
          broad_body  &k = p.bodies[i];
          if( !wider ) {
            // as drop_idle, while the body is at hand
            if( stays_active( w, i ) ) {
              w.active.slots[kept++] = i;
            } else {
              w.active.listed[i] = 0;
            }
          }
          if( !b.used ) {
            if( k.tree != 2 ) {
              take_out_box( p, i );
              mark_changed( p, i );
            }
            k.moves = false;
            continue;
          }
          if( k.moves != ( b.inverse_mass != 0 ) ) {
            k.moves = !k.moves; // its pairs come or go
            mark_changed( p, i );
          }
          const uint32 tree  = is_static( b ) ? 0 : 1;
          const bool   still = k.tree != 2 && lies_still( k, b );
          const travel t     = travel_of( b, ahead );
          const bool   stays = dot( t.along, t.along ) == 0 && t.turned == 0;
          if( still && stays && k.tree == tree && !wider ) {
            continue;
          }
          if( !still ) {
            look_at( p, i, b );
          }
          const axis_box needed = swept( grown( p.exact[i], p.reach / 2 + t.turned ), t.along );
          if( k.tree == tree && holds( k.larger, needed ) ) {
            continue;
          }
          mark_changed( p, i );
          tree_list &to = k.tree == tree ? moved[tree] : added[tree];
          if( k.tree != tree && k.tree != 2 ) {
            take_out_box( p, i );
          }
          k.larger             = larger_box( p, i, b, tree, needed );
          to.slots[to.count++] = i;
        }
        for( uint32 tree = 0; tree < 2; ++tree ) {
          box_tree &t = p.trees[tree];
          for( uint32 i = 0; i < moved[tree].count; ++i ) {
            const broad_body &k = p.bodies[moved[tree].slots[i]];
            set_box( p, k.place, k.larger );
          }
          if( 8 * usize( moved[tree].count ) > t.count ) {
            refit( p, t, t.root, false );
          } else {
            for( uint32 i = 0; i < moved[tree].count; ++i ) {
              climb( p, t, p.bodies[moved[tree].slots[i]].place >> 3 );
            }
          }
          // one that stretched its node to twice what it was made with is put in anew
          for( uint32 i = 0; i < moved[tree].count; ++i ) {
            const uint32 slot = moved[tree].slots[i], node = p.bodies[slot].place >> 3;
            if( p.area[node] > 2 * p.made_area[node] ) {
              remove_box( p, slot );
              insert_shallow( p, tree, slot, scratch );
            }
          }
          if( added[tree].count > t.count / 2 + 32 ) {
            remake_tree( p, tree, added[tree].slots, added[tree].count, scratch );
          } else {
            for( uint32 i = 0; i < added[tree].count; ++i ) {
              add_box( p, tree, added[tree].slots[i], scratch );
            }
          }
        }
        if( wider ) {
          drop_idle( w );
        } else {
          w.active.count = w.active.sorted = kept;
        }
        scratch.pop( scratch.pos() - mark );
      }

      // For add_body: the body can be found from now on.
      inline void note_added( world &w, uint32 slot, mem::arena_ref scratch ) {
        broad_phase &p = w.broad;
        if( !p.options.enabled ) {
          return;
        }
        const body  &b    = w.bodies[slot];
        const uint32 tree = is_static( b ) ? 0 : 1;
        look_at( p, slot, b );
        p.bodies[slot].moves  = b.inverse_mass != 0;
        p.bodies[slot].larger = larger_box( p, slot, b, tree, grown( p.exact[slot], p.reach / 2 ) );
        mark_changed( p, slot );
        add_box( p, tree, slot, scratch );
      }

      // For remove_body and remove_bodies, last: the body is gone and its slot free.
      inline void free_slot( world &w, uint32 slot ) {
        broad_phase &p          = w.broad;
        const uint32 generation = w.bodies[slot].generation;
        note_active( w, slot );
        w.bodies[slot]                     = free_body( next_generation( generation ) );
        w.free_bodies[w.free_body_count++] = slot;
        if( p.options.enabled && p.bodies[slot].tree != 2 ) {
          take_out_box( p, slot );
          mark_changed( p, slot );
        }
      }

      // ---- The pairs that are kept ----

      struct by_slots {
        uint64 key( const body_pair &p ) const { return uint64( p.a ) << 32 | p.b; }
      };

      // The pairs whose larger boxes meet and that have a changed body and one that moves, each
      // once, sorted: scratch's last block, with 12 bytes per pair and 4 per changed body before
      // it.
      inline col::slice<body_pair> changed_pairs( const broad_phase &p, mem::arena_ref scratch ) {
        usize    *ends  = scratch.push_array<usize>( p.changed_count );
        slot_list found = no_slots( scratch );
        for( uint32 i = 0; i < p.changed_count; ++i ) {
          const uint32      slot = p.changed[i];
          const broad_body &k    = p.bodies[slot];
          const usize       from = found.count;
          if( k.tree != 2 ) {
            find_in_tree( p, 1, k.larger, found );
          }
          if( k.moves ) {
            find_in_tree( p, 0, k.larger, found );
          }
          // without itself, and those that find it too
          usize kept = from;
          for( usize j = from; j < found.count; ++j ) {
            const uint32 other  = found.data[j];
            found.data[kept]    = other;
            const broad_body &o = p.bodies[other];
            kept +=
              other != slot && ( !o.changed || other > slot ) && ( k.moves || o.moves ) ? 1 : 0;
          }
          found.count = kept;
          ends[i]     = kept;
        }
        body_pair *pairs = scratch.push_array<body_pair>( found.count );
        usize      j     = 0;
        for( uint32 i = 0; i < p.changed_count; ++i ) {
          const uint32 slot = p.changed[i];
          for( ; j < ends[i]; ++j ) {
            const uint32 other = found.data[j];
            pairs[j]           = other < slot ? body_pair{ other, slot } : body_pair{ slot, other };
          }
        }
        algo::radix_sort( pairs, found.count, by_slots(), scratch );
        return col::slice<body_pair>{ pairs, found.count };
      }

      // All pairs with a body that moves whose larger boxes meet, sorted: the kept ones without
      // those of the changed bodies, and these bodies' pairs of now. They lie in the broad phase,
      // or in scratch when there is no room for them there.
      inline col::slice<body_pair> bring_pairs_up_to_date( world &w, mem::arena_ref scratch ) {
        broad_phase &p = w.broad;
        if( !p.pairs_known ) {
          p.pair_count = 0;
          for( uint32 i = 0; i < w.active.count; ++i ) {
            mark_changed( p, w.active.slots[i] );
          }
        }
        if( p.changed_count == 0 ) {
          return col::slice<body_pair>{ p.pairs, p.pair_count };
        }
        const usize                 mark  = scratch.pos();
        const col::slice<body_pair> fresh = changed_pairs( p, scratch );
        usize                       stay  = 0;
        for( usize i = 0; i < p.pair_count; ++i ) {
          const body_pair q = p.pairs[i];
          p.pairs[stay]     = q;
          stay += ( p.bodies[q.a].changed | p.bodies[q.b].changed ) ? 0 : 1;
        }
        for( uint32 i = 0; i < p.changed_count; ++i ) {
          p.bodies[p.changed[i]].changed = false;
        }
        p.changed_count = 0;
        // merged from the end, which needs no other place where there is room
        const usize count = stay + fresh.count;
        const bool  room  = count <= p.pair_room;
        body_pair  *to    = room ? p.pairs : scratch.push_array<body_pair>( count );
        usize       a = stay, b = fresh.count, at = count;
        while( b > 0 || ( a > 0 && !room ) ) {
          const bool old = b == 0 || ( a > 0 && by_slots().key( p.pairs[a - 1] ) >
                                                  by_slots().key( fresh.data[b - 1] ) );
          to[--at]       = old ? p.pairs[--a] : fresh.data[--b];
        }
        p.pairs_known = room;
        p.pair_count  = room ? count : 0;
        if( room ) {
          scratch.pop( scratch.pos() - mark );
        }
        return col::slice<body_pair>{ to, count };
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
