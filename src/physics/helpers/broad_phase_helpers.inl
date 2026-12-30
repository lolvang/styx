#pragma once
#include <cmath>
#include <cstring>

#include "active_helpers.inl"
#include "threads_helpers.inl"
#include "world_helpers.inl"

// What the broad phase does with a world's bodies (namespace styx::physics::helpers, not part of
// the API).

namespace styx {
  namespace physics {
    namespace helpers {
      // ---- Boxes of bodies ----

      // Boxes whose shapes are compared within a reach are grown by half of it each.
      inline geometric::axis_box box_of( const body &b ) {
        return b.combined != nullptr ? box_of( placed_parts( b ) ) :
                                       box_of( b.position, b.rotation, b.core );
      }
      inline geometric::axis_box box_of( const body &b, fp64 reach ) {
        return grown( box_of( b ), reach / 2 );
      }

      // No point of the part's core is further from the body's position.
      inline fp64 part_arm( const body &b, uint32 part ) {
        const geometric::combined_shape &c = *b.combined;
        return std::fmax( c.bounds[part] - c.parts[part].core.radius, 0.0 );
      }

      inline geometric::axis_box box_of( const geometric::shape &s, fp64 reach ) {
        return grown( box_of( s ), reach / 2 );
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
        if( b.combined == nullptr && is_round( b.core.type ) ) {
          const vec3 axle = rotate( vec3( 0, 1, 0 ), b.rotation );
          turn            = turn - axle * dot( turn, axle );
        }
        // the radius is around the core whichever way that is turned
        const fp64 arm = std::fmax( b.bound - b.core.radius, 0.0 );
        return travel{ b.velocity * ahead, len( turn ) * arm * ahead };
      }

      // The same for one of the body's parts, whose turn about the body's middle takes it along.
      inline travel travel_of( const body &b, uint32 part, fp64 ahead ) {
        if( b.combined == nullptr || b.inverse_mass == 0 ) {
          return travel_of( b, ahead );
        }
        const fp64 arm = part_arm( b, part );
        return travel{ b.velocity * ahead, len( b.angular_velocity ) * arm * ahead };
      }

      // ---- The state ----

      inline broad_phase make_broad_phase(
        uint32 bodies, const broad_phase_options &o, mem::arena_ref memory
      ) {
        broad_phase p;
        std::memset( &p, 0, sizeof( p ) );
        p.options         = o;
        p.reach           = 0.02; // contact_options' own
        const uint32 room = o.enabled ? bodies : 0;
        p.trees = geometric::make_box_trees( room, o.rebuild_grown, o.rebuild_steps, memory );
        if( !o.enabled ) {
          return p;
        }
        p.pair_room     = usize( bodies ) * o.pairs_per_body;
        p.bodies        = memory.push_array<broad_body>( bodies );
        p.exact         = memory.push_array<geometric::axis_box>( bodies );
        p.pairs         = memory.push_array<body_pair>( p.pair_room );
        p.changed_slots = memory.push_array<uint32>( bodies );
        p.changed       = memory.push_array<bool>( bodies );
        p.moves         = memory.push_array<bool>( bodies );
        std::memset( p.changed, 0, bodies * sizeof( bool ) );
        std::memset( p.moves, 0, bodies * sizeof( bool ) );
        return p;
      }

      inline void mark_changed( broad_phase &p, uint32 slot ) {
        if( !p.changed[slot] ) {
          p.changed[slot]                    = true;
          p.changed_slots[p.changed_count++] = slot;
        }
      }

      // Whether the body lies as it did when last looked at. A false no costs time only, so the
      // bytes are compared, padding too.
      inline bool lies_still( const broad_body &k, const body &b ) {
        return std::memcmp( &k.position, &b.position, sizeof( vec3 ) ) == 0 &&
               std::memcmp( &k.rotation, &b.rotation, sizeof( quat ) ) == 0 &&
               std::memcmp( &k.core, &b.core, sizeof( geometric::shape_core ) ) == 0 &&
               k.combined == b.combined;
      }

      inline void look_at( broad_phase &p, uint32 slot, const body &b ) {
        broad_body &k = p.bodies[slot];
        std::memcpy( static_cast<void *>( &k.position ), &b.position, sizeof( vec3 ) );
        std::memcpy( static_cast<void *>( &k.rotation ), &b.rotation, sizeof( quat ) );
        std::memcpy( static_cast<void *>( &k.core ), &b.core, sizeof( geometric::shape_core ) );
        k.combined    = b.combined;
        p.exact[slot] = box_of( b );
      }

      // The bodies' boxes in `count` slots, and the trees.
      inline void shift_boxes( broad_phase &p, uint32 count, const vec3 &by ) {
        for( uint32 i = 0; i < count; ++i ) {
          p.bodies[i].position += by;
          shift_box( p.exact[i], by );
        }
        shift_trees( p.trees, count, by );
      }

      // The larger box, around the one `needed` now: a static body's leaves no more room.
      inline geometric::axis_boxf larger_box(
        const broad_phase &p, uint32 slot, const body &b, uint32 tree,
        const geometric::axis_box &needed
      ) {
        geometric::axis_box r = needed;
        if( tree == 1 ) {
          const fp64 turned = travel_of( b, p.options.turning ).turned;
          r                 = grown( p.exact[slot], p.reach / 2 + p.options.margin + turned );
          // a number of the slot and the update that looks random, below 1
          const uint32 mixed = ( slot * 2654435761u ^ p.updates * 2246822519u ) * 2246822519u;
          const fp64   time  = p.options.ahead * ( 0.5 + ( mixed >> 16 ) / 65536.0 );
          r                  = joined( swept( r, b.velocity * time ), needed );
        }
        return rounded_out( r );
      }

      // What looking at a body found, a bit each: that the next step has to look at it too
      // (stays_active), that it is to be searched for, what its tree has to do, and which tree it
      // belongs in.
      constexpr uint8 fate_active = 1, fate_changed = 2, fate_take_out = 4, fate_move = 8,
                      fate_add = 16, fate_tree = 32;

      // Brings what the broad phase holds of one body up to date, its larger box too, but not the
      // trees and the list of changed bodies.
      STYX_FORCE_INLINE uint8
        look_after( const world &w, broad_phase &p, uint32 i, fp64 ahead, bool wider ) {
        const body           &b    = w.bodies[i];
        geometric::tree_item &k    = p.trees.items[i];
        uint8                 fate = stays_active( w, i ) ? fate_active : 0;
        if( !b.used ) {
          p.moves[i] = false;
          return k.tree != geometric::no_tree ? fate | fate_take_out | fate_changed : fate;
        }
        if( p.moves[i] != ( b.inverse_mass != 0 ) ) {
          p.moves[i] = !p.moves[i]; // its pairs come or go
          fate |= fate_changed;
        }
        const uint32 tree  = is_static( b ) ? 0 : 1;
        const bool   still = k.tree != geometric::no_tree && lies_still( p.bodies[i], b );
        const travel t     = travel_of( b, ahead );
        const bool   stays = dot( t.along, t.along ) == 0 && t.turned == 0;
        if( still && stays && k.tree == tree && !wider ) {
          return fate;
        }
        if( !still ) {
          look_at( p, i, b );
        }
        const geometric::axis_box needed =
          swept( grown( p.exact[i], p.reach / 2 + t.turned ), t.along );
        if( k.tree == tree && holds( k.box, needed ) ) {
          return fate;
        }
        k.box = larger_box( p, i, b, tree, needed );
        fate |= fate_changed | ( tree == 1 ? fate_tree : 0 );
        if( k.tree == tree ) {
          return fate | fate_move;
        }
        return fate | fate_add | ( k.tree != geometric::no_tree ? fate_take_out : 0 );
      }

      // Bodies of one tree in a list.
      struct tree_list {
        uint32 *slots;
        uint32  count;
      };

      // Bringing the boxes of the active bodies up to date, or of all.
      struct box_update {
        world       *w;
        thr::worker *threads;
        fp64         ahead;
        bool         wider;              // than before is searched for, so all are looked at
        uint8       *fate;               // per body looked at, on several threads
        tree_list    moved[2], added[2]; // per tree, those whose larger boxes are new
        uint32       kept;               // of the active ones
      };

      enum box_pass : uint8 { do_look };

      inline void do_pass( const box_update &s, box_pass, uint32 from, uint32 to ) {
        for( uint32 at = from; at < to; ++at ) {
          const uint32 i = s.wider ? at : s.w->active.slots[at];
          s.fate[at]     = look_after( *s.w, s.w->broad, i, s.ahead, s.wider );
        }
      }

      // What follows from a look at a body for the lists that all bodies share. In the bodies'
      // order.
      STYX_FORCE_INLINE void act_on( box_update &s, uint32 i, uint8 fate ) {
        world       &w = *s.w;
        broad_phase &p = w.broad;
        if( !s.wider ) { // as drop_idle
          if( ( fate & fate_active ) != 0 ) {
            w.active.slots[s.kept++] = i;
          } else {
            w.active.listed[i] = 0;
          }
        }
        if( ( fate & fate_changed ) == 0 ) {
          return;
        }
        mark_changed( p, i );
        if( ( fate & fate_take_out ) != 0 ) {
          take_out_box( p.trees, i );
        }
        if( ( fate & ( fate_move | fate_add ) ) != 0 ) {
          const uint32 tree    = ( fate & fate_tree ) != 0 ? 1 : 0;
          tree_list   &to      = ( fate & fate_move ) != 0 ? s.moved[tree] : s.added[tree];
          to.slots[to.count++] = i;
        }
      }

      // Brings the trees up to date with where the active bodies are, or all when they are searched
      // for further away than before, and lists those whose larger boxes are new.
      inline void update_trees(
        world &w, fp64 reach, fp64 ahead, mem::arena_ref scratch, thr::worker *threads
      ) {
        broad_phase &p     = w.broad;
        const usize  mark  = scratch.pos();
        const bool   wider = reach > p.reach;
        p.reach            = wider ? reach : p.reach;
        ++p.updates;
        box_update s;
        s.w       = &w;
        s.threads = threads;
        s.ahead   = ahead;
        s.wider   = wider;
        s.kept    = 0;
        for( uint32 i = 0; i < 2; ++i ) {
          s.moved[i] = tree_list{ scratch.push_array<uint32>( w.body_count ), 0 };
          s.added[i] = tree_list{ scratch.push_array<uint32>( w.body_count ), 0 };
        }
        sort_active( w, scratch );
        const uint32 looked = wider ? w.body_count : w.active.count;
        const uint32 most   = threads_for( threads, looked, least_bodies );
        s.fate              = most > 1 ? scratch.push_array<uint8>( looked ) : nullptr;
        if( most > 1 ) {
          run_on( most, s, do_look, 0, looked );
        }
        for( uint32 at = 0; at < looked; ++at ) {
          const uint32 i = wider ? at : w.active.slots[at];
          act_on( s, i, most > 1 ? s.fate[at] : look_after( w, p, i, ahead, wider ) );
        }
        for( uint32 tree = 0; tree < 2; ++tree ) {
          move_boxes( p.trees, tree, s.moved[tree].slots, s.moved[tree].count, scratch );
          add_boxes( p.trees, tree, s.added[tree].slots, s.added[tree].count, scratch, threads );
        }
        if( wider ) {
          drop_idle( w );
        } else {
          w.active.count = w.active.sorted = s.kept;
        }
        scratch.pop( scratch.pos() - mark );
      }

      inline uint32 tree_of( const body &b ) { return is_static( b ) ? 0 : 1; }

      // What the broad phase holds of a new body, but for the trees and the list of changed ones.
      inline void box_added( world &w, uint32 slot ) {
        broad_phase &p = w.broad;
        const body  &b = w.bodies[slot];
        look_at( p, slot, b );
        p.moves[slot] = b.inverse_mass != 0;
        p.trees.items[slot].box =
          larger_box( p, slot, b, tree_of( b ), grown( p.exact[slot], p.reach / 2 ) );
      }

      // For add_body: the body can be found from now on.
      inline void note_added( world &w, uint32 slot, mem::arena_ref scratch ) {
        broad_phase &p = w.broad;
        if( !p.options.enabled ) {
          return;
        }
        box_added( w, slot );
        mark_changed( p, slot );
        add_box( p.trees, tree_of( w.bodies[slot] ), slot, p.trees.items[slot].box, scratch );
      }

      // For remove_body and remove_bodies, last: the body is gone and its slot free.
      inline void free_slot( world &w, uint32 slot ) {
        broad_phase &p          = w.broad;
        const uint32 generation = w.bodies[slot].generation;
        note_active( w, slot );
        w.bodies[slot]                     = free_body( next_generation( generation ) );
        w.free_bodies[w.free_body_count++] = slot;
        if( p.options.enabled && p.trees.items[slot].tree != geometric::no_tree ) {
          take_out_box( p.trees, slot );
          mark_changed( p, slot );
        }
      }

      // ---- The pairs that are kept ----

      struct by_slots {
        uint64 key( const body_pair &p ) const { return uint64( p.a ) << 32 | p.b; }
      };

      // Adds the bodies whose larger boxes meet those of `count` changed ones, where one of the two
      // moves, but not those that find the pair themselves. ends: per changed one, where its own
      // end in the list.
      inline void find_around(
        const broad_phase &p, const uint32 *slots, uint32 count, usize *ends,
        geometric::slot_list &found
      ) {
        for( uint32 i = 0; i < count; ++i ) {
          const uint32                slot  = slots[i];
          const geometric::tree_item &k     = p.trees.items[slot];
          const bool                  moves = p.moves[slot];
          const usize                 from  = found.count;
          if( k.tree != geometric::no_tree ) {
            find_in_tree( p.trees, 1, k.box, found );
          }
          if( moves ) {
            find_in_tree( p.trees, 0, k.box, found );
          }
          // without itself, and those that find it too
          usize kept = from;
          for( usize j = from; j < found.count; ++j ) {
            const uint32 other = found.data[j];
            found.data[kept]   = other;
            const bool twice   = p.changed[other] && other < slot;
            kept += other != slot && !twice && ( moves || p.moves[other] ) ? 1 : 0;
          }
          found.count = kept;
          ends[i]     = kept;
        }
      }

      // What find_around found, as pairs.
      inline void write_pairs(
        const uint32 *slots, uint32 count, const usize *ends, const uint32 *found, body_pair *pairs
      ) {
        usize j = 0;
        for( uint32 i = 0; i < count; ++i ) {
          const uint32 slot = slots[i];
          for( ; j < ends[i]; ++j ) {
            const uint32 other = found[j];
            pairs[j]           = other < slot ? body_pair{ other, slot } : body_pair{ slot, other };
          }
        }
      }

      // How many changed bodies a thread takes at a time, and the room for pairs that each piece
      // has. A piece that finds more is searched again by the caller, who can make room.
      constexpr uint32 changed_at_once = 16, pairs_a_piece = 16 * changed_at_once;

      struct changed_search {
        const broad_phase *p;
        body_pair         *pairs;  // pairs_a_piece for each piece
        uint32            *counts; // per piece, all that it found
      };

      inline void search_changed( void *data, uint32 from, uint32 to, thr::worker &me ) {
        const changed_search &s     = **static_cast<const changed_search **>( data );
        const uint32         *slots = s.p->changed_slots + from;
        const uint32          piece = from / changed_at_once;
        usize                 ends[changed_at_once];
        geometric::slot_list  found = geometric::no_slots( me.scratch );
        find_around( *s.p, slots, to - from, ends, found );
        s.counts[piece] = uint32( found.count );
        if( found.count <= pairs_a_piece ) {
          write_pairs( slots, to - from, ends, found.data, s.pairs + piece * pairs_a_piece );
        }
      }

      // changed_pairs on several threads, in no order.
      inline col::slice<body_pair> changed_pairs_on(
        thr::worker &me, uint32 threads, const broad_phase &p, mem::arena_ref scratch
      ) {
        const uint32          pieces = ( p.changed_count + changed_at_once - 1 ) / changed_at_once;
        changed_search        s;
        const changed_search *at = &s;
        s.p                      = &p;
        s.pairs                  = scratch.push_array<body_pair>( usize( pieces ) * pairs_a_piece );
        s.counts                 = scratch.push_array<uint32>( pieces );
        thr::run_pieces( me, search_changed, at, p.changed_count, changed_at_once, threads );
        usize count = 0;
        for( uint32 k = 0; k < pieces; ++k ) {
          count += s.counts[k];
        }
        body_pair *pairs = scratch.push_array<body_pair>( count );
        usize      to    = 0;
        for( uint32 k = 0; k < pieces; ++k ) {
          if( s.counts[k] <= pairs_a_piece ) {
            std::memcpy(
              pairs + to, s.pairs + usize( k ) * pairs_a_piece, s.counts[k] * sizeof( body_pair )
            );
          } else {
            const usize          mark = scratch.pos();
            const uint32         from = k * changed_at_once, left = p.changed_count - from;
            const uint32         some = left < changed_at_once ? left : changed_at_once;
            usize                ends[changed_at_once];
            geometric::slot_list found = geometric::no_slots( scratch );
            find_around( p, p.changed_slots + from, some, ends, found );
            write_pairs( p.changed_slots + from, some, ends, found.data, pairs + to );
            scratch.pop( scratch.pos() - mark );
          }
          to += s.counts[k];
        }
        return col::slice<body_pair>{ pairs, count };
      }

      // The pairs whose larger boxes meet and that have a changed body and one that moves, each
      // once, sorted: scratch's last block, with 12 bytes per pair and 4 per changed body before
      // it, or on several threads 129 per changed body.
      inline col::slice<body_pair> changed_pairs(
        const broad_phase &p, mem::arena_ref scratch, thr::worker *threads
      ) {
        const uint32          most = threads_for( threads, p.changed_count, changed_at_once );
        col::slice<body_pair> pairs{ nullptr, 0 };
        if( most > 1 ) {
          pairs = changed_pairs_on( *threads, most, p, scratch );
        } else {
          usize               *ends  = scratch.push_array<usize>( p.changed_count );
          geometric::slot_list found = geometric::no_slots( scratch );
          find_around( p, p.changed_slots, p.changed_count, ends, found );
          pairs = { scratch.push_array<body_pair>( found.count ), found.count };
          write_pairs( p.changed_slots, p.changed_count, ends, found.data, pairs.data );
        }
        algo::radix_sort( pairs.data, pairs.count, by_slots(), scratch );
        return pairs;
      }

      // All pairs with a body that moves whose larger boxes meet, sorted: the kept ones without
      // those of the changed bodies, and these bodies' pairs of now. They lie in the broad phase,
      // or in scratch when there is no room for them there.
      inline col::slice<body_pair> bring_pairs_up_to_date(
        world &w, mem::arena_ref scratch, thr::worker *threads
      ) {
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
        const col::slice<body_pair> fresh = changed_pairs( p, scratch, threads );
        usize                       stay  = 0;
        for( usize i = 0; i < p.pair_count; ++i ) {
          const body_pair q = p.pairs[i];
          p.pairs[stay]     = q;
          stay += ( p.changed[q.a] | p.changed[q.b] ) ? 0 : 1;
        }
        for( uint32 i = 0; i < p.changed_count; ++i ) {
          p.changed[p.changed_slots[i]] = false;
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
