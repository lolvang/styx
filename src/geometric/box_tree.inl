#pragma once
#include <cmath>

#include "helpers/box_tree_helpers.inl"

namespace styx {
  namespace geometric {
    inline box_trees make_box_trees(
      uint32 room, fp64 rebuild_grown, uint32 rebuild_steps, mem::arena_ref memory
    ) {
      box_trees s;
      mem::set<sizeof( s )>( &s, 0 );
      s.tree[0].root = s.tree[1].root = no_box;
      s.spare_node                    = no_box;
      s.rebuilding                    = no_tree;
      s.rebuild_grown                 = rebuild_grown;
      s.rebuild_steps                 = rebuild_steps;
      if( room == 0 ) {
        return s;
      }
      s.nodes     = memory.push_array<box_node>( room );
      s.items     = memory.push_array<tree_item>( room );
      s.above     = memory.push_array<uint32>( room );
      s.area      = memory.push_array<fp32>( room );
      s.made_area = memory.push_array<fp32>( room );
      s.parts     = memory.push_array<uint32>( room );
      for( uint32 i = 0; i < room; ++i ) {
        s.items[i].tree = uint8( no_tree );
      }
      return s;
    }

    inline void add_box(
      box_trees &s, uint32 tree, uint32 slot, const axis_boxf &box, mem::arena_ref scratch
    ) {
      s.items[slot].box = box;
      helpers::add_one( s, tree, slot, scratch );
    }

    inline void add_boxes(
      box_trees &s, uint32 tree, const uint32 *slots, uint32 count, mem::arena_ref scratch,
      thr::worker *threads
    ) {
      if( count > s.tree[tree].count / 2 + 32 ) {
        helpers::remake_tree( s, tree, slots, count, scratch, threads );
        return;
      }
      for( uint32 i = 0; i < count; ++i ) {
        helpers::add_one( s, tree, slots[i], scratch );
      }
    }

    inline void take_out_box( box_trees &s, uint32 slot ) {
      box_tree  &t      = s.tree[s.items[slot].tree];
      const fp64 before = t.area;
      helpers::remove_box( s, slot );
      const fp64 left = t.made_area - ( before - t.area );
      t.made_area     = left > 0 ? left : 0;
    }

    inline void move_boxes(
      box_trees &s, uint32 tree, const uint32 *slots, uint32 count, mem::arena_ref scratch
    ) {
      box_tree &t = s.tree[tree];
      t.moves += count;
      for( uint32 i = 0; i < count; ++i ) {
        const tree_item &k = s.items[slots[i]];
        helpers::set_box( s, k.place, k.box );
      }
      if( 8 * usize( count ) > t.count ) {
        helpers::refit( s, t, t.root, false );
      } else {
        uint32 last = no_box;
        for( uint32 i = 0; i < count; ++i ) {
          const uint32 node = s.items[slots[i]].place >> 3;
          if( node != last ) { // one climb does all items of a node
            helpers::climb( s, t, node, helpers::node_box( s, node ) );
          }
          last = node;
        }
      }
      // one that stretched its node to twice what it was made with is put in anew
      for( uint32 i = 0; i < count; ++i ) {
        const uint32 slot = slots[i], node = s.items[slot].place >> 3;
        if( s.area[node] > 2 * s.made_area[node] ) {
          helpers::remove_box( s, slot );
          helpers::insert_shallow( s, tree, slot, scratch );
        }
      }
    }

    inline void shift_trees( box_trees &s, uint32 count, const vec3 &by ) {
      for( uint32 i = 0; i < count; ++i ) {
        shift_box( s.items[i].box, by );
      }
      for( box_tree &t : s.tree ) {
        if( t.root != no_box ) {
          helpers::shift_node( s, t, t.root );
        }
      }
    }

    inline void tend_trees( box_trees &s, mem::arena_ref scratch, thr::worker *threads ) {
      for( uint32 tree = 0; tree < 2 && s.rebuilding == no_tree; ++tree ) {
        const box_tree &t     = s.tree[tree];
        const bool      grown = t.area > s.rebuild_grown * t.made_area;
        if( t.count <= 8 || !( grown || helpers::is_worn( t ) || helpers::is_patched( t ) ) ) {
          continue;
        }
        if( helpers::in_parts( s, t ) ) {
          helpers::begin_rebuild( s, tree, scratch, threads );
          return;
        }
        helpers::remake_tree( s, tree, nullptr, 0, scratch, threads );
      }
      if( s.rebuilding != no_tree ) {
        const fp64 count = s.tree[s.rebuilding].count + 1.0; // it may be empty by now
        const fp64 part  = count < helpers::part_items ? count : helpers::part_items;
        helpers::go_on_rebuilding(
          s, count * std::log2( part + 2 ) / s.rebuild_steps, scratch, threads
        );
      }
    }

    inline slot_list no_slots( mem::arena_ref arena ) {
      void *place = arena.push_bytes( 0, alignof( uint32 ) );
      return slot_list{ static_cast<uint32 *>( place ), 0, 0, arena };
    }

    STYX_FORCE_INLINE void make_room( slot_list &l, usize more ) {
      const usize needed = l.count + more;
      if( l.room >= needed ) {
        return;
      }
      const usize doubled = 2 * l.room + 64, had = l.room * sizeof( uint32 );
      const usize to = doubled > needed ? doubled : needed;
      if( !l.arena.resize_last( l.data, had, to * sizeof( uint32 ) ) ) {
        // no room to double: what is needed, or the full arena is reported
        l.arena.push_bytes( ( needed - l.room ) * sizeof( uint32 ), alignof( uint32 ) );
        l.room = needed;
        return;
      }
      l.room = to;
    }

    inline void find_in_tree(
      const box_trees &s, uint32 tree, const axis_boxf &b, slot_list &out
    ) {
      if( s.tree[tree].root != no_box ) {
        helpers::find_in_node( s, s.tree[tree].root, b, out );
      }
    }

    inline box_search search_path(
      const box_trees &s, uint32 trees, const axis_box &b, const vec3 &move
    ) {
      box_search q;
      q.path  = helpers::path_of( b, move );
      q.count = 0;
      for( uint32 tree = 2; tree-- > 0; ) {
        if( ( trees >> tree & 1 ) != 0 && s.tree[tree].root != no_box ) {
          q.child[q.count]  = s.tree[tree].root;
          q.time[q.count++] = 0;
        }
      }
      return q;
    }

    inline box_met next_met( const box_trees &s, box_search &q, fp64 until ) {
      while( q.count > 0 ) {
        const uint32 c = q.child[--q.count];
        const fp32   t = q.time[q.count];
        if( t > until ) {
          continue;
        }
        if( ( c & box_leaf ) != 0 ) {
          return box_met{ c & ~box_leaf, t };
        }
        helpers::add_children( s.nodes[c], q, fp32( until ) );
      }
      return box_met{ no_box, 1 };
    }
  } // namespace geometric
} // namespace styx
