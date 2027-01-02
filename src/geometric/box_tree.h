#pragma once

#include "../collections/collections.h"
#include "../threads/jobs.h"
#include "axis_box.h"

#if defined( _MSC_VER )
// MSVC warns of the padding that the alignment of box_node gives.
#pragma warning( push )
#pragma warning( disable : 4324 )
#endif

namespace styx {
  namespace geometric {
    // Up to eight boxes, compared at once: each of a node below, or of an item.
    struct box_node {
      alignas( 32 ) fp32 lower[3][8];
      fp32   upper[3][8];
      uint32 child[8]; // a node, or box_leaf | an item's slot, or no_box
    };
    constexpr uint32 box_leaf = 0x80000000u;
    constexpr uint32 no_box   = 0xFFFFFFFFu;

    struct box_tree {
      uint32 root;  // no_box when empty
      uint32 count; // items
      uint32 added; // of them, since the whole tree was made
      uint32 moves; // new boxes for items in it, since then
      // the area of all nodes' boxes now, about what a search costs, and after the last rebuild
      fp64 area, made_area;
    };

    // What lies in a tree: a box, known by its slot.
    struct tree_item {
      axis_boxf box;
      uint32    place; // node << 3 | which of its boxes
      uint8     tree;  // or no_tree
    };

    constexpr uint32 no_tree = 2;

    // Two trees of boxes, whose nodes lie together. An item is in one of them or in none.
    struct box_trees {
      box_tree   tree[2];
      tree_item *items; // per slot
      // there are never more nodes than items
      box_node *nodes;
      uint32   *above;     // per node: where its box is, as tree_item::place; no_box for a root
      fp32     *area;      // per node: its box's area now, below 0 for a spare one
      fp32     *made_area; // per node: when it was made
      uint32    node_count;
      uint32    spare_node; // the first, or no_box; the next is in above
      // once a tree's boxes have grown this many times in all, or its items have moved many times
      // (helpers::most_moves), it is rebuilt, a part in each of so many calls of tend_trees; 1 for
      // all at once
      fp64   rebuild_grown;
      uint32 rebuild_steps;
      // the tree that is being rebuilt, or no_tree, and the nodes left to do
      uint32  rebuilding;
      uint32 *parts;
      uint32  part_count, next_part;
    };

    // Empty trees with room for so many items, or for none. Takes 288 bytes for each.
    box_trees make_box_trees(
      uint32 room, fp64 rebuild_grown, uint32 rebuild_steps, mem::arena_ref memory
    );

    // Puts an item that is in no tree in one. A tree that is added to one by one is made anew now
    // and then. Scratch holds up to 32 bytes per item in the tree and is given back, here and
    // below, but for 36 in tend_trees; and 32 more where there are threads.
    void add_box(
      box_trees &s, uint32 tree, uint32 slot, const axis_boxf &box, mem::arena_ref scratch
    );
    // Puts many in, all at once when that is better. Their boxes are in `items` already. `threads`:
    // a worker of the caller's pool, to make the tree on, here and in tend_trees. It comes out the
    // same.
    void add_boxes(
      box_trees &s, uint32 tree, const uint32 *slots, uint32 count, mem::arena_ref scratch,
      thr::worker *threads = nullptr
    );
    // Takes an item out of its tree.
    void take_out_box( box_trees &s, uint32 slot );
    // For items of one tree whose boxes in `items` have changed.
    void move_boxes(
      box_trees &s, uint32 tree, const uint32 *slots, uint32 count, mem::arena_ref scratch
    );
    // Moves the boxes in the first `count` slots, which hold all that is in the trees.
    void shift_trees( box_trees &s, uint32 count, const vec3 &by );

    // Rebuilds the trees whose boxes have grown too much or whose items have moved many times, one
    // at a time, a part per call. Call it now and then, such as once a step.
    void tend_trees( box_trees &s, mem::arena_ref scratch, thr::worker *threads = nullptr );

    // Slots found, the arena's last block, with room to grow.
    struct slot_list {
      uint32        *data;
      usize          count, room;
      mem::arena_ref arena;
    };
    slot_list no_slots( mem::arena_ref arena );
    // Makes room for so many more, for a caller that adds some itself.
    void make_room( slot_list &l, usize more = 8 );
    // Adds the items of a tree whose boxes meet b, in no order.
    void find_in_tree( const box_trees &s, uint32 tree, const axis_boxf &b, slot_list &out );

    // A box that goes straight from where it is, or a point for a ray: what it is compared by.
    struct box_path {
      axis_boxf from, over;               // where it starts, and all it passes over
      fp32      to_enter[3], to_leave[3]; // 1 / how far it goes, a little less and a little more
      bool      goes[3];                  // whether it goes anywhere along the axis
    };

    // A search for the items whose boxes a moving box meets, which hands them out one by one, about
    // in the order that it meets them. The caller finds out what each item is hit by, and tells how
    // early the best hit is, so that all that lies behind it is passed over:
    //
    //   box_search q = search_path( s, 3, box, move );
    //   fp64       first = 1;
    //   for( box_met m = next_met( s, q, first ); m.slot != no_box; m = next_met( s, q, first ) ) {
    //     ... if the item is hit at a time t before `first`: first = t
    //   }
    //
    // With `until` left at 1 it goes through all of them. The trees mustn't change meanwhile. It
    // takes 4 KB on the stack and no other memory.
    struct box_search {
      box_path path;
      uint32   count;
      // to look at yet, the next one last: at most 7 for each node on the way down and the two
      // roots. No tree gets deeper than 70 nodes (helpers::most_depth, twice while in parts).
      uint32 child[512];
      fp32   time[512];
    };
    // `trees`: 1 for the first, 2 for the second, 3 for both.
    box_search search_path( const box_trees &s, uint32 trees, const axis_box &b, const vec3 &move );

    struct box_met {
      uint32 slot; // no_box when there are no more
      fp64   time; // when the boxes meet, 0 to 1 over the move, or a little before
    };
    // The next one that is met at `until` or before.
    box_met next_met( const box_trees &s, box_search &q, fp64 until );
  } // namespace geometric
} // namespace styx

#if defined( _MSC_VER )
#pragma warning( pop )
#endif

#include "box_tree.inl"
