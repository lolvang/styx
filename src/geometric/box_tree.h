#pragma once

#include "../collections/collections.h"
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
      // once a tree's boxes have grown this many times in all it is rebuilt, a part in each of so
      // many calls of tend_trees; 1 for all at once
      fp64   rebuild_grown;
      uint32 rebuild_steps;
      // the tree that is being rebuilt, or no_tree, and the nodes left to do
      uint32  rebuilding;
      uint32 *parts;
      uint32  part_count, next_part;
    };
  } // namespace geometric
} // namespace styx

#if defined( _MSC_VER )
#pragma warning( pop )
#endif

#include "helpers/box_tree_helpers.inl"
