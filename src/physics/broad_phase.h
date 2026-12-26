#pragma once

#include "../geometric/geometric.h"

#if defined( _MSC_VER )
// MSVC warns of the padding that the alignment of vec3 and box_node gives.
#pragma warning( push )
#pragma warning( disable : 4324 )
#endif

namespace styx {
  namespace physics {
    // The broad phase: which bodies are close enough to look at. A world has one unless
    // make_world is told otherwise, and keeps it itself; this is what it holds.
    //
    // Every body lies in one of two trees of boxes, one of the static bodies and one of the others.
    // A body that moves gets a larger box than it needs, and nothing changes in the trees as long
    // as it stays inside. The pairs of bodies whose larger boxes meet are kept from search to
    // search, and only a body that left its box is searched for again.
    //
    // It only decides what is compared: the pairs found, and so all that follows, are the same to
    // the bit as when every body is compared with every other.

    // Two bodies' slots, a below b.
    struct body_pair {
      uint32 a, b;
    };

    struct broad_phase_options {
      // Without one, find_pairs compares all bodies with each other and the searches in queries.h
      // look at them all. That takes no memory, and is as fast up to a couple of hundred bodies.
      bool enabled = true;
      // The room that a moving body's box has to each side, m, and how far ahead along its velocity
      // it reaches, s. The latter varies between half and one and a half times this, or bodies that
      // started together would all leave their boxes in the same step.
      fp64 margin = 0.05;
      fp64 ahead  = 4.0 / 60;
      // Room for the pairs that are kept, per body that the world has room for. While there are
      // more, every body is searched for in every step.
      uint32 pairs_per_body = 16;
      // As bodies move, the boxes in a tree grow and searches get slower. Once they have grown this
      // many times in all, the tree is rebuilt, a part in each of so many steps; 1 for all at once.
      fp64   rebuild_grown = 1.5;
      uint32 rebuild_steps = 16;
    };

    // A box along the world's axes that holds a shape.
    struct axis_box {
      fp64 lower[3], upper[3];
    };
    // The same in the trees, rounded outwards.
    struct axis_boxf {
      fp32 lower[3], upper[3];
    };

    // Up to eight boxes, compared at once: each of a node below, or of a body.
    struct box_node {
      alignas( 32 ) fp32 lower[3][8];
      fp32   upper[3][8];
      uint32 child[8]; // a node, or box_leaf | a body's slot, or no_box
    };
    constexpr uint32 box_leaf = 0x80000000u;
    constexpr uint32 no_box   = 0xFFFFFFFFu;

    struct box_tree {
      uint32 root;  // no_box when empty
      uint32 count; // bodies
      uint32 added; // of them, since the whole tree was made
      // the area of all nodes' boxes now, about what a search costs, and after the last rebuild
      fp64 area, made_area;
    };

    // What the broad phase knows of the body in a slot: where it was when last looked at.
    struct broad_body {
      vec3                  position;
      quat                  rotation;
      geometric::shape_core core;
      axis_boxf             larger;  // its box in the tree
      uint32                place;   // there: node << 3 | which of its boxes
      uint8                 tree;    // 0 the static bodies', 1 the others', 2 in none
      bool                  changed; // to be searched for again; then in broad_phase::changed
      bool                  moves;   // awake and not static: only pairs with such a body are kept
    };

    struct broad_phase {
      broad_phase_options options;
      fp64                reach;   // the largest that pairs were searched for with, m
      uint32              updates; // times the boxes were brought up to date
      // per slot
      broad_body *bodies;
      axis_box   *exact; // its shape's box, where it was when last looked at
      uint32     *changed;
      uint32      changed_count;
      // the trees, whose nodes lie together; there are never more of them than bodies
      box_tree  trees[2];
      box_node *nodes;
      uint32   *above;     // per node: where its box is, as broad_body::place; no_box for a root
      fp32     *area;      // per node: its box's area now, below 0 for a spare one
      fp32     *made_area; // per node: when it was made
      uint32    node_count;
      uint32    spare_node; // the first, or no_box; the next is in above
      // the tree that is being rebuilt, or 2, and the nodes left to do
      uint32  rebuilding;
      uint32 *parts;
      uint32  part_count, next_part;
      // the pairs whose larger boxes meet, sorted, when pairs_known
      body_pair *pairs;
      usize      pair_count, pair_room;
      bool       pairs_known;
    };
  } // namespace physics
} // namespace styx

#if defined( _MSC_VER )
#pragma warning( pop )
#endif
