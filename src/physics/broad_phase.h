#pragma once

#include "../geometric/geometric.h"

#if defined( _MSC_VER )
// MSVC warns of the padding that the alignment of vec3 gives.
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
      // started together would all leave their boxes in the same step. Beside that it has room for
      // as far as its surface turns in the time `turning`, s. More room makes a box last longer,
      // but it then meets more others.
      fp64 margin  = 0.03;
      fp64 ahead   = 4.0 / 60;
      fp64 turning = 1.0 / 60;
      // Room for the pairs that are kept, per body that the world has room for. While there are
      // more, every body is searched for in every step.
      uint32 pairs_per_body = 16;
      // As bodies move, the boxes in a tree grow and searches get slower. Once they have grown this
      // many times in all, or the bodies have left their boxes many times, the tree is rebuilt, a
      // part in each of so many steps; 1 for all at once.
      fp64   rebuild_grown = 1.5;
      uint32 rebuild_steps = 16;
    };

    // Where the body in a slot was when the broad phase last looked at it.
    struct broad_body {
      vec3                             position;
      quat                             rotation;
      geometric::shape_core            core;
      const geometric::combined_shape *combined;
    };

    struct broad_phase {
      broad_phase_options options;
      fp64                reach;   // the largest that pairs were searched for with, m
      uint32              updates; // times the boxes were brought up to date
      // the bodies' larger boxes, by slot: tree 0 has the static bodies', 1 the others'
      geometric::box_trees trees;
      // per slot
      broad_body          *bodies;
      geometric::axis_box *exact;   // its shape's box, where it was when last looked at
      bool                *moves;   // awake and not static: only pairs with such a body are kept
      bool                *changed; // to be searched for again; then in changed_slots
      uint32              *changed_slots;
      uint32               changed_count;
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
