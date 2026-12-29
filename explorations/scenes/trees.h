#pragma once

// How good the broad phase's trees of boxes are: how full their nodes are, and how many of them a
// search visits. Counted from outside, so the library needs no counters, and without any noise.

#include "scenes.h"
#include <cstdio>

namespace scenes {
  // By what a node holds: only items, only nodes, or both.
  enum node_kind : uint32 { node_of_items, node_of_nodes, node_of_both, node_kinds };

  // Sums over a run's steps.
  struct tree_tally {
    uint64 steps, items, depth; // depth: of all items, 1 in the root
    uint64 nodes[node_kinds], used[node_kinds];
    uint64 searches, visits, vain; // vain: of the visits, those that met nothing
  };

  inline void tally_nodes(
    const geometric::box_trees &s, uint32 node, uint32 depth, tree_tally &t
  ) {
    uint32 items = 0, nodes = 0;
    for( uint32 c : s.nodes[node].child ) {
      if( c == geometric::no_box ) {
        continue;
      }
      if( ( c & geometric::box_leaf ) != 0 ) {
        ++items;
      } else {
        ++nodes;
        tally_nodes( s, c, depth + 1, t );
      }
    }
    const node_kind kind = nodes == 0 ? node_of_items : items == 0 ? node_of_nodes : node_of_both;
    ++t.nodes[kind];
    t.used[kind] += items + nodes;
    t.items += items;
    t.depth += uint64( items ) * depth;
  }

  // A search as find_in_tree does it.
  inline void tally_visits(
    const geometric::box_trees &s, uint32 node, const geometric::axis_boxf &b, tree_tally &t
  ) {
    const geometric::box_node &n   = s.nodes[node];
    const uint32               met = geometric::helpers::boxes_met( n, b );
    ++t.visits;
    t.vain += met == 0 ? 1 : 0;
    for( uint32 j = 0; j < 8; ++j ) {
      if( ( met >> j & 1 ) != 0 && ( n.child[j] & geometric::box_leaf ) == 0 ) {
        tally_visits( s, n.child[j], b, t );
      }
    }
  }

  // Adds the trees as they are now, each searched for every body that is awake.
  inline void tally_trees( const physics::world &w, tree_tally ( &t )[2] ) {
    const geometric::box_trees &s = w.broad.trees;
    for( uint32 k = 0; k < 2; ++k ) {
      if( s.tree[k].root == geometric::no_box ) {
        continue;
      }
      ++t[k].steps;
      tally_nodes( s, s.tree[k].root, 1, t[k] );
      for( uint32 i = 0; i < w.body_count; ++i ) {
        if( w.bodies[i].used && w.bodies[i].inverse_mass > 0 ) {
          ++t[k].searches;
          tally_visits( s, s.tree[k].root, s.items[i].box, t[k] );
        }
      }
    }
  }

  inline void print_trees_head() {
    std::printf(
      "The broad phase's trees, the mean over a run of the soft step. Load: the places in use in a "
      "node, of 8; more is fuller, not always better. In brackets the share of all nodes. Depth: "
      "the nodes on the way down to an item. Visits: the nodes that a search looks at, for every "
      "body awake in every step, and how many of them met nothing; lower is better.\n\n"
      "| scene | tree | items | nodes | load | only items | only nodes | both | depth | visits | "
      "in "
      "vain |\n|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"
    );
  }

  inline void print_trees( const char *name, const tree_tally ( &t )[2] ) {
    for( uint32 k = 2; k-- > 0; ) {
      const tree_tally &a = t[k];
      if( a.steps == 0 || a.searches == 0 ) {
        continue;
      }
      uint64 nodes = 0, used = 0;
      for( uint32 i = 0; i < node_kinds; ++i ) {
        nodes += a.nodes[i];
        used += a.used[i];
      }
      const fp64 steps = fp64( a.steps ), all = fp64( nodes ), searches = fp64( a.searches );
      std::printf(
        "| %s | %s | %.0f | %.0f | %.2f |", name, k == 1 ? "moving" : "static",
        fp64( a.items ) / steps, all / steps, fp64( used ) / all
      );
      for( uint32 i = 0; i < node_kinds; ++i ) {
        if( a.nodes[i] == 0 ) {
          std::printf( " - |" );
        } else {
          std::printf(
            " %.2f (%.0f %%) |", fp64( a.used[i] ) / fp64( a.nodes[i] ),
            100 * fp64( a.nodes[i] ) / all
          );
        }
      }
      std::printf(
        " %.2f | %.3f | %.3f |\n", fp64( a.depth ) / fp64( a.items ), fp64( a.visits ) / searches,
        fp64( a.vain ) / searches
      );
    }
    std::fflush( stdout );
  }
} // namespace scenes
