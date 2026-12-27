#pragma once

// Finds faults in trees of boxes, for the tests of geometric and physics.

namespace styx {
  namespace box_tree_test {
    using namespace geometric;

    // Whether a tree is whole: every box holds what lies below it, everything knows its place,
    // nodes hold two or more, and the counts and the sum of the areas are right.
    struct tree_tally {
      uint32 items, nodes, wrong, deepest;
      fp64   area;
    };
    inline void tally_node( const box_trees &p, uint32 node, uint32 depth, tree_tally &t ) {
      uint32 children = 0;
      ++t.nodes;
      t.deepest           = depth > t.deepest ? depth : t.deepest;
      const axis_boxf all = geometric::helpers::node_box( p, node );
      t.area += area_of( all );
      t.wrong += p.area[node] != area_of( all ) ? 1 : 0;
      for( uint32 j = 0; j < 8; ++j ) {
        const uint32 c = p.nodes[node].child[j], place = node << 3 | j;
        if( c == no_box ) {
          t.wrong +=
            geometric::helpers::box_in( p, place ).lower[0] != geometric::helpers::beyond_all ? 1 :
                                                                                                0;
          continue;
        }
        ++children;
        const axis_boxf b = geometric::helpers::box_in( p, place );
        if( ( c & box_leaf ) != 0 ) {
          const tree_item &k = p.items[c & ~box_leaf];
          ++t.items;
          t.wrong += k.place != place || std::memcmp( &b, &k.box, sizeof( b ) ) != 0 ? 1 : 0;
        } else {
          const axis_boxf below = geometric::helpers::node_box( p, c );
          t.wrong += p.above[c] != place || std::memcmp( &b, &below, sizeof( b ) ) != 0 ? 1 : 0;
          tally_node( p, c, depth + 1, t );
        }
      }
      t.wrong += children < 2 && p.above[node] != no_box ? 1 : 0;
    }

    // How much is wrong with the trees, which should hold so many items.
    inline uint32 faults_of( const box_trees &p, uint32 count ) {
      uint32 wrong = 0, nodes = 0, items = 0, spare = 0;
      for( uint32 tree = 0; tree < 2; ++tree ) {
        tree_tally t = {};
        if( p.tree[tree].root != no_box ) {
          wrong += p.above[p.tree[tree].root] != no_box ? 1 : 0;
          tally_node( p, p.tree[tree].root, 1, t );
        }
        wrong += t.wrong + ( t.items != p.tree[tree].count ? 1 : 0 );
        wrong += std::fabs( t.area - p.tree[tree].area ) > 1e-6 * ( 1 + t.area ) ? 1 : 0;
        nodes += t.nodes;
        items += t.items;
      }
      for( uint32 n = p.spare_node; n != no_box; n = p.above[n] ) {
        ++spare;
      }
      return wrong + ( items != count || nodes + spare != p.node_count ? 1 : 0 );
    }
  } // namespace box_tree_test
} // namespace styx
