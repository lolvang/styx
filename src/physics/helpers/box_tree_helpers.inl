#pragma once
#include <cmath>
#include <cstring>

// Trees of boxes (namespace styx::physics::helpers, not part of the API).

#if defined( VECMATH_HAS_AVX )
#include "../avx/box_node_avx.inl"
#else
#if defined( VECMATH_HAS_SSE2 )
#include "../sse/box_node_sse.inl"
#else
#if defined( VECMATH_HAS_NEON )
#include "../neon/box_node_neon.inl"
#else
#include "../scalar/box_node_scalar.inl"
#endif
#endif
#endif

namespace styx {
  namespace physics {
    namespace helpers {
      // ---- The state ----

      // Empty trees with room for so many items, or for none. Takes 272 bytes for each.
      inline box_trees make_box_trees(
        uint32 room, fp64 rebuild_grown, uint32 rebuild_steps, mem::arena_ref memory
      ) {
        box_trees s;
        std::memset( &s, 0, sizeof( s ) );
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

      // ---- Nodes ----

      inline void set_box( box_trees &s, uint32 place, const geometric::axis_boxf &b ) {
        box_node &n = s.nodes[place >> 3];
        for( uint32 k = 0; k < 3; ++k ) {
          n.lower[k][place & 7] = b.lower[k];
          n.upper[k][place & 7] = b.upper[k];
        }
      }

      inline geometric::axis_boxf box_in( const box_trees &s, uint32 place ) {
        const box_node      &n = s.nodes[place >> 3];
        geometric::axis_boxf b;
        for( uint32 k = 0; k < 3; ++k ) {
          b.lower[k] = n.lower[k][place & 7];
          b.upper[k] = n.upper[k][place & 7];
        }
        return b;
      }

      // The box of all that a node holds.
      inline geometric::axis_boxf node_box( const box_trees &s, uint32 node ) {
        const box_node      &n = s.nodes[node];
        geometric::axis_boxf b;
        for( uint32 k = 0; k < 3; ++k ) {
          fp32 lower = n.lower[k][0], upper = n.upper[k][0];
          for( uint32 j = 1; j < 8; ++j ) {
            lower = n.lower[k][j] < lower ? n.lower[k][j] : lower;
            upper = n.upper[k][j] > upper ? n.upper[k][j] : upper;
          }
          b.lower[k] = lower;
          b.upper[k] = upper;
        }
        return b;
      }

      // Puts a node or an item in a place, which it then knows.
      inline void hang( box_trees &s, uint32 place, uint32 child ) {
        s.nodes[place >> 3].child[place & 7] = child;
        if( child == no_box ) {
          return;
        }
        if( ( child & box_leaf ) != 0 ) {
          s.items[child & ~box_leaf].place = place;
        } else {
          s.above[child] = place;
        }
      }

      // A node for the caller to fill.
      inline uint32 take_node( box_trees &s ) {
        uint32 n = s.spare_node;
        if( n != no_box ) {
          s.spare_node = s.above[n];
        } else {
          n = s.node_count++;
        }
        s.area[n]      = 0;
        s.made_area[n] = 0;
        return n;
      }

      inline uint32 empty_node( box_trees &s ) {
        const uint32 n = take_node( s );
        for( uint32 j = 0; j < 8; ++j ) {
          s.nodes[n].child[j] = no_box;
          set_box( s, n << 3 | j, geometric::empty_box() );
        }
        return n;
      }

      inline void free_node( box_trees &s, box_tree &t, uint32 n ) {
        t.area -= s.area[n];
        s.area[n]    = -1;
        s.above[n]   = s.spare_node;
        s.spare_node = n;
      }

      // Brings a node's area up to date, given its box.
      inline void set_area(
        box_trees &s, box_tree &t, uint32 node, const geometric::axis_boxf &b
      ) {
        const fp32 now = area_of( b );
        t.area += fp64( now ) - s.area[node];
        s.area[node] = now;
      }

      // The boxes above a node, after some in it changed.
      inline void climb( box_trees &s, box_tree &t, uint32 node ) {
        for( ;; ) {
          const geometric::axis_boxf now = node_box( s, node );
          set_area( s, t, node, now );
          const uint32 place = s.above[node];
          if( place == no_box ) {
            return;
          }
          const geometric::axis_boxf old = box_in( s, place );
          if( std::memcmp( &now, &old, sizeof( geometric::axis_boxf ) ) == 0 ) {
            return;
          }
          set_box( s, place, now );
          node = place >> 3;
        }
      }

      // ---- Items in and out ----

      // Puts an item in a tree by its box, below the nodes that grow the least. Returns how
      // many nodes lie above it.
      inline uint32 insert_box( box_trees &s, uint32 tree, uint32 slot ) {
        box_tree                   &t = s.tree[tree];
        const geometric::axis_boxf &b = s.items[slot].box;
        s.items[slot].tree            = uint8( tree );
        ++t.count;
        if( t.root == no_box ) {
          t.root          = empty_node( s );
          s.above[t.root] = no_box;
        }
        uint32 node = t.root, depth = 1;
        for( ;; ++depth ) {
          uint32 best = 8, open = 8;
          fp32   least = 0;
          for( uint32 j = 0; j < 8; ++j ) {
            if( s.nodes[node].child[j] == no_box ) {
              open = j;
              continue;
            }
            const geometric::axis_boxf c      = box_in( s, node << 3 | j );
            const fp32                 growth = area_of( joined( c, b ) ) - area_of( c );
            if( best == 8 || growth < least ) {
              least = growth;
              best  = j;
            }
          }
          const bool inner = best < 8 && ( s.nodes[node].child[best] & box_leaf ) == 0;
          if( open < 8 && !( inner && least < area_of( b ) ) ) {
            hang( s, node << 3 | open, box_leaf | slot );
            set_box( s, node << 3 | open, b );
            const fp32 now    = area_of( node_box( s, node ) );
            s.made_area[node] = now > s.made_area[node] ? now : s.made_area[node];
            climb( s, t, node );
            return depth;
          }
          if( inner ) {
            node = s.nodes[node].child[best];
            continue;
          }
          // full of items: the closest one and this share a node of their own
          const uint32 place = node << 3 | best, pair = empty_node( s );
          set_box( s, pair << 3, box_in( s, place ) );
          hang( s, pair << 3, s.nodes[node].child[best] );
          set_box( s, pair << 3 | 1, b );
          hang( s, pair << 3 | 1, box_leaf | slot );
          s.made_area[pair] = area_of( node_box( s, pair ) );
          hang( s, place, pair );
          climb( s, t, pair );
          return depth + 1;
        }
      }

      inline void remove_box( box_trees &s, uint32 slot ) {
        box_tree    &t     = s.tree[s.items[slot].tree];
        const uint32 place = s.items[slot].place;
        uint32       node  = place >> 3;
        s.items[slot].tree = uint8( no_tree );
        --t.count;
        set_box( s, place, geometric::empty_box() );
        s.nodes[node].child[place & 7] = no_box;
        uint32 left = 0, last = 0;
        for( uint32 j = 0; j < 8; ++j ) {
          if( s.nodes[node].child[j] != no_box ) {
            ++left;
            last = j;
          }
        }
        if( s.above[node] == no_box ) {
          if( left == 0 ) {
            free_node( s, t, node );
            t.root = no_box;
            return;
          }
        } else if( left == 1 ) { // what is left takes the node's place, so all have two or more
          const uint32 up = s.above[node];
          set_box( s, up, box_in( s, node << 3 | last ) );
          hang( s, up, s.nodes[node].child[last] );
          free_node( s, t, node );
          node = up >> 3;
        }
        climb( s, t, node );
      }

      // ---- Making a tree of many at once ----

      // Splits items[0 .. n) in two where the parts' areas times their numbers are least, of 15
      // planes across each axis, or in the middle where all lie in one point. Returns how many
      // are in the first part.
      inline uint32 split_boxes( uint32 *items, uint32 n, const geometric::axis_boxf *box ) {
        constexpr uint32     bins    = 16;
        geometric::axis_boxf centres = geometric::empty_box(); // of twice the centres
        for( uint32 i = 0; i < n; ++i ) {
          const geometric::axis_boxf &b = box[items[i]];
          for( uint32 k = 0; k < 3; ++k ) {
            const fp32 c     = b.lower[k] + b.upper[k];
            centres.lower[k] = c < centres.lower[k] ? c : centres.lower[k];
            centres.upper[k] = c > centres.upper[k] ? c : centres.upper[k];
          }
        }
        fp64   best       = 0;
        fp32   best_scale = 0;
        uint32 axis = 3, cut = 0;
        for( uint32 k = 0; k < 3; ++k ) {
          const fp32 wide = centres.upper[k] - centres.lower[k];
          if( !( wide > 1e-20f ) ) {
            continue;
          }
          const fp32           scale = 15.999f / wide;
          geometric::axis_boxf bin[bins];
          uint32               in[bins] = {};
          for( uint32 j = 0; j < bins; ++j ) {
            bin[j] = geometric::empty_box();
          }
          for( uint32 i = 0; i < n; ++i ) {
            const geometric::axis_boxf &b = box[items[i]];
            const uint32 j = uint32( ( b.lower[k] + b.upper[k] - centres.lower[k] ) * scale );
            bin[j]         = joined( bin[j], b );
            ++in[j];
          }
          fp64                 after[bins];
          geometric::axis_boxf all   = geometric::empty_box();
          uint32               count = 0;
          for( uint32 j = bins - 1; j > 0; --j ) {
            all = joined( all, bin[j] );
            count += in[j];
            after[j] = fp64( area_of( all ) ) * count;
          }
          all   = geometric::empty_box();
          count = 0;
          for( uint32 j = 0; j + 1 < bins; ++j ) {
            all = joined( all, bin[j] );
            count += in[j];
            const fp64 cost = fp64( area_of( all ) ) * count + after[j + 1];
            if( count > 0 && count < n && ( axis == 3 || cost < best ) ) {
              best       = cost;
              best_scale = scale;
              axis       = k;
              cut        = j;
            }
          }
        }
        if( axis == 3 ) {
          return n / 2;
        }
        const fp32 from  = centres.lower[axis];
        uint32     first = 0;
        for( uint32 i = 0; i < n; ++i ) {
          const geometric::axis_boxf &b = box[items[i]];
          if( uint32( ( b.lower[axis] + b.upper[axis] - from ) * best_scale ) <= cut ) {
            const uint32 t = items[i];
            items[i]       = items[first];
            items[first++] = t;
          }
        }
        return first;
      }

      // Makes the node hold items[0 .. n), two or more, with new nodes below it. An item i becomes
      // the child box_leaf | i. Sets children only: no boxes, and no places.
      inline void make_node(
        box_trees &s, uint32 node, uint32 *items, uint32 n, const geometric::axis_boxf *box
      ) {
        uint32 start[9] = { 0, n }, count = 1;
        while( count < 8 && count < n ) {
          uint32 most = 0, which = 0;
          for( uint32 i = 0; i < count; ++i ) {
            if( start[i + 1] - start[i] > most ) {
              most  = start[i + 1] - start[i];
              which = i;
            }
          }
          const uint32 first = split_boxes( items + start[which], most, box );
          for( uint32 i = count; i > which; --i ) {
            start[i + 1] = start[i];
          }
          start[which + 1] = start[which] + first;
          ++count;
        }
        for( uint32 i = 0; i < 8; ++i ) {
          const uint32 many  = i < count ? start[i + 1] - start[i] : 0;
          uint32       child = no_box;
          if( many == 1 ) {
            child = box_leaf | items[start[i]];
          } else if( many > 1 ) {
            child = take_node( s );
            make_node( s, child, items + start[i], many, box );
          }
          s.nodes[node].child[i] = child;
        }
      }

      // The boxes in a node and all below it, from the items' up. When the nodes are `fresh` from
      // make_node, the items' own too, the places, and the areas to grow from.
      inline geometric::axis_boxf refit( box_trees &s, box_tree &t, uint32 node, bool fresh ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = s.nodes[node].child[j], place = node << 3 | j;
          if( c != no_box && ( c & box_leaf ) == 0 ) {
            set_box( s, place, refit( s, t, c, fresh ) );
          } else if( fresh ) {
            set_box( s, place, c == no_box ? geometric::empty_box() : s.items[c & ~box_leaf].box );
          }
          if( fresh ) {
            hang( s, place, c );
          }
        }
        const geometric::axis_boxf all = node_box( s, node );
        set_area( s, t, node, all );
        if( fresh ) {
          s.made_area[node] = s.area[node];
        }
        return all;
      }

      // Lists the items below a node from `count` on, frees the nodes there, and returns how many
      // there are then.
      inline uint32 empty_out(
        box_trees &s, box_tree &t, uint32 node, uint32 *slots, uint32 count
      ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = s.nodes[node].child[j];
          if( c == no_box ) {
            continue;
          }
          if( ( c & box_leaf ) != 0 ) {
            slots[count++] = c & ~box_leaf;
          } else {
            count = empty_out( s, t, c, slots, count );
            free_node( s, t, c );
          }
        }
        return count;
      }

      // Gives the leaves of make_node's nodes, items of a list, the slots that the list has there.
      inline void name_items( box_trees &s, uint32 node, const uint32 *slots ) {
        for( uint32 j = 0; j < 8; ++j ) {
          uint32 &c = s.nodes[node].child[j];
          if( c == no_box ) {
            continue;
          }
          if( ( c & box_leaf ) != 0 ) {
            c = box_leaf | slots[c & ~box_leaf];
          } else {
            name_items( s, c, slots );
          }
        }
      }

      // Makes all below a node anew, with more items in it, which the tree already counts. Returns
      // how many items it then holds. Scratch holds 32 bytes for each in the tree and is given
      // back.
      inline uint32 remake(
        box_trees &s, box_tree &t, uint32 node, const uint32 *more, uint32 more_count,
        mem::arena_ref scratch
      ) {
        const usize mark  = scratch.pos();
        uint32     *slots = scratch.push_array<uint32>( t.count );
        uint32      count = empty_out( s, t, node, slots, 0 );
        for( uint32 i = 0; i < more_count; ++i ) {
          slots[count++] = more[i];
        }
        geometric::axis_boxf *box   = scratch.push_array<geometric::axis_boxf>( count );
        uint32               *items = scratch.push_array<uint32>( count );
        for( uint32 i = 0; i < count; ++i ) {
          box[i]   = s.items[slots[i]].box;
          items[i] = i;
        }
        make_node( s, node, items, count, box );
        name_items( s, node, slots );
        refit( s, t, node, true );
        climb( s, t, node );
        scratch.pop( scratch.pos() - mark );
        return count;
      }

      // Makes a whole tree anew, with more items, which are not in any (remake).
      inline void remake_tree(
        box_trees &s, uint32 tree, const uint32 *more, uint32 more_count, mem::arena_ref scratch
      ) {
        box_tree &t = s.tree[tree];
        for( uint32 i = 0; i < more_count; ++i ) {
          s.items[more[i]].tree = uint8( tree );
        }
        t.count += more_count;
        if( s.rebuilding == tree ) {
          s.rebuilding = no_tree;
        }
        if( t.count == 0 ) {
          return;
        }
        if( t.root == no_box ) {
          t.root          = empty_node( s );
          s.above[t.root] = no_box;
        }
        remake( s, t, t.root, more, more_count, scratch );
        t.added     = 0;
        t.made_area = t.area;
      }

      inline uint32 items_below( const box_trees &s, uint32 node ) {
        uint32 sum = 0;
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = s.nodes[node].child[j];
          if( c != no_box ) {
            sum += ( c & box_leaf ) != 0 ? 1 : items_below( s, c );
          }
        }
        return sum;
      }

      // How many nodes above each other `items` may take: more than a tree made at once has.
      inline fp64 most_depth( uint32 items ) { return 4 + std::log2( fp64( items + 1 ) ); }

      // Makes the part of the tree that has become too deep at the item anew: from the first node
      // above it with too few items for the nodes on the way down to it.
      inline void flatten( box_trees &s, box_tree &t, uint32 slot, mem::arena_ref scratch ) {
        uint32 node = s.items[slot].place >> 3, items = items_below( s, node );
        for( uint32 depth = 1;; ++depth ) {
          const uint32 place = s.above[node];
          if( depth > most_depth( items ) || place == no_box ) {
            remake( s, t, node, nullptr, 0, scratch );
            return;
          }
          const uint32 up = place >> 3;
          for( uint32 j = 0; j < 8; ++j ) {
            const uint32 c = s.nodes[up].child[j];
            if( c != no_box && c != node ) {
              items += ( c & box_leaf ) != 0 ? 1 : items_below( s, c );
            }
          }
          node = up;
        }
      }

      // Puts an item in a tree and keeps it shallow. Items put in one by one, in the order that
      // they lie in, would else make a tree with nearly as many nodes above each other as items.
      inline void insert_shallow( box_trees &s, uint32 tree, uint32 slot, mem::arena_ref scratch ) {
        box_tree &t = s.tree[tree];
        if( insert_box( s, tree, slot ) > most_depth( t.count ) ) {
          flatten( s, t, slot, scratch );
        }
      }

      constexpr uint32 group_items = 64, part_items = 4096;

      // Whether half of the tree came one by one, which leaves it worse than one made at once.
      inline bool is_patched( const box_tree &t ) { return t.added > t.count / 2 + 32; }

      // Whether the tree is made anew over several steps, so that none of them takes long.
      inline bool in_parts( const box_trees &s, const box_tree &t ) {
        return s.rebuild_steps > 1 && t.count > part_items / 4;
      }

      // Adds one item, and makes a small tree anew when half of it came like this; tend_trees does
      // for a large one.
      inline void add_box( box_trees &s, uint32 tree, uint32 slot, mem::arena_ref scratch ) {
        box_tree  &t      = s.tree[tree];
        const fp64 before = t.area;
        insert_shallow( s, tree, slot, scratch );
        t.made_area += t.area - before;
        ++t.added;
        if( is_patched( t ) && !in_parts( s, t ) ) {
          remake_tree( s, tree, nullptr, 0, scratch );
        }
      }

      // Takes an item out of its tree for good.
      inline void take_out_box( box_trees &s, uint32 slot ) {
        box_tree  &t      = s.tree[s.items[slot].tree];
        const fp64 before = t.area;
        remove_box( s, slot );
        const fp64 left = t.made_area - ( before - t.area );
        t.made_area     = left > 0 ? left : 0;
      }

      // ---- Rebuilding a tree in parts ----
      //
      // The top is made anew first, with groups of a few items (group_items) as its leaves, which
      // puts groups that lie close together below the same nodes. Then the parts below it are made
      // anew, some at a time. A part holds many groups, so an item can change group. The tree is
      // whole after each of them.

      // Each node's number of items, into `held`.
      inline uint32 count_items( const box_trees &s, uint32 node, uint32 *held ) {
        uint32 sum = 0;
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = s.nodes[node].child[j];
          if( c != no_box ) {
            sum += ( c & box_leaf ) != 0 ? 1 : count_items( s, c, held );
          }
        }
        held[node] = sum;
        return sum;
      }

      // The groups under a new top: nodes and items, with their boxes.
      struct box_groups {
        uint32               *child;
        geometric::axis_boxf *box;
        uint32                count;
      };

      inline void take_groups(
        box_trees &s, box_tree &t, uint32 node, const uint32 *held, box_groups &g
      ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = s.nodes[node].child[j];
          if( c == no_box ) {
            continue;
          }
          if( ( c & box_leaf ) != 0 || held[c] <= group_items ) {
            g.box[g.count]     = box_in( s, node << 3 | j );
            g.child[g.count++] = c;
          } else {
            take_groups( s, t, c, held, g );
            free_node( s, t, c );
          }
        }
      }

      inline geometric::axis_boxf hang_groups(
        box_trees &s, box_tree &t, uint32 node, const box_groups &g
      ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = s.nodes[node].child[j], place = node << 3 | j;
          if( c == no_box ) {
            set_box( s, place, geometric::empty_box() );
          } else if( ( c & box_leaf ) != 0 ) {
            set_box( s, place, g.box[c & ~box_leaf] );
            hang( s, place, g.child[c & ~box_leaf] );
          } else {
            set_box( s, place, hang_groups( s, t, c, g ) );
            hang( s, place, c );
          }
        }
        const geometric::axis_boxf all = node_box( s, node );
        set_area( s, t, node, all );
        s.made_area[node] = s.area[node];
        return all;
      }

      inline void list_parts( box_trees &s, uint32 node, const uint32 *held ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = s.nodes[node].child[j];
          if( c == no_box || ( c & box_leaf ) != 0 ) {
            continue;
          }
          if( held[c] <= part_items ) {
            s.parts[s.part_count++] = c;
          } else {
            list_parts( s, c, held );
          }
        }
      }

      // Makes the top anew and lists the parts. Scratch holds up to 36 bytes per item and
      // is given back.
      inline void begin_rebuild( box_trees &s, uint32 tree, mem::arena_ref scratch ) {
        const usize mark = scratch.pos();
        box_tree   &t    = s.tree[tree];
        uint32     *held = scratch.push_array<uint32>( s.node_count );
        s.rebuilding     = tree;
        s.part_count     = 0;
        s.next_part      = 0;
        if( count_items( s, t.root, held ) > group_items ) {
          box_groups g;
          g.child = scratch.push_array<uint32>( t.count );
          g.box   = scratch.push_array<geometric::axis_boxf>( t.count );
          g.count = 0;
          take_groups( s, t, t.root, held, g );
          uint32 *items = scratch.push_array<uint32>( g.count );
          for( uint32 i = 0; i < g.count; ++i ) {
            items[i] = i;
          }
          make_node( s, t.root, items, g.count, g.box );
          hang_groups( s, t, t.root, g );
          count_items( s, t.root, held );
        }
        list_parts( s, t.root, held );
        scratch.pop( scratch.pos() - mark );
      }

      inline uint32 root_above( const box_trees &s, uint32 node ) {
        while( s.above[node] != no_box ) {
          node = s.above[node] >> 3;
        }
        return node;
      }

      // Makes parts anew until `work` runs out, an item in a part of n taking log2 n of it. The
      // tree changes in the meantime: a listed node may be gone, and is then left out, or used anew
      // elsewhere in the tree, where remaking it does no harm.
      inline void go_on_rebuilding( box_trees &s, fp64 work, mem::arena_ref scratch ) {
        box_tree &t = s.tree[s.rebuilding];
        while( s.next_part < s.part_count && work > 0 ) {
          const uint32 n = s.parts[s.next_part++];
          if( s.area[n] < 0 || root_above( s, n ) != t.root ) {
            continue;
          }
          const uint32 count = remake( s, t, n, nullptr, 0, scratch );
          work -= count * std::log2( fp64( count + 2 ) );
        }
        if( s.next_part == s.part_count ) {
          s.rebuilding = no_tree;
          t.added      = 0;
          t.made_area  = t.area;
        }
      }

      // Rebuilds the trees whose boxes have grown too much, one at a time, a part per call.
      inline void tend_trees( box_trees &s, mem::arena_ref scratch ) {
        for( uint32 tree = 0; tree < 2 && s.rebuilding == no_tree; ++tree ) {
          const box_tree &t     = s.tree[tree];
          const bool      grown = t.area > s.rebuild_grown * t.made_area;
          if( t.count <= 8 || !( grown || is_patched( t ) ) ) {
            continue;
          }
          if( in_parts( s, t ) ) {
            begin_rebuild( s, tree, scratch );
            return;
          }
          remake_tree( s, tree, nullptr, 0, scratch );
        }
        if( s.rebuilding != no_tree ) {
          const fp64 count = s.tree[s.rebuilding].count + 1.0; // it may be empty by now
          const fp64 part  = count < part_items ? count : part_items;
          go_on_rebuilding( s, count * std::log2( part + 2 ) / s.rebuild_steps, scratch );
        }
      }

      // ---- Moving the origin ----

      // The boxes below a node, once those of the items are moved.
      inline void shift_node( box_trees &s, box_tree &t, uint32 node, const vec3 &by ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = s.nodes[node].child[j];
          if( c == no_box ) {
            continue;
          }
          if( ( c & box_leaf ) == 0 ) {
            shift_node( s, t, c, by );
            set_box( s, node << 3 | j, node_box( s, c ) );
          } else {
            set_box( s, node << 3 | j, s.items[c & ~box_leaf].box );
          }
        }
        set_area( s, t, node, node_box( s, node ) );
      }

      // The boxes in `count` slots, and those of the trees.
      inline void shift_trees( box_trees &s, uint32 count, const vec3 &by ) {
        for( uint32 i = 0; i < count; ++i ) {
          shift_box( s.items[i].box, by );
        }
        for( box_tree &t : s.tree ) {
          if( t.root != no_box ) {
            shift_node( s, t, t.root, by );
          }
        }
      }

      // ---- Searches ----

      // Slots found, the arena's last block, with room to grow.
      struct slot_list {
        uint32        *data;
        usize          count, room;
        mem::arena_ref arena;
      };
      inline slot_list no_slots( mem::arena_ref arena ) {
        void *place = arena.push_bytes( 0, alignof( uint32 ) );
        return slot_list{ static_cast<uint32 *>( place ), 0, 0, arena };
      }
      // Makes room for eight more.
      STYX_FORCE_INLINE void make_room( slot_list &l ) {
        if( l.room >= l.count + 8 ) {
          return;
        }
        const usize to = 2 * l.room + 64, had = l.room * sizeof( uint32 );
        if( !l.arena.resize_last( l.data, had, to * sizeof( uint32 ) ) ) {
          // no room to double: what is needed, or the full arena is reported
          l.arena.push_bytes( ( l.count + 8 - l.room ) * sizeof( uint32 ), alignof( uint32 ) );
          l.room = l.count + 8;
          return;
        }
        l.room = to;
      }

      // Adds the items below a node whose boxes meet b, in no order.
      inline void find_in_node(
        const box_trees &s, uint32 node, const geometric::axis_boxf &b, slot_list &out
      ) {
        uint32 stack[256], top = 0;
        stack[top++] = node;
        while( top > 0 ) {
          const box_node &n    = s.nodes[stack[--top]];
          uint32          bits = boxes_met( n, b );
          make_room( out );
          while( bits != 0 ) {
            const uint32 c = n.child[col::helpers::lowest_bit( bits )];
            bits &= bits - 1;
            if( ( c & box_leaf ) != 0 ) {
              out.data[out.count++] = c & ~box_leaf;
            } else if( top < 256 ) {
              stack[top++] = c;
            } else { // a very deep tree
              find_in_node( s, c, b, out );
              make_room( out );
            }
          }
        }
      }

      // Adds the items of one tree.
      inline void find_in_tree(
        const box_trees &s, uint32 tree, const geometric::axis_boxf &b, slot_list &out
      ) {
        if( s.tree[tree].root != no_box ) {
          find_in_node( s, s.tree[tree].root, b, out );
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
