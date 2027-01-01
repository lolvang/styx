#pragma once
#include <cmath>
#include <cstring>

#include "../../helpers/bits.inl"
#include "../../threads/jobs.h"

// Trees of boxes (namespace styx::geometric::helpers, not part of the API).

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
  namespace geometric {
    namespace helpers {
      // ---- Nodes ----

      inline void set_box( box_trees &s, uint32 place, const axis_boxf &b ) {
        box_node &n = s.nodes[place >> 3];
        for( uint32 k = 0; k < 3; ++k ) {
          n.lower[k][place & 7] = b.lower.a[k];
          n.upper[k][place & 7] = b.upper.a[k];
        }
      }

      inline axis_boxf box_in( const box_trees &s, uint32 place ) {
        const box_node &n = s.nodes[place >> 3];
        const uint32    j = place & 7;
        return axis_boxf{
          vec3f( n.lower[0][j], n.lower[1][j], n.lower[2][j] ),
          vec3f( n.upper[0][j], n.upper[1][j], n.upper[2][j] )
        };
      }

      // The box of all that a node holds.
      inline axis_boxf node_box( const box_trees &s, uint32 node ) {
        const box_node &n = s.nodes[node];
        fp32            low[3], high[3];
        for( uint32 k = 0; k < 3; ++k ) {
          fp32 lower = n.lower[k][0], upper = n.upper[k][0];
          for( uint32 j = 1; j < 8; ++j ) {
            lower = n.lower[k][j] < lower ? n.lower[k][j] : lower;
            upper = n.upper[k][j] > upper ? n.upper[k][j] : upper;
          }
          low[k]  = lower;
          high[k] = upper;
        }
        return axis_boxf{ vec3f( low[0], low[1], low[2] ), vec3f( high[0], high[1], high[2] ) };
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
          set_box( s, n << 3 | j, empty_box() );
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
      inline void set_area( box_trees &s, box_tree &t, uint32 node, const axis_boxf &b ) {
        const fp32 now = area_of( b );
        t.area += fp64( now ) - s.area[node];
        s.area[node] = now;
      }

      // The boxes above a node, after some in it changed, given its own (node_box).
      inline void climb( box_trees &s, box_tree &t, uint32 node, axis_boxf now ) {
        for( ;; ) {
          set_area( s, t, node, now );
          const uint32 place = s.above[node];
          if( place == no_box ) {
            return;
          }
          const axis_boxf old = box_in( s, place );
          if( std::memcmp( &now, &old, sizeof( axis_boxf ) ) == 0 ) {
            return;
          }
          set_box( s, place, now );
          node = place >> 3;
          now  = node_box( s, node );
        }
      }

      // ---- Items in and out ----

      // Puts an item in a tree by its box, below the nodes that grow the least. Returns how
      // many nodes lie above it.
      inline uint32 insert_box( box_trees &s, uint32 tree, uint32 slot ) {
        box_tree        &t = s.tree[tree];
        const axis_boxf &b = s.items[slot].box;
        s.items[slot].tree = uint8( tree );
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
            const axis_boxf c      = box_in( s, node << 3 | j );
            const fp32      growth = area_of( joined( c, b ) ) - area_of( c );
            if( best == 8 || growth < least ) {
              least = growth;
              best  = j;
            }
          }
          const bool inner = best < 8 && ( s.nodes[node].child[best] & box_leaf ) == 0;
          if( open < 8 && !( inner && least < area_of( b ) ) ) {
            hang( s, node << 3 | open, box_leaf | slot );
            set_box( s, node << 3 | open, b );
            const axis_boxf all  = node_box( s, node );
            const fp32      area = area_of( all );
            s.made_area[node]    = area > s.made_area[node] ? area : s.made_area[node];
            climb( s, t, node, all );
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
          const axis_boxf both = node_box( s, pair );
          s.made_area[pair]    = area_of( both );
          hang( s, place, pair );
          climb( s, t, pair, both );
          return depth + 1;
        }
      }

      inline void remove_box( box_trees &s, uint32 slot ) {
        box_tree    &t     = s.tree[s.items[slot].tree];
        const uint32 place = s.items[slot].place;
        uint32       node  = place >> 3;
        s.items[slot].tree = uint8( no_tree );
        --t.count;
        set_box( s, place, empty_box() );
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
        climb( s, t, node, node_box( s, node ) );
      }

      // ---- Making a tree of many at once ----

      // The area of the box round all of items[0 .. n).
      inline fp32 area_round( const uint32 *items, uint32 n, const axis_boxf *box ) {
        axis_boxf all = empty_box();
        for( uint32 i = 0; i < n; ++i ) {
          all = joined( all, box[items[i]] );
        }
        return area_of( all );
      }

      // Items split in two: how many are in the first part, and the area of the box round each.
      struct box_split {
        uint32 first;
        fp32   area[2];
      };

      // Splits items[0 .. n) in two where the parts' areas times their numbers are least, of 15
      // planes across each axis, or 7 for a few items, or in the middle where all lie in one point.
      inline box_split split_boxes( uint32 *items, uint32 n, const axis_boxf *box ) {
        constexpr uint32 most_bins = 16;
        const uint32     bins      = n <= 16 ? 8 : most_bins;
        axis_boxf        centres   = empty_box(); // of twice the centres
        for( uint32 i = 0; i < n; ++i ) {
          const axis_boxf &b = box[items[i]];
          const vec3f      c = b.lower + b.upper;
          centres.lower      = emin( c, centres.lower );
          centres.upper      = emax( c, centres.upper );
        }
        vec3f scale( 0, 0, 0 );
        for( uint32 k = 0; k < 3; ++k ) {
          const fp32 wide = centres.upper.a[k] - centres.lower.a[k];
          scale.a[k]      = wide > 1e-20f ? ( fp32( bins ) - 0.001f ) / wide : 0;
        }
        axis_boxf bin[3][most_bins];
        uint32    in[3][most_bins] = {};
        for( uint32 k = 0; k < 3; ++k ) {
          for( uint32 j = 0; j < bins; ++j ) {
            bin[k][j] = empty_box();
          }
        }
        for( uint32 i = 0; i < n; ++i ) {
          const axis_boxf &b  = box[items[i]];
          const vec3f      at = ( b.lower + b.upper - centres.lower ) * scale;
          for( uint32 k = 0; k < 3; ++k ) {
            const uint32 j = uint32( int32( at.a[k] ) );
            bin[k][j]      = joined( bin[k][j], b );
            ++in[k][j];
          }
        }
        box_split res  = {};
        fp64      best = 0;
        uint32    axis = 3, cut = 0;
        for( uint32 k = 0; k < 3; ++k ) {
          if( scale.a[k] == 0 ) {
            continue;
          }
          fp32      area_after[most_bins];
          fp64      after[most_bins];
          axis_boxf all   = empty_box();
          uint32    count = 0;
          for( uint32 j = bins - 1; j > 0; --j ) {
            all = joined( all, bin[k][j] );
            count += in[k][j];
            area_after[j] = area_of( all );
            after[j]      = fp64( area_after[j] ) * count;
          }
          all   = empty_box();
          count = 0;
          for( uint32 j = 0; j + 1 < bins; ++j ) {
            all = joined( all, bin[k][j] );
            count += in[k][j];
            const fp32 area = area_of( all );
            const fp64 cost = fp64( area ) * count + after[j + 1];
            if( count > 0 && count < n && ( axis == 3 || cost < best ) ) {
              best        = cost;
              axis        = k;
              cut         = j;
              res.area[0] = area;
              res.area[1] = area_after[j + 1];
            }
          }
        }
        if( axis == 3 ) {
          res.first   = n / 2;
          res.area[0] = area_round( items, res.first, box );
          res.area[1] = area_round( items + res.first, n - res.first, box );
          return res;
        }
        // without branches, which would go wrong half of the time
        const fp32 from = centres.lower.a[axis], by = scale.a[axis];
        for( uint32 i = 0; i < n; ++i ) {
          const axis_boxf &b = box[items[i]];
          const uint32     j = uint32( int32( ( b.lower.a[axis] + b.upper.a[axis] - from ) * by ) );
          const uint32     below = j <= cut ? 1 : 0;
          const uint32     swap  = ( items[i] ^ items[res.first] ) & ( 0u - below );
          items[i] ^= swap;
          items[res.first] ^= swap;
          res.first += below;
        }
        return res;
      }

      // Where the parts of a node's items begin, and the last one ends. There may be fewer than 8:
      // those after them are empty.
      struct node_parts {
        uint32 start[9];
      };

      // An item with more than this part of the area of the box round all items of a node is large
      // there, and at most so many of them get a place of their own.
      constexpr fp32   large_part = 0.1f;
      constexpr uint32 most_large = 4;

      // Puts the large ones of a node's items first, the largest before the others, and returns how
      // many they are. Else each would lie among small ones further down, whose nodes' boxes it
      // would stretch. It stops when the others fit in one node.
      inline uint32 large_first( uint32 *items, uint32 n, const axis_boxf *box ) {
        const fp32 limit = large_part * area_round( items, n, box );
        uint32     count = 0;
        while( count < most_large && n - count > 8 ) {
          uint32 which = count;
          fp32   most  = area_of( box[items[count]] );
          for( uint32 i = count + 1; i < n; ++i ) {
            const fp32 area = area_of( box[items[i]] );
            which           = area > most ? i : which;
            most            = area > most ? area : most;
          }
          if( !( most > limit ) ) {
            break;
          }
          const uint32 item = items[which];
          items[which]      = items[count];
          items[count++]    = item;
        }
        return count;
      }

      // Parts items[0 .. n), more than 8, for the 8 places of a node: first the large ones, then
      // the part with the largest box in two again and again, but none that fits in one node. That
      // leaves places empty at times, but makes fewer and fuller nodes.
      inline node_parts part_boxes( uint32 *items, uint32 n, const axis_boxf *box ) {
        node_parts   p       = { { 0, n, n, n, n, n, n, n, n } };
        fp32         area[8] = {};
        const uint32 large   = large_first( items, n, box );
        for( uint32 i = 1; i <= large; ++i ) {
          p.start[i] = i;
        }
        for( uint32 count = large + 1; count < 8; ++count ) {
          uint32 which = 8;
          for( uint32 i = 0; i < count; ++i ) {
            if( p.start[i + 1] - p.start[i] > 8 && ( which == 8 || area[i] > area[which] ) ) {
              which = i;
            }
          }
          if( which == 8 ) {
            break;
          }
          const uint32    start = p.start[which];
          const box_split split = split_boxes( items + start, p.start[which + 1] - start, box );
          for( uint32 i = count; i > which; --i ) {
            p.start[i + 1] = p.start[i];
            area[i]        = area[i - 1];
          }
          p.start[which + 1] = start + split.first;
          area[which]        = split.area[0];
          area[which + 1]    = split.area[1];
        }
        return p;
      }

      // Items that are few enough each have a place of the node.
      inline void place_items( uint32 *child, const uint32 *items, uint32 n ) {
        for( uint32 i = 0; i < 8; ++i ) {
          child[i] = i < n ? box_leaf | items[i] : no_box;
        }
      }

      // Makes the node hold items[0 .. n), two or more, with new nodes below it. An item i becomes
      // the child box_leaf | i. Sets children only: no boxes, and no places.
      inline void make_node(
        box_trees &s, uint32 node, uint32 *items, uint32 n, const axis_boxf *box
      ) {
        if( n <= 8 ) {
          place_items( s.nodes[node].child, items, n );
          return;
        }
        const node_parts p = part_boxes( items, n, box );
        for( uint32 i = 0; i < 8; ++i ) {
          const uint32 many  = p.start[i + 1] - p.start[i];
          uint32       child = no_box;
          if( many == 1 ) {
            child = box_leaf | items[p.start[i]];
          } else if( many > 1 ) {
            child = take_node( s );
            make_node( s, child, items + p.start[i], many, box );
          }
          s.nodes[node].child[i] = child;
        }
      }

      // ---- The same on several threads ----
      //
      // The nodes are made apart from the tree's, as their children only, each with room of its own
      // that its number of items gives. Then they are numbered as make_node would have done, so the
      // tree is the same.

      struct loose_node {
        uint32 child[8];
      };

      // A node to make, for items[0 .. n). It and those below it are nodes[at .. at + n - 1) at
      // most.
      struct node_job {
        loose_node      *nodes;
        const axis_boxf *box;
        uint32          *items;
        uint32           n, at;
      };

      // The parts from .. to of a node.
      struct parts_job {
        const node_job   *of;
        const node_parts *parts;
        uint32            from, to;
      };

      // Parts of so few items aren't shared: some microseconds of work.
      constexpr uint32 least_shared_items = 64;

      inline void make_loose_parts( const parts_job &j, thr::worker &me );

      inline void make_loose_node( const node_job &j, thr::worker &me ) {
        if( j.n <= 8 ) {
          place_items( j.nodes[j.at].child, j.items, j.n );
          return;
        }
        const node_parts p = part_boxes( j.items, j.n, j.box );
        if( j.n > least_shared_items ) {
          make_loose_parts( parts_job{ &j, &p, 0, 8 }, me );
          return;
        }
        for( uint32 i = 0; i < 8; ++i ) {
          make_loose_parts( parts_job{ &j, &p, i, i + 1 }, me );
        }
      }

      inline void make_loose_parts( const parts_job &j, thr::worker &me ) {
        if( j.to - j.from > 1 ) {
          const uint32 middle = ( j.from + j.to ) / 2;
          thr::both(
            me, make_loose_parts, parts_job{ j.of, j.parts, j.from, middle },
            parts_job{ j.of, j.parts, middle, j.to }
          );
          return;
        }
        const node_job &of    = *j.of;
        const uint32    start = j.parts->start[j.from], many = j.parts->start[j.to] - start;
        uint32          child = no_box;
        if( many == 1 ) {
          child = box_leaf | of.items[start];
        } else if( many > 1 ) {
          child = of.at + 1 + start - j.from; // each part before it has a node less than items
          make_loose_node( node_job{ of.nodes, of.box, of.items + start, many, child }, me );
        }
        of.nodes[of.at].child[j.from] = child;
      }

      // Makes nodes of the tree of loose ones.
      inline void take_loose( box_trees &s, uint32 node, const loose_node *nodes, uint32 at ) {
        for( uint32 i = 0; i < 8; ++i ) {
          uint32 child = nodes[at].child[i];
          if( child != no_box && ( child & box_leaf ) == 0 ) {
            const uint32 taken = take_node( s );
            take_loose( s, taken, nodes, child );
            child = taken;
          }
          s.nodes[node].child[i] = child;
        }
      }

      // make_node on the caller's pool, when there is one and enough to do. Scratch then holds 32
      // bytes per item and is given back.
      inline void make_node_on(
        thr::worker *threads, box_trees &s, uint32 node, uint32 *items, uint32 n,
        const axis_boxf *box, mem::arena_ref scratch
      ) {
        if( threads == nullptr || threads->of->threads < 2 || n <= 2 * least_shared_items ) {
          make_node( s, node, items, n, box );
          return;
        }
        const usize mark  = scratch.pos();
        loose_node *nodes = scratch.push_array<loose_node>( n );
        make_loose_node( node_job{ nodes, box, items, n, 0 }, *threads );
        take_loose( s, node, nodes, 0 );
        scratch.pop( scratch.pos() - mark );
      }

      // The boxes in a node and all below it, from the items' up. When the nodes are `fresh` from
      // make_node, the items' own too, the places, and the areas to grow from.
      inline axis_boxf refit( box_trees &s, box_tree &t, uint32 node, bool fresh ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = s.nodes[node].child[j], place = node << 3 | j;
          if( c != no_box && ( c & box_leaf ) == 0 ) {
            set_box( s, place, refit( s, t, c, fresh ) );
          } else if( fresh ) {
            set_box( s, place, c == no_box ? empty_box() : s.items[c & ~box_leaf].box );
          }
          if( fresh ) {
            hang( s, place, c );
          }
        }
        const axis_boxf all = node_box( s, node );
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
      // how many items it then holds. Scratch holds 32 bytes for each in the tree, 64 with threads,
      // and is given back.
      inline uint32 remake(
        box_trees &s, box_tree &t, uint32 node, const uint32 *more, uint32 more_count,
        mem::arena_ref scratch, thr::worker *threads
      ) {
        const usize mark  = scratch.pos();
        uint32     *slots = scratch.push_array<uint32>( t.count );
        uint32      count = empty_out( s, t, node, slots, 0 );
        for( uint32 i = 0; i < more_count; ++i ) {
          slots[count++] = more[i];
        }
        axis_boxf *box   = scratch.push_array<axis_boxf>( count );
        uint32    *items = scratch.push_array<uint32>( count );
        for( uint32 i = 0; i < count; ++i ) {
          box[i]   = s.items[slots[i]].box;
          items[i] = i;
        }
        make_node_on( threads, s, node, items, count, box, scratch );
        name_items( s, node, slots );
        climb( s, t, node, refit( s, t, node, true ) );
        scratch.pop( scratch.pos() - mark );
        return count;
      }

      // Makes a whole tree anew, with more items, which are not in any (remake).
      inline void remake_tree(
        box_trees &s, uint32 tree, const uint32 *more, uint32 more_count, mem::arena_ref scratch,
        thr::worker *threads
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
        remake( s, t, t.root, more, more_count, scratch, threads );
        t.added     = 0;
        t.moves     = 0;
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
            remake( s, t, node, nullptr, 0, scratch, nullptr );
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

      // So many new boxes for each item on average, and the tree is made anew.
      constexpr uint32 most_moves = 8;

      // Whether the items have moved so much that where they lie in the tree says little of where
      // they are. The boxes needn't have grown: where all items draw together they shrink, but not
      // as much as those of a new tree. Making it costs little beside the searches after so many
      // moves, and items that lie still never cause it.
      inline bool is_worn( const box_tree &t ) { return t.moves / most_moves > t.count; }

      // Whether the tree is made anew over several steps, so that none of them takes long.
      inline bool in_parts( const box_trees &s, const box_tree &t ) {
        return s.rebuild_steps > 1 && t.count > part_items / 4;
      }

      // Adds an item, and makes a small tree anew when half of it came like this; tend_trees does
      // for a large one.
      inline void add_one( box_trees &s, uint32 tree, uint32 slot, mem::arena_ref scratch ) {
        box_tree  &t      = s.tree[tree];
        const fp64 before = t.area;
        insert_shallow( s, tree, slot, scratch );
        t.made_area += t.area - before;
        ++t.added;
        if( is_patched( t ) && !in_parts( s, t ) ) {
          remake_tree( s, tree, nullptr, 0, scratch, nullptr );
        }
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
        uint32    *child;
        axis_boxf *box;
        uint32     count;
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

      inline axis_boxf hang_groups( box_trees &s, box_tree &t, uint32 node, const box_groups &g ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = s.nodes[node].child[j], place = node << 3 | j;
          if( c == no_box ) {
            set_box( s, place, empty_box() );
          } else if( ( c & box_leaf ) != 0 ) {
            set_box( s, place, g.box[c & ~box_leaf] );
            hang( s, place, g.child[c & ~box_leaf] );
          } else {
            set_box( s, place, hang_groups( s, t, c, g ) );
            hang( s, place, c );
          }
        }
        const axis_boxf all = node_box( s, node );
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

      // Makes the top anew and lists the parts. Scratch holds up to 36 bytes per item, 68
      // with threads, and is given back.
      inline void begin_rebuild(
        box_trees &s, uint32 tree, mem::arena_ref scratch, thr::worker *threads
      ) {
        const usize mark = scratch.pos();
        box_tree   &t    = s.tree[tree];
        uint32     *held = scratch.push_array<uint32>( s.node_count );
        s.rebuilding     = tree;
        s.part_count     = 0;
        s.next_part      = 0;
        if( count_items( s, t.root, held ) > group_items ) {
          box_groups g;
          g.child = scratch.push_array<uint32>( t.count );
          g.box   = scratch.push_array<axis_boxf>( t.count );
          g.count = 0;
          take_groups( s, t, t.root, held, g );
          uint32 *items = scratch.push_array<uint32>( g.count );
          for( uint32 i = 0; i < g.count; ++i ) {
            items[i] = i;
          }
          make_node_on( threads, s, t.root, items, g.count, g.box, scratch );
          hang_groups( s, t, t.root, g );
          // the new top may have more nodes than the old one had
          scratch.pop( scratch.pos() - mark );
          held = scratch.push_array<uint32>( s.node_count );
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
      inline void go_on_rebuilding(
        box_trees &s, fp64 work, mem::arena_ref scratch, thr::worker *threads
      ) {
        box_tree &t = s.tree[s.rebuilding];
        while( s.next_part < s.part_count && work > 0 ) {
          const uint32 n = s.parts[s.next_part++];
          if( s.area[n] < 0 || root_above( s, n ) != t.root ) {
            continue;
          }
          const uint32 count = remake( s, t, n, nullptr, 0, scratch, threads );
          work -= count * std::log2( fp64( count + 2 ) );
        }
        if( s.next_part == s.part_count ) {
          s.rebuilding = no_tree;
          t.added      = 0;
          t.moves      = 0;
          t.made_area  = t.area;
        }
      }

      // ---- Moving the origin ----

      // The boxes below a node, once those of the items are moved. Returns the node's own.
      inline axis_boxf shift_node( box_trees &s, box_tree &t, uint32 node ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = s.nodes[node].child[j];
          if( c == no_box ) {
            continue;
          }
          if( ( c & box_leaf ) == 0 ) {
            set_box( s, node << 3 | j, shift_node( s, t, c ) );
          } else {
            set_box( s, node << 3 | j, s.items[c & ~box_leaf].box );
          }
        }
        const axis_boxf all = node_box( s, node );
        set_area( s, t, node, all );
        return all;
      }

      // ---- Searches ----

      // Adds the items below a node whose boxes meet b, in no order.
      inline void find_in_node(
        const box_trees &s, uint32 node, const axis_boxf &b, slot_list &out
      ) {
        uint32 stack[256], top = 0;
        stack[top++] = node;
        while( top > 0 ) {
          const box_node &n    = s.nodes[stack[--top]];
          uint32          bits = boxes_met( n, b );
          make_room( out );
          while( bits != 0 ) {
            const uint32 c = n.child[styx::helpers::lowest_bit( bits )];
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

      // The times when a box is entered and left are rounded a few times on the way. They are made
      // so much earlier and later, which is more, so that no box is missed.
      constexpr fp64 path_slack = 1.0 / ( 1 << 20 );

      inline box_path path_of( const axis_box &b, const vec3 &move ) {
        box_path p;
        p.from = rounded_out( b );
        p.over = rounded_out( swept( b, move ) );
        for( uint32 k = 0; k < 3; ++k ) {
          // along an axis that it hardly moves on, what it passes over says enough
          p.goes[k]        = std::fabs( move.a[k] ) > 1e-30;
          const fp64 scale = p.goes[k] ? 1 / move.a[k] : 0;
          p.to_enter[k]    = fp32( scale * ( 1 - path_slack ) );
          p.to_leave[k]    = fp32( scale * ( 1 + path_slack ) );
        }
        return p;
      }

      // Adds those of a node's children that are met in time, the first to be met last.
      inline void add_children( const box_node &n, box_search &q, fp32 until ) {
        alignas( 32 ) fp32 time[8];
        const uint32       from = q.count;
        for( uint32 bits = boxes_passed( n, q.path, until, time ); bits != 0; bits &= bits - 1 ) {
          const uint32 j = styx::helpers::lowest_bit( bits );
          uint32       i = q.count++;
          for( ; i > from && q.time[i - 1] < time[j]; --i ) {
            q.time[i]  = q.time[i - 1];
            q.child[i] = q.child[i - 1];
          }
          q.time[i]  = time[j];
          q.child[i] = n.child[j];
        }
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
