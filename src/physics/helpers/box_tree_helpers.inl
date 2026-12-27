#pragma once
#include <cmath>
#include <cstring>

// The broad phase's trees of boxes (namespace styx::physics::helpers, not part of the API).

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
      // ---- Boxes in floats ----

      // Larger than any box: what an empty place has, so that it meets nothing and adds nothing.
      constexpr fp32 beyond = 1e30f;

      inline axis_boxf empty_box() {
        return axis_boxf{ { beyond, beyond, beyond }, { -beyond, -beyond, -beyond } };
      }

      // To floats, outwards. Anything further out than this is moved in to it, which keeps the
      // order of any two numbers, so boxes that met still do; and no area is more than a float
      // holds.
      constexpr fp64 furthest_box = 1e18;

      // One or two floats below x. Not std::nextafter, which is a call and ten times as slow.
      inline fp32 stepped_down( fp32 x ) { return x - ( std::fabs( x ) * 1.2e-7f + 1e-37f ); }

      inline fp32 rounded_down( fp64 x ) {
        const fp64 in = x < -furthest_box ? -furthest_box : x > furthest_box ? furthest_box : x;
        const fp32 r  = fp32( in );
        return fp64( r ) > in ? stepped_down( r ) : r;
      }
      inline fp32 rounded_up( fp64 x ) { return -rounded_down( -x ); }

      // A box with a coordinate that isn't a number meets nothing, so where it lies is no matter.
      inline axis_boxf rounded_out( const axis_box &b ) {
        axis_boxf r = { { 0, 0, 0 }, { 0, 0, 0 } };
        for( uint32 k = 0; k < 3; ++k ) {
          if( !( b.lower[k] <= b.upper[k] ) ) {
            return axis_boxf{ { 0, 0, 0 }, { 0, 0, 0 } };
          }
          r.lower[k] = rounded_down( b.lower[k] );
          r.upper[k] = rounded_up( b.upper[k] );
        }
        return r;
      }

      inline axis_boxf joined( const axis_boxf &a, const axis_boxf &b ) {
        axis_boxf r;
        for( uint32 k = 0; k < 3; ++k ) {
          r.lower[k] = a.lower[k] < b.lower[k] ? a.lower[k] : b.lower[k];
          r.upper[k] = a.upper[k] > b.upper[k] ? a.upper[k] : b.upper[k];
        }
        return r;
      }

      // Whether a holds b, and so also b rounded outwards. Never when b has a coordinate that isn't
      // a number.
      inline bool holds( const axis_boxf &a, const axis_box &b ) {
        bool in = true;
        for( uint32 k = 0; k < 3; ++k ) {
          in = in & ( fp64( a.lower[k] ) <= b.lower[k] ) & ( b.upper[k] <= fp64( a.upper[k] ) );
        }
        return in;
      }

      // Half the surface.
      inline fp32 area_of( const axis_boxf &b ) {
        const fp32 x = b.upper[0] - b.lower[0], y = b.upper[1] - b.lower[1];
        const fp32 z = b.upper[2] - b.lower[2];
        return x < 0 ? 0 : x * y + y * z + z * x;
      }

      // ---- Nodes ----

      inline void set_box( broad_phase &p, uint32 place, const axis_boxf &b ) {
        box_node &n = p.nodes[place >> 3];
        for( uint32 k = 0; k < 3; ++k ) {
          n.lower[k][place & 7] = b.lower[k];
          n.upper[k][place & 7] = b.upper[k];
        }
      }

      inline axis_boxf box_in( const broad_phase &p, uint32 place ) {
        const box_node &n = p.nodes[place >> 3];
        axis_boxf       b;
        for( uint32 k = 0; k < 3; ++k ) {
          b.lower[k] = n.lower[k][place & 7];
          b.upper[k] = n.upper[k][place & 7];
        }
        return b;
      }

      // The box of all that a node holds.
      inline axis_boxf node_box( const broad_phase &p, uint32 node ) {
        const box_node &n = p.nodes[node];
        axis_boxf       b;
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

      // Puts a node or a body in a place, which it then knows.
      inline void hang( broad_phase &p, uint32 place, uint32 child ) {
        p.nodes[place >> 3].child[place & 7] = child;
        if( child == no_box ) {
          return;
        }
        if( ( child & box_leaf ) != 0 ) {
          p.bodies[child & ~box_leaf].place = place;
        } else {
          p.above[child] = place;
        }
      }

      // A node for the caller to fill.
      inline uint32 take_node( broad_phase &p ) {
        uint32 n = p.spare_node;
        if( n != no_box ) {
          p.spare_node = p.above[n];
        } else {
          n = p.node_count++;
        }
        p.area[n]      = 0;
        p.made_area[n] = 0;
        return n;
      }

      inline uint32 empty_node( broad_phase &p ) {
        const uint32 n = take_node( p );
        for( uint32 j = 0; j < 8; ++j ) {
          p.nodes[n].child[j] = no_box;
          set_box( p, n << 3 | j, empty_box() );
        }
        return n;
      }

      inline void free_node( broad_phase &p, box_tree &t, uint32 n ) {
        t.area -= p.area[n];
        p.area[n]    = -1;
        p.above[n]   = p.spare_node;
        p.spare_node = n;
      }

      // Brings a node's area up to date, given its box.
      inline void set_area( broad_phase &p, box_tree &t, uint32 node, const axis_boxf &b ) {
        const fp32 now = area_of( b );
        t.area += fp64( now ) - p.area[node];
        p.area[node] = now;
      }

      // The boxes above a node, after some in it changed.
      inline void climb( broad_phase &p, box_tree &t, uint32 node ) {
        for( ;; ) {
          const axis_boxf now = node_box( p, node );
          set_area( p, t, node, now );
          const uint32 place = p.above[node];
          if( place == no_box ) {
            return;
          }
          const axis_boxf old = box_in( p, place );
          if( std::memcmp( &now, &old, sizeof( axis_boxf ) ) == 0 ) {
            return;
          }
          set_box( p, place, now );
          node = place >> 3;
        }
      }

      // ---- Bodies in and out ----

      // Puts a body in a tree by its larger box, below the nodes that grow the least. Returns how
      // many nodes lie above it.
      inline uint32 insert_box( broad_phase &p, uint32 tree, uint32 slot ) {
        box_tree        &t  = p.trees[tree];
        const axis_boxf &b  = p.bodies[slot].larger;
        p.bodies[slot].tree = uint8( tree );
        ++t.count;
        if( t.root == no_box ) {
          t.root          = empty_node( p );
          p.above[t.root] = no_box;
        }
        uint32 node = t.root, depth = 1;
        for( ;; ++depth ) {
          uint32 best = 8, open = 8;
          fp32   least = 0;
          for( uint32 j = 0; j < 8; ++j ) {
            if( p.nodes[node].child[j] == no_box ) {
              open = j;
              continue;
            }
            const axis_boxf c      = box_in( p, node << 3 | j );
            const fp32      growth = area_of( joined( c, b ) ) - area_of( c );
            if( best == 8 || growth < least ) {
              least = growth;
              best  = j;
            }
          }
          const bool inner = best < 8 && ( p.nodes[node].child[best] & box_leaf ) == 0;
          if( open < 8 && !( inner && least < area_of( b ) ) ) {
            hang( p, node << 3 | open, box_leaf | slot );
            set_box( p, node << 3 | open, b );
            const fp32 now    = area_of( node_box( p, node ) );
            p.made_area[node] = now > p.made_area[node] ? now : p.made_area[node];
            climb( p, t, node );
            return depth;
          }
          if( inner ) {
            node = p.nodes[node].child[best];
            continue;
          }
          // full of bodies: the closest one and this share a node of their own
          const uint32 place = node << 3 | best, pair = empty_node( p );
          set_box( p, pair << 3, box_in( p, place ) );
          hang( p, pair << 3, p.nodes[node].child[best] );
          set_box( p, pair << 3 | 1, b );
          hang( p, pair << 3 | 1, box_leaf | slot );
          p.made_area[pair] = area_of( node_box( p, pair ) );
          hang( p, place, pair );
          climb( p, t, pair );
          return depth + 1;
        }
      }

      inline void remove_box( broad_phase &p, uint32 slot ) {
        box_tree    &t      = p.trees[p.bodies[slot].tree];
        const uint32 place  = p.bodies[slot].place;
        uint32       node   = place >> 3;
        p.bodies[slot].tree = 2;
        --t.count;
        set_box( p, place, empty_box() );
        p.nodes[node].child[place & 7] = no_box;
        uint32 left = 0, last = 0;
        for( uint32 j = 0; j < 8; ++j ) {
          if( p.nodes[node].child[j] != no_box ) {
            ++left;
            last = j;
          }
        }
        if( p.above[node] == no_box ) {
          if( left == 0 ) {
            free_node( p, t, node );
            t.root = no_box;
            return;
          }
        } else if( left == 1 ) { // what is left takes the node's place, so all have two or more
          const uint32 up = p.above[node];
          set_box( p, up, box_in( p, node << 3 | last ) );
          hang( p, up, p.nodes[node].child[last] );
          free_node( p, t, node );
          node = up >> 3;
        }
        climb( p, t, node );
      }

      // ---- Making a tree of many at once ----

      // Splits items[0 .. n) in two where the parts' areas times their numbers are least, of 15
      // planes across each axis, or in the middle where all lie in one point. Returns how many
      // are in the first part.
      inline uint32 split_boxes( uint32 *items, uint32 n, const axis_boxf *box ) {
        constexpr uint32 bins    = 16;
        axis_boxf        centres = empty_box(); // of twice the centres
        for( uint32 i = 0; i < n; ++i ) {
          const axis_boxf &b = box[items[i]];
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
          const fp32 scale = 15.999f / wide;
          axis_boxf  bin[bins];
          uint32     in[bins] = {};
          for( uint32 j = 0; j < bins; ++j ) {
            bin[j] = empty_box();
          }
          for( uint32 i = 0; i < n; ++i ) {
            const axis_boxf &b = box[items[i]];
            const uint32     j = uint32( ( b.lower[k] + b.upper[k] - centres.lower[k] ) * scale );
            bin[j]             = joined( bin[j], b );
            ++in[j];
          }
          fp64      after[bins];
          axis_boxf all   = empty_box();
          uint32    count = 0;
          for( uint32 j = bins - 1; j > 0; --j ) {
            all = joined( all, bin[j] );
            count += in[j];
            after[j] = fp64( area_of( all ) ) * count;
          }
          all   = empty_box();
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
          const axis_boxf &b = box[items[i]];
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
        broad_phase &p, uint32 node, uint32 *items, uint32 n, const axis_boxf *box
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
            child = take_node( p );
            make_node( p, child, items + start[i], many, box );
          }
          p.nodes[node].child[i] = child;
        }
      }

      // The boxes in a node and all below it, from the bodies' up. When the nodes are `fresh` from
      // make_node, the bodies' own too, the places, and the areas to grow from.
      inline axis_boxf refit( broad_phase &p, box_tree &t, uint32 node, bool fresh ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = p.nodes[node].child[j], place = node << 3 | j;
          if( c != no_box && ( c & box_leaf ) == 0 ) {
            set_box( p, place, refit( p, t, c, fresh ) );
          } else if( fresh ) {
            set_box( p, place, c == no_box ? empty_box() : p.bodies[c & ~box_leaf].larger );
          }
          if( fresh ) {
            hang( p, place, c );
          }
        }
        const axis_boxf all = node_box( p, node );
        set_area( p, t, node, all );
        if( fresh ) {
          p.made_area[node] = p.area[node];
        }
        return all;
      }

      // Lists the bodies below a node from `count` on, frees the nodes there, and returns how many
      // there are then.
      inline uint32 empty_out(
        broad_phase &p, box_tree &t, uint32 node, uint32 *slots, uint32 count
      ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = p.nodes[node].child[j];
          if( c == no_box ) {
            continue;
          }
          if( ( c & box_leaf ) != 0 ) {
            slots[count++] = c & ~box_leaf;
          } else {
            count = empty_out( p, t, c, slots, count );
            free_node( p, t, c );
          }
        }
        return count;
      }

      // Gives the leaves of make_node's nodes, items of a list, the slots that the list has there.
      inline void name_bodies( broad_phase &p, uint32 node, const uint32 *slots ) {
        for( uint32 j = 0; j < 8; ++j ) {
          uint32 &c = p.nodes[node].child[j];
          if( c == no_box ) {
            continue;
          }
          if( ( c & box_leaf ) != 0 ) {
            c = box_leaf | slots[c & ~box_leaf];
          } else {
            name_bodies( p, c, slots );
          }
        }
      }

      // Makes all below a node anew, with more bodies in it, which the tree already counts. Returns
      // how many bodies it then holds. Scratch holds 32 bytes for each in the tree and is given
      // back.
      inline uint32 remake(
        broad_phase &p, box_tree &t, uint32 node, const uint32 *more, uint32 more_count,
        mem::arena_ref scratch
      ) {
        const usize mark  = scratch.pos();
        uint32     *slots = scratch.push_array<uint32>( t.count );
        uint32      count = empty_out( p, t, node, slots, 0 );
        for( uint32 i = 0; i < more_count; ++i ) {
          slots[count++] = more[i];
        }
        axis_boxf *box   = scratch.push_array<axis_boxf>( count );
        uint32    *items = scratch.push_array<uint32>( count );
        for( uint32 i = 0; i < count; ++i ) {
          box[i]   = p.bodies[slots[i]].larger;
          items[i] = i;
        }
        make_node( p, node, items, count, box );
        name_bodies( p, node, slots );
        refit( p, t, node, true );
        climb( p, t, node );
        scratch.pop( scratch.pos() - mark );
        return count;
      }

      // Makes a whole tree anew, with more bodies, which are not in any (remake).
      inline void remake_tree(
        broad_phase &p, uint32 tree, const uint32 *more, uint32 more_count, mem::arena_ref scratch
      ) {
        box_tree &t = p.trees[tree];
        for( uint32 i = 0; i < more_count; ++i ) {
          p.bodies[more[i]].tree = uint8( tree );
        }
        t.count += more_count;
        if( p.rebuilding == tree ) {
          p.rebuilding = 2;
        }
        if( t.count == 0 ) {
          return;
        }
        if( t.root == no_box ) {
          t.root          = empty_node( p );
          p.above[t.root] = no_box;
        }
        remake( p, t, t.root, more, more_count, scratch );
        t.added     = 0;
        t.made_area = t.area;
      }

      inline uint32 bodies_below( const broad_phase &p, uint32 node ) {
        uint32 sum = 0;
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = p.nodes[node].child[j];
          if( c != no_box ) {
            sum += ( c & box_leaf ) != 0 ? 1 : bodies_below( p, c );
          }
        }
        return sum;
      }

      // How many nodes above each other `bodies` may take: more than a tree made at once has.
      inline fp64 most_depth( uint32 bodies ) { return 4 + std::log2( fp64( bodies + 1 ) ); }

      // Makes the part of the tree that has become too deep at the body anew: from the first node
      // above it with too few bodies for the nodes on the way down to it.
      inline void flatten( broad_phase &p, box_tree &t, uint32 slot, mem::arena_ref scratch ) {
        uint32 node = p.bodies[slot].place >> 3, bodies = bodies_below( p, node );
        for( uint32 depth = 1;; ++depth ) {
          const uint32 place = p.above[node];
          if( depth > most_depth( bodies ) || place == no_box ) {
            remake( p, t, node, nullptr, 0, scratch );
            return;
          }
          const uint32 up = place >> 3;
          for( uint32 j = 0; j < 8; ++j ) {
            const uint32 c = p.nodes[up].child[j];
            if( c != no_box && c != node ) {
              bodies += ( c & box_leaf ) != 0 ? 1 : bodies_below( p, c );
            }
          }
          node = up;
        }
      }

      // Puts a body in a tree and keeps it shallow. Bodies put in one by one, in the order that
      // they lie in, would else make a tree with nearly as many nodes above each other as bodies.
      inline void insert_shallow(
        broad_phase &p, uint32 tree, uint32 slot, mem::arena_ref scratch
      ) {
        box_tree &t = p.trees[tree];
        if( insert_box( p, tree, slot ) > most_depth( t.count ) ) {
          flatten( p, t, slot, scratch );
        }
      }

      constexpr uint32 group_bodies = 64, part_bodies = 4096;

      // Whether half of the tree came one by one, which leaves it worse than one made at once.
      inline bool is_patched( const box_tree &t ) { return t.added > t.count / 2 + 32; }

      // Whether the tree is made anew over several steps, so that none of them takes long.
      inline bool in_parts( const broad_phase &p, const box_tree &t ) {
        return p.options.rebuild_steps > 1 && t.count > part_bodies / 4;
      }

      // Adds one body, and makes a small tree anew when half of it came like this; tend_trees does
      // for a large one.
      inline void add_box( broad_phase &p, uint32 tree, uint32 slot, mem::arena_ref scratch ) {
        box_tree  &t      = p.trees[tree];
        const fp64 before = t.area;
        insert_shallow( p, tree, slot, scratch );
        t.made_area += t.area - before;
        ++t.added;
        if( is_patched( t ) && !in_parts( p, t ) ) {
          remake_tree( p, tree, nullptr, 0, scratch );
        }
      }

      // Takes a body out of its tree for good.
      inline void take_out_box( broad_phase &p, uint32 slot ) {
        box_tree  &t      = p.trees[p.bodies[slot].tree];
        const fp64 before = t.area;
        remove_box( p, slot );
        const fp64 left = t.made_area - ( before - t.area );
        t.made_area     = left > 0 ? left : 0;
      }

      // ---- Rebuilding a tree in parts ----
      //
      // The top is made anew first, with groups of a few bodies (group_bodies) as its leaves, which
      // puts groups that lie close together below the same nodes. Then the parts below it are made
      // anew, some at a time. A part holds many groups, so a body can change group. The tree is
      // whole after each of them.

      // Each node's number of bodies, into `held`.
      inline uint32 count_bodies( const broad_phase &p, uint32 node, uint32 *held ) {
        uint32 sum = 0;
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = p.nodes[node].child[j];
          if( c != no_box ) {
            sum += ( c & box_leaf ) != 0 ? 1 : count_bodies( p, c, held );
          }
        }
        held[node] = sum;
        return sum;
      }

      // The groups under a new top: nodes and bodies, with their boxes.
      struct box_groups {
        uint32    *child;
        axis_boxf *box;
        uint32     count;
      };

      inline void take_groups(
        broad_phase &p, box_tree &t, uint32 node, const uint32 *held, box_groups &g
      ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = p.nodes[node].child[j];
          if( c == no_box ) {
            continue;
          }
          if( ( c & box_leaf ) != 0 || held[c] <= group_bodies ) {
            g.box[g.count]     = box_in( p, node << 3 | j );
            g.child[g.count++] = c;
          } else {
            take_groups( p, t, c, held, g );
            free_node( p, t, c );
          }
        }
      }

      inline axis_boxf hang_groups(
        broad_phase &p, box_tree &t, uint32 node, const box_groups &g
      ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = p.nodes[node].child[j], place = node << 3 | j;
          if( c == no_box ) {
            set_box( p, place, empty_box() );
          } else if( ( c & box_leaf ) != 0 ) {
            set_box( p, place, g.box[c & ~box_leaf] );
            hang( p, place, g.child[c & ~box_leaf] );
          } else {
            set_box( p, place, hang_groups( p, t, c, g ) );
            hang( p, place, c );
          }
        }
        const axis_boxf all = node_box( p, node );
        set_area( p, t, node, all );
        p.made_area[node] = p.area[node];
        return all;
      }

      inline void list_parts( broad_phase &p, uint32 node, const uint32 *held ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = p.nodes[node].child[j];
          if( c == no_box || ( c & box_leaf ) != 0 ) {
            continue;
          }
          if( held[c] <= part_bodies ) {
            p.parts[p.part_count++] = c;
          } else {
            list_parts( p, c, held );
          }
        }
      }

      // Makes the top anew and lists the parts. Scratch holds up to 36 bytes per body and
      // is given back.
      inline void begin_rebuild( broad_phase &p, uint32 tree, mem::arena_ref scratch ) {
        const usize mark = scratch.pos();
        box_tree   &t    = p.trees[tree];
        uint32     *held = scratch.push_array<uint32>( p.node_count );
        p.rebuilding     = tree;
        p.part_count     = 0;
        p.next_part      = 0;
        if( count_bodies( p, t.root, held ) > group_bodies ) {
          box_groups g;
          g.child = scratch.push_array<uint32>( t.count );
          g.box   = scratch.push_array<axis_boxf>( t.count );
          g.count = 0;
          take_groups( p, t, t.root, held, g );
          uint32 *items = scratch.push_array<uint32>( g.count );
          for( uint32 i = 0; i < g.count; ++i ) {
            items[i] = i;
          }
          make_node( p, t.root, items, g.count, g.box );
          hang_groups( p, t, t.root, g );
          count_bodies( p, t.root, held );
        }
        list_parts( p, t.root, held );
        scratch.pop( scratch.pos() - mark );
      }

      inline uint32 root_above( const broad_phase &p, uint32 node ) {
        while( p.above[node] != no_box ) {
          node = p.above[node] >> 3;
        }
        return node;
      }

      // Makes parts anew until `work` runs out, a body in a part of n taking log2 n of it. The tree
      // changes in the meantime: a listed node may be gone, and is then left out, or used anew
      // elsewhere in the tree, where remaking it does no harm.
      inline void go_on_rebuilding( broad_phase &p, fp64 work, mem::arena_ref scratch ) {
        box_tree &t = p.trees[p.rebuilding];
        while( p.next_part < p.part_count && work > 0 ) {
          const uint32 n = p.parts[p.next_part++];
          if( p.area[n] < 0 || root_above( p, n ) != t.root ) {
            continue;
          }
          const uint32 count = remake( p, t, n, nullptr, 0, scratch );
          work -= count * std::log2( fp64( count + 2 ) );
        }
        if( p.next_part == p.part_count ) {
          p.rebuilding = 2;
          t.added      = 0;
          t.made_area  = t.area;
        }
      }

      // Rebuilds the trees whose boxes have grown too much, one at a time, a part per call.
      inline void tend_trees( broad_phase &p, mem::arena_ref scratch ) {
        for( uint32 tree = 0; tree < 2 && p.rebuilding == 2; ++tree ) {
          const box_tree &t     = p.trees[tree];
          const bool      grown = t.area > p.options.rebuild_grown * t.made_area;
          if( t.count <= 8 || !( grown || is_patched( t ) ) ) {
            continue;
          }
          if( in_parts( p, t ) ) {
            begin_rebuild( p, tree, scratch );
            return;
          }
          remake_tree( p, tree, nullptr, 0, scratch );
        }
        if( p.rebuilding != 2 ) {
          const fp64 count = p.trees[p.rebuilding].count + 1.0; // it may be empty by now
          const fp64 part  = count < part_bodies ? count : part_bodies;
          go_on_rebuilding( p, count * std::log2( part + 2 ) / p.options.rebuild_steps, scratch );
        }
      }

      // ---- Moving the origin ----

      inline void shift_box( axis_box &b, const vec3 &by ) {
        const fp64 d[3] = { by.x, by.y, by.z };
        for( uint32 k = 0; k < 3; ++k ) {
          b.lower[k] += d[k];
          b.upper[k] += d[k];
        }
      }

      // Outwards.
      inline void shift_box( axis_boxf &b, const vec3 &by ) {
        const fp64 d[3] = { by.x, by.y, by.z };
        for( uint32 k = 0; k < 3; ++k ) {
          b.lower[k] = rounded_down( b.lower[k] + d[k] );
          b.upper[k] = rounded_up( b.upper[k] + d[k] );
        }
      }

      // The boxes below a node, once those of the bodies are moved.
      inline void shift_node( broad_phase &p, box_tree &t, uint32 node, const vec3 &by ) {
        for( uint32 j = 0; j < 8; ++j ) {
          const uint32 c = p.nodes[node].child[j];
          if( c == no_box ) {
            continue;
          }
          if( ( c & box_leaf ) == 0 ) {
            shift_node( p, t, c, by );
            set_box( p, node << 3 | j, node_box( p, c ) );
          } else {
            set_box( p, node << 3 | j, p.bodies[c & ~box_leaf].larger );
          }
        }
        set_area( p, t, node, node_box( p, node ) );
      }

      // All boxes of the bodies in `count` slots, and of the trees.
      inline void shift_boxes( broad_phase &p, uint32 count, const vec3 &by ) {
        for( uint32 i = 0; i < count; ++i ) {
          p.bodies[i].position += by;
          shift_box( p.exact[i], by );
          shift_box( p.bodies[i].larger, by );
        }
        for( box_tree &t : p.trees ) {
          if( t.root != no_box ) {
            shift_node( p, t, t.root, by );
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
        void *place = arena.push_bytes( 0, alignof( body_pair ) );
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

      // Adds the bodies below a node whose larger boxes meet b, in no order.
      inline void find_in_node(
        const broad_phase &p, uint32 node, const axis_boxf &b, slot_list &out
      ) {
        uint32 stack[256], top = 0;
        stack[top++] = node;
        while( top > 0 ) {
          const box_node &n    = p.nodes[stack[--top]];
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
              find_in_node( p, c, b, out );
              make_room( out );
            }
          }
        }
      }

      // Adds the bodies of one tree.
      inline void find_in_tree(
        const broad_phase &p, uint32 tree, const axis_boxf &b, slot_list &out
      ) {
        if( p.trees[tree].root != no_box ) {
          find_in_node( p, p.trees[tree].root, b, out );
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
