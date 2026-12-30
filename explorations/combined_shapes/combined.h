// Combined shapes: several convex parts that move as one, and ways of finding which parts of two
// of them may touch.
//
// A shape's core is centred on its own centre of mass, and its pose says where that is. A combined
// shape keeps the rule at both levels. Each part is a shape, whose pose is in the combined shape's
// own frame instead of in the world, and the frame's origin is the centre of mass of all the parts
// together. So the pose of a combined shape means what the pose of a convex one does.
#pragma once

#include "../../src/styx.h"

#include <algorithm>
#include <cmath>

namespace combined {
  using namespace styx;
  using namespace styx::geometric;
  namespace gh = styx::geometric::helpers;

  struct pose {
    vec3 position;
    quat rotation;
  };

  inline shape placed( const pose &p, const shape &s ) {
    return shape{ p.position + rotate( s.position, p.rotation ), p.rotation * s.rotation, s.core };
  }
  // Where b is, as seen from a.
  inline pose seen_from( const pose &a, const pose &b ) {
    const quat back = conj( a.rotation );
    return pose{ rotate( b.position - a.position, back ), back * b.rotation };
  }

  // Eight parts' bounding balls, about their centres of mass.
  struct ball_row {
    alignas( 32 ) fp32 x[8], y[8], z[8], r[8];
  };

  // The parts, with everything that the searches below go by. A real one would keep one of them.
  struct combined_shape {
    const shape    *parts;
    const axis_box *boxes; // per part, in the frame
    uint32          count;
    const box_node *list; // the parts' boxes in order, eight a row
    uint32          rows;
    const ball_row *balls; // the same rows
    const box_node *tree;  // depth first, the root first; a leaf's child is box_leaf | part
    uint32          nodes;
    axis_box        box; // of them all
    fp64            bound;
  };

  inline void put_box( box_node &n, uint32 j, const axis_boxf &b, uint32 child ) {
    for( uint32 k = 0; k < 3; ++k ) {
      n.lower[k][j] = b.lower.a[k];
      n.upper[k][j] = b.upper.a[k];
    }
    n.child[j] = child;
  }

  inline box_node no_node() {
    box_node n;
    for( uint32 j = 0; j < 8; ++j ) {
      put_box( n, j, empty_box(), no_box );
    }
    return n;
  }

  // ---- The tree ----

  struct tree_build {
    const axis_box *boxes;
    uint32         *index;
    box_node       *nodes;
    uint32          count;
  };

  inline axis_box box_of_all( const axis_box *boxes, const uint32 *index, uint32 count ) {
    axis_box b = boxes[index[0]];
    for( uint32 i = 1; i < count; ++i ) {
      b = joined( b, boxes[index[i]] );
    }
    return b;
  }

  // Makes the node of index[from, from + count) and all below it. The parts are split in two at
  // the middle of the longest side until there are eight groups, in eights, or all fit in one node
  // each.
  inline uint32 make_node( tree_build &t, uint32 from, uint32 count ) {
    const uint32 at = t.count++;
    t.nodes[at]     = no_node();
    if( count <= 8 ) {
      for( uint32 j = 0; j < count; ++j ) {
        const uint32 part = t.index[from + j];
        put_box( t.nodes[at], j, rounded_out( t.boxes[part] ), box_leaf | part );
      }
      return at;
    }
    uint32 first[8] = { from }, many[8] = { count }, groups = 1;
    while( groups < 8 ) {
      uint32 most = 0;
      for( uint32 g = 1; g < groups; ++g ) {
        most = many[g] > many[most] ? g : most;
      }
      if( many[most] <= 8 ) {
        break;
      }
      uint32         *index = t.index + first[most];
      const axis_box  b     = box_of_all( t.boxes, index, many[most] );
      const vec3      size  = b.upper - b.lower;
      const uint32    axis  = size.x >= size.y && size.x >= size.z ? 0 : size.y >= size.z ? 1 : 2;
      const uint32    below = ( many[most] / 2 + 7 ) / 8 * 8; // full nodes, less than all of them
      const axis_box *boxes = t.boxes;
      std::nth_element( index, index + below, index + many[most], [=]( uint32 a, uint32 c ) {
        const fp64 ma = boxes[a].lower.a[axis] + boxes[a].upper.a[axis];
        const fp64 mc = boxes[c].lower.a[axis] + boxes[c].upper.a[axis];
        return ma < mc || ( ma == mc && a < c );
      } );
      first[groups] = first[most] + below;
      many[groups]  = many[most] - below;
      many[most]    = below;
      ++groups;
    }
    for( uint32 g = 0; g < groups; ++g ) {
      const axis_boxf b     = rounded_out( box_of_all( t.boxes, t.index + first[g], many[g] ) );
      const uint32    child = make_node( t, first[g], many[g] );
      put_box( t.nodes[at], g, b, child );
    }
    return at;
  }

  // ---- Making one ----

  struct combined_mass {
    fp64 mass;
    vec3 centre;  // where the centre of mass is, in the frame that the parts were given in
    mat3 inertia; // about it
  };

  // The mass of parts of these densities, each by the parallel axis theorem.
  inline combined_mass mass_of(
    const shape *parts, const fp64 *densities, uint32 count, mem::arena_ref scratch
  ) {
    combined_mass    m    = { 0, vec3( 0, 0, 0 ), mat3( 0.0 ) };
    const usize      mark = scratch.pos();
    mass_properties *own  = scratch.push_array<mass_properties>( count );
    for( uint32 i = 0; i < count; ++i ) {
      own[i]          = shape_mass_estimate( parts[i].core, scratch );
      own[i].centre   = parts[i].position + rotate( own[i].centre, parts[i].rotation );
      const fp64 mass = own[i].volume * densities[i];
      m.mass += mass;
      m.centre += own[i].centre * mass;
    }
    m.centre = m.centre / m.mass;
    for( uint32 i = 0; i < count; ++i ) {
      const mat3 r    = mat3( parts[i].rotation );
      const vec3 d    = own[i].centre - m.centre;
      const fp64 mass = own[i].volume * densities[i], dd = dot( d, d );
      mat3       away( 0.0 );
      for( uint32 row = 0; row < 3; ++row ) {
        for( uint32 col = 0; col < 3; ++col ) {
          away.set( row, col, mass * ( ( row == col ? dd : 0 ) - d.a[row] * d.a[col] ) );
        }
      }
      m.inertia = m.inertia + r * own[i].inertia * transpose( r ) * densities[i] + away;
    }
    scratch.pop( scratch.pos() - mark );
    return m;
  }

  // The parts as they are, about `centre`, with what the searches need.
  inline combined_shape combine(
    const shape *given, uint32 count, const vec3 &centre, mem::arena_ref out, mem::arena_ref scratch
  ) {
    combined_shape c;
    shape         *parts = out.push_array<shape>( count );
    axis_box      *boxes = out.push_array<axis_box>( count );
    c.bound              = 0;
    for( uint32 i = 0; i < count; ++i ) {
      parts[i] = given[i];
      parts[i].position -= centre;
      boxes[i]         = box_of( parts[i] );
      c.box            = i == 0 ? boxes[i] : joined( c.box, boxes[i] );
      const fp64 reach = len( parts[i].position ) + bound_of( parts[i].core );
      c.bound          = reach > c.bound ? reach : c.bound;
    }
    c.rows          = ( count + 7 ) / 8;
    box_node *list  = out.push_array<box_node>( c.rows );
    ball_row *balls = out.push_array<ball_row>( c.rows );
    for( uint32 r = 0; r < c.rows; ++r ) {
      list[r] = no_node();
      for( uint32 j = 0; j < 8; ++j ) {
        const uint32 i  = r * 8 + j;
        const bool   is = i < count;
        if( is ) {
          put_box( list[r], j, rounded_out( boxes[i] ), box_leaf | i );
        }
        balls[r].x[j] = is ? fp32( parts[i].position.x ) : 0.0f;
        balls[r].y[j] = is ? fp32( parts[i].position.y ) : 0.0f;
        balls[r].z[j] = is ? fp32( parts[i].position.z ) : 0.0f;
        // a little more for the rounding; so far below 0 that none reaches an empty place
        balls[r].r[j] = is ? fp32( bound_of( parts[i].core ) * 1.000001 + 1e-6 ) : -1e15f;
      }
    }
    const usize mark = scratch.pos();
    tree_build  t;
    t.boxes = boxes;
    t.index = scratch.push_array<uint32>( count );
    t.nodes = out.push_array<box_node>( count );
    t.count = 0;
    for( uint32 i = 0; i < count; ++i ) {
      t.index[i] = i;
    }
    make_node( t, 0, count );
    scratch.pop( scratch.pos() - mark );
    c.parts = parts;
    c.boxes = boxes;
    c.count = count;
    c.list  = list;
    c.balls = balls;
    c.tree  = t.nodes;
    c.nodes = t.count;
    return c;
  }

  // ---- One convex shape against the parts ----

  // In both frames: `_two` also turns the boxes that it finds into the other shape's own frame,
  // where a tilted floor is as flat as it is.
  enum search_kind {
    search_each,
    search_balls,
    search_list,
    search_tree,
    search_list_two,
    search_tree_two,
    search_kinds
  };

  // The way into the other shape's own frame, and its box there.
  struct other_side {
    fp32 turn[3][3], size[3][3], at[3];
    fp32 middle[3], half[3];
  };
  // p: the other shape as seen from the combined one. b: its box in its own frame.
  inline other_side other_side_of( const pose &p, const axis_box &b, fp64 reach ) {
    other_side o;
    const mat3 m    = mat3( conj( p.rotation ) );
    const vec3 at   = rotate( -p.position, conj( p.rotation ) );
    const vec3 half = ( b.upper - b.lower ) * 0.5, middle = ( b.upper + b.lower ) * 0.5;
    // for the rounding of floats, a millionth of how far away anything that meets it can be
    const fp64 slack = reach + 1e-6 * ( len( p.position ) + len( half ) + len( middle ) );
    for( uint32 r = 0; r < 3; ++r ) {
      for( uint32 c = 0; c < 3; ++c ) {
        o.turn[r][c] = fp32( m( r, c ) );
        o.size[r][c] = std::fabs( o.turn[r][c] );
      }
      o.at[r]     = fp32( at.a[r] );
      o.middle[r] = fp32( middle.a[r] );
      o.half[r]   = fp32( half.a[r] + slack );
    }
    return o;
  }
  // Which of the node's boxes, turned into that frame, meet the box there. Empty places may be
  // among them.
  inline uint32 boxes_met_there( const box_node &n, const other_side &o ) {
    fp32 c[3][8], h[3][8], gap[8];
    for( uint32 k = 0; k < 3; ++k ) {
      for( uint32 j = 0; j < 8; ++j ) {
        c[k][j] = ( n.lower[k][j] + n.upper[k][j] ) * 0.5f;
        h[k][j] = ( n.upper[k][j] - n.lower[k][j] ) * 0.5f;
      }
    }
    for( uint32 j = 0; j < 8; ++j ) {
      gap[j] = -1;
    }
    for( uint32 k = 0; k < 3; ++k ) {
      const fp32 *t = o.turn[k], *s = o.size[k], at = o.at[k] - o.middle[k], half = o.half[k];
      for( uint32 j = 0; j < 8; ++j ) {
        const fp32 way  = t[0] * c[0][j] + t[1] * c[1][j] + t[2] * c[2][j] + at;
        const fp32 size = s[0] * h[0][j] + s[1] * h[1][j] + s[2] * h[2][j] + half;
        const fp32 g    = std::fabs( way ) - size;
        gap[j]          = g > gap[j] ? g : gap[j];
      }
    }
    uint32 bits = 0;
    for( uint32 j = 0; j < 8; ++j ) {
      bits |= uint32( gap[j] <= 0 ) << j;
    }
    return bits;
  }

  inline uint32 find_list_two(
    const combined_shape &c, const axis_boxf &b, const other_side &o, uint32 *found
  ) {
    uint32 n = 0;
    for( uint32 r = 0; r < c.rows; ++r ) {
      uint32 bits = gh::boxes_met( c.list[r], b );
      bits        = bits != 0 ? bits & boxes_met_there( c.list[r], o ) : 0;
      for( ; bits != 0; bits &= bits - 1 ) {
        found[n++] = r * 8 + styx::helpers::lowest_bit( bits );
      }
    }
    return n;
  }

  inline uint32 find_tree_two(
    const combined_shape &c, const axis_boxf &b, const other_side &o, uint32 *found
  ) {
    uint32 stack[64], top = 0, n = 0;
    stack[top++] = 0;
    while( top > 0 ) {
      const box_node &node = c.tree[stack[--top]];
      uint32          bits = gh::boxes_met( node, b );
      bits                 = bits != 0 ? bits & boxes_met_there( node, o ) : 0;
      for( ; bits != 0; bits &= bits - 1 ) {
        const uint32 child = node.child[styx::helpers::lowest_bit( bits )];
        if( ( child & box_leaf ) != 0 ) {
          found[n++] = child & ~box_leaf;
        } else {
          stack[top++] = child;
        }
      }
    }
    return n;
  }

  // The parts whose boxes meet b, to found; returns how many. b in the combined shape's frame.
  inline uint32 find_each( const combined_shape &c, const axis_box &b, uint32 *found ) {
    uint32 n = 0;
    for( uint32 i = 0; i < c.count; ++i ) {
      if( boxes_meet( c.boxes[i], b ) ) {
        found[n++] = i;
      }
    }
    return n;
  }

  inline uint32 find_list( const combined_shape &c, const axis_boxf &b, uint32 *found ) {
    uint32 n = 0;
    for( uint32 r = 0; r < c.rows; ++r ) {
      for( uint32 bits = gh::boxes_met( c.list[r], b ); bits != 0; bits &= bits - 1 ) {
        found[n++] = r * 8 + styx::helpers::lowest_bit( bits );
      }
    }
    return n;
  }

  inline uint32 find_tree( const combined_shape &c, const axis_boxf &b, uint32 *found ) {
    uint32 stack[64], top = 0, n = 0; // 7 more per level: enough for 8^9 parts
    stack[top++] = 0;
    while( top > 0 ) {
      const box_node &node = c.tree[stack[--top]];
      for( uint32 bits = gh::boxes_met( node, b ); bits != 0; bits &= bits - 1 ) {
        const uint32 child = node.child[styx::helpers::lowest_bit( bits )];
        if( ( child & box_leaf ) != 0 ) {
          found[n++] = child & ~box_leaf;
        } else {
          stack[top++] = child;
        }
      }
    }
    return n;
  }

  // The parts whose balls meet the ball round `at`. Plain loops, which both compilers vectorise.
  inline uint32 find_balls( const combined_shape &c, const vec3 &at, fp64 bound, uint32 *found ) {
    const fp32 x = fp32( at.x ), y = fp32( at.y ), z = fp32( at.z );
    const fp32 r = fp32( bound * 1.000001 + 1e-6 );
    uint32     n = 0;
    for( uint32 row = 0; row < c.rows; ++row ) {
      const ball_row &b = c.balls[row];
      fp32            gap[8];
      for( uint32 j = 0; j < 8; ++j ) {
        const fp32 dx = b.x[j] - x, dy = b.y[j] - y, dz = b.z[j] - z;
        const fp32 reach = b.r[j] + r;
        gap[j]           = dx * dx + dy * dy + dz * dz - ( reach > 0 ? reach * reach : -1.0f );
      }
      for( uint32 j = 0; j < 8; ++j ) {
        found[n] = row * 8 + j;
        n += gap[j] <= 0 ? 1 : 0;
      }
    }
    return n;
  }

  // s in the combined shape's frame. found: room for count + 1.
  inline uint32 find_parts(
    const combined_shape &c, const shape &s, fp64 reach, search_kind kind, uint32 *found
  ) {
    if( kind == search_balls ) {
      return find_balls( c, s.position, bound_of( s.core ) + reach, found );
    }
    const axis_box b = grown( box_of( s ), reach );
    if( kind == search_list_two || kind == search_tree_two ) {
      const axis_box   own = box_of( vec3( 0, 0, 0 ), quat::identity(), s.core );
      const other_side o   = other_side_of( pose{ s.position, s.rotation }, own, reach );
      return kind == search_list_two ? find_list_two( c, rounded_out( b ), o, found ) :
                                       find_tree_two( c, rounded_out( b ), o, found );
    }
    return kind == search_each ? find_each( c, b, found ) :
           kind == search_list ? find_list( c, rounded_out( b ), found ) :
                                 find_tree( c, rounded_out( b ), found );
  }

  // ---- Two combined shapes ----

  struct part_pair {
    uint32 a, b;
  };

  // The smallest box round a box that is turned and moved.
  struct turned_frame {
    mat3 turn;
    mat3 size; // its elements without their signs
    vec3 at;
  };
  inline turned_frame frame_of( const pose &p ) {
    turned_frame f;
    f.turn = mat3( p.rotation );
    f.at   = p.position;
    for( uint32 r = 0; r < 3; ++r ) {
      for( uint32 c = 0; c < 3; ++c ) {
        f.size.set( r, c, std::fabs( f.turn( r, c ) ) );
      }
    }
    return f;
  }
  inline axis_box turned( const turned_frame &f, const axis_box &b, fp64 more ) {
    const vec3 middle = f.turn * ( ( b.lower + b.upper ) * 0.5 ) + f.at;
    const vec3 half   = f.size * ( ( b.upper - b.lower ) * 0.5 ) + vec3( more, more, more );
    return axis_box{ middle - half, middle + half };
  }

  inline axis_box box_in( const box_node &n, uint32 j ) {
    return axis_box{
      vec3( n.lower[0][j], n.lower[1][j], n.lower[2][j] ),
      vec3( n.upper[0][j], n.upper[1][j], n.upper[2][j] )
    };
  }

  enum pair_kind {
    pair_each,
    pair_list,
    pair_tree,
    pair_list_back,
    pair_tree_back,
    pair_both,
    pair_tree_two,
    pair_kinds
  };

  // Down both trees at once: a node of b, turned into a's frame box by box, against one of a.
  inline uint32 find_both(
    const combined_shape &a, const combined_shape &b, const pose &p, fp64 reach, part_pair *found
  ) {
    const turned_frame f = frame_of( p );
    struct {
      uint32 a, b;
    } stack[512];
    uint32 top = 0, n = 0;
    stack[top++] = { 0, 0 };
    while( top > 0 ) {
      const uint32    node_a = stack[--top].a, node_b = stack[top].b;
      const box_node &na = a.tree[node_a], &nb = b.tree[node_b];
      for( uint32 j = 0; j < 8 && nb.child[j] != no_box; ++j ) {
        const uint32   cb   = nb.child[j];
        const axis_box wide = turned( f, box_in( nb, j ), reach );
        uint32         bits = gh::boxes_met( na, rounded_out( wide ) );
        if( bits == 0 ) {
          continue;
        }
        if( ( cb & box_leaf ) != 0 ) { // the part's own box is smaller than its turned one
          const shape s = placed( p, b.parts[cb & ~box_leaf] );
          bits &= gh::boxes_met( na, rounded_out( grown( box_of( s ), reach ) ) );
        }
        for( ; bits != 0; bits &= bits - 1 ) {
          const uint32 ca = na.child[styx::helpers::lowest_bit( bits )];
          if( ( ca & cb & box_leaf ) != 0 ) {
            found[n++] = { ca & ~box_leaf, cb & ~box_leaf };
          } else if( ( ca & box_leaf ) != 0 ) { // stay in this node of a, for this part only
            const axis_boxf own = rounded_out( a.boxes[ca & ~box_leaf] );
            // the parts of b below cb that meet it
            uint32 down[64], depth = 0;
            down[depth++] = cb;
            while( depth > 0 ) {
              const box_node &m = b.tree[down[--depth]];
              for( uint32 k = 0; k < 8 && m.child[k] != no_box; ++k ) {
                const uint32 cc = m.child[k];
                axis_box     w  = turned( f, box_in( m, k ), reach );
                if( ( cc & box_leaf ) != 0 ) {
                  w = grown( box_of( placed( p, b.parts[cc & ~box_leaf] ) ), reach );
                }
                const axis_boxf wf   = rounded_out( w );
                bool            meet = true;
                for( int x = 0; x < 3; ++x ) {
                  meet = meet && wf.lower.a[x] <= own.upper.a[x] && wf.upper.a[x] >= own.lower.a[x];
                }
                if( meet && ( cc & box_leaf ) != 0 ) {
                  found[n++] = { ca & ~box_leaf, cc & ~box_leaf };
                } else if( meet ) {
                  down[depth++] = cc;
                }
              }
            }
          } else if( ( cb & box_leaf ) != 0 ) { // this part of b against all below ca
            const shape     s = placed( p, b.parts[cb & ~box_leaf] );
            const axis_boxf w = rounded_out( grown( box_of( s ), reach ) );
            uint32          down[64], depth = 0;
            down[depth++] = ca;
            while( depth > 0 ) {
              const box_node &m = a.tree[down[--depth]];
              for( uint32 more = gh::boxes_met( m, w ); more != 0; more &= more - 1 ) {
                const uint32 cc = m.child[styx::helpers::lowest_bit( more )];
                if( ( cc & box_leaf ) != 0 ) {
                  found[n++] = { cc & ~box_leaf, cb & ~box_leaf };
                } else {
                  down[depth++] = cc;
                }
              }
            }
          } else {
            stack[top++] = { ca, cb };
          }
        }
      }
    }
    return n;
  }

  // The pairs of parts that may be within reach of each other, with b's pose as seen from a.
  // `spare` has room for the parts of both, + 1 each.
  inline uint32 find_pairs(
    const combined_shape &a, const combined_shape &b, const pose &p, fp64 reach, pair_kind kind,
    part_pair *found, uint32 *spare
  ) {
    if( kind == pair_both ) {
      return find_both( a, b, p, reach, found );
    }
    uint32    *from_b = spare, *from_a = spare + b.count + 1;
    uint32     count = b.count, n = 0;
    const bool back = kind == pair_list_back || kind == pair_tree_back || kind == pair_tree_two;
    if( back ) { // first those of b that all of a may reach
      const pose      a_from_b = seen_from( p, pose{ vec3( 0, 0, 0 ), quat::identity() } );
      const axis_boxf whole    = rounded_out( turned( frame_of( a_from_b ), a.box, reach ) );
      count = kind == pair_list_back ?
                find_list( b, whole, from_b ) :
              kind == pair_tree_back ?
                find_tree( b, whole, from_b ) :
                find_tree_two( b, whole, other_side_of( a_from_b, a.box, reach ), from_b );
    }
    for( uint32 i = 0; i < count; ++i ) {
      const uint32 j = back ? from_b[i] : i;
      const shape  s = placed( p, b.parts[j] );
      if( kind == pair_tree_two ) {
        const uint32 many = find_parts( a, s, reach, search_tree_two, from_a );
        for( uint32 k = 0; k < many; ++k ) {
          found[n++] = { from_a[k], j };
        }
        continue;
      }
      const axis_box box  = grown( box_of( s ), reach );
      const uint32   many = kind == pair_each ? find_each( a, box, from_a ) :
                            kind == pair_list || kind == pair_list_back ?
                                                find_list( a, rounded_out( box ), from_a ) :
                                                find_tree( a, rounded_out( box ), from_a );
      for( uint32 k = 0; k < many; ++k ) {
        found[n++] = { from_a[k], j };
      }
    }
    return n;
  }

  // ---- The box in the world ----

  enum world_kind { world_whole, world_eight, world_parts, world_kinds };

  // By turning the box of them all, the root's eight, or by asking every part.
  inline axis_box world_box( const combined_shape &c, const pose &p, world_kind kind ) {
    if( kind == world_parts ) {
      axis_box b = box_of( placed( p, c.parts[0] ) );
      for( uint32 i = 1; i < c.count; ++i ) {
        b = joined( b, box_of( placed( p, c.parts[i] ) ) );
      }
      return b;
    }
    const turned_frame f = frame_of( p );
    if( kind == world_whole ) {
      return turned( f, c.box, 0 );
    }
    axis_box b = turned( f, box_in( c.tree[0], 0 ), 0 );
    for( uint32 j = 1; j < 8 && c.tree[0].child[j] != no_box; ++j ) {
      b = joined( b, turned( f, box_in( c.tree[0], j ), 0 ) );
    }
    return b;
  }
} // namespace combined
