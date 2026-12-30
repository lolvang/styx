#pragma once
#include <cmath>

#include "../../algo/algo.h"

// Internals of combined.inl (namespace styx::geometric::helpers, not part of the API).

namespace styx {
  namespace geometric {
    namespace helpers {
      // ---- Making the tree ----

      struct part_tree {
        const axis_box *boxes; // per part
        uint32         *index; // the parts, in the order that they come in the tree
        box_node       *nodes;
        uint32          count;
      };

      struct by_middle {
        const axis_box *boxes;
        uint32          axis;
        bool            before( uint32 a, uint32 b ) const {
          const fp64 ma = boxes[a].lower.a[axis] + boxes[a].upper.a[axis];
          const fp64 mb = boxes[b].lower.a[axis] + boxes[b].upper.a[axis];
          return ma < mb || ( ma == mb && a < b );
        }
      };

      inline axis_box box_of_parts( const part_tree &t, uint32 from, uint32 count ) {
        axis_box b = t.boxes[t.index[from]];
        for( uint32 i = 1; i < count; ++i ) {
          b = joined( b, t.boxes[t.index[from + i]] );
        }
        return b;
      }

      inline void put_child( box_node &n, uint32 j, const axis_boxf &b, uint32 child ) {
        for( uint32 k = 0; k < 3; ++k ) {
          n.lower[k][j] = b.lower.a[k];
          n.upper[k][j] = b.upper.a[k];
        }
        n.child[j] = child;
      }

      // Puts the k first of n parts, by their middles along an axis, before the others: in about n
      // steps, where sorting them all would take n log n.
      inline void first_to_front( uint32 *index, uint32 n, uint32 k, const by_middle &order ) {
        uint32 low = 0, high = n - 1;
        while( low < high ) {
          const uint32 pivot = index[low + ( high - low ) / 2];
          uint32       i = low, j = high;
          while( i <= j ) {
            while( order.before( index[i], pivot ) ) {
              ++i;
            }
            while( order.before( pivot, index[j] ) ) {
              --j;
            }
            if( i <= j ) {
              util::swap( index[i], index[j] );
              ++i;
              if( j == 0 ) {
                break;
              }
              --j;
            }
          }
          if( k <= j ) {
            high = j;
          } else if( k >= i ) {
            low = i;
          } else {
            return;
          }
        }
      }

      // Makes the node of index[from, from + count) and all below it, and returns its number. The
      // group with the most parts is split across its longest side until there are eight, or each
      // fits in a node.
      inline uint32 make_part_node( part_tree &t, uint32 from, uint32 count ) {
        const uint32 at = t.count++;
        for( uint32 j = 0; j < 8; ++j ) {
          put_child( t.nodes[at], j, empty_box(), no_box );
        }
        if( count <= 8 ) {
          for( uint32 j = 0; j < count; ++j ) {
            const uint32 part = t.index[from + j];
            put_child( t.nodes[at], j, rounded_out( t.boxes[part] ), box_leaf | part );
          }
          return at;
        }
        uint32 first[8] = { from }, held[8] = { count }, groups = 1;
        while( groups < 8 ) {
          uint32 most = 0;
          for( uint32 g = 1; g < groups; ++g ) {
            most = held[g] > held[most] ? g : most;
          }
          if( held[most] <= 8 ) {
            break;
          }
          const axis_box b    = box_of_parts( t, first[most], held[most] );
          const vec3     size = b.upper - b.lower;
          const uint32   axis = size.x >= size.y && size.x >= size.z ? 0 : size.y >= size.z ? 1 : 2;
          const uint32 below  = ( held[most] / 2 + 7 ) / 8 * 8; // full nodes, less than all of them
          first_to_front( t.index + first[most], held[most], below, by_middle{ t.boxes, axis } );
          first[groups] = first[most] + below;
          held[groups]  = held[most] - below;
          held[most]    = below;
          ++groups;
        }
        for( uint32 g = 0; g < groups; ++g ) {
          const axis_boxf b     = rounded_out( box_of_parts( t, first[g], held[g] ) );
          const uint32    child = make_part_node( t, first[g], held[g] );
          put_child( t.nodes[at], g, b, child );
        }
        return at;
      }

      // ---- Mass ----

      // The mass of all the parts together, by the parallel axis theorem; without a volume the
      // middle of all their boxes for a centre.
      inline mass_properties mass_of_parts(
        const shape *parts, const fp64 *densities, uint32 count, mem::arena_ref scratch
      ) {
        mass_properties  m    = { 0, vec3( 0, 0, 0 ), mat3( 0.0 ) };
        const usize      mark = scratch.pos();
        mass_properties *own  = scratch.push_array<mass_properties>( count );
        for( uint32 i = 0; i < count; ++i ) {
          own[i]           = shape_mass_estimate( parts[i].core, scratch );
          const fp64 dense = densities != nullptr ? densities[i] : 1;
          own[i].centre    = parts[i].position + rotate( own[i].centre, parts[i].rotation );
          own[i].volume *= dense;
          own[i].inertia *= dense;
          m.volume += own[i].volume;
          m.centre += own[i].centre * own[i].volume;
        }
        if( m.volume > 0 ) {
          m.centre = m.centre / m.volume;
          for( uint32 i = 0; i < count; ++i ) {
            const mat3 r  = mat3( parts[i].rotation );
            const vec3 d  = own[i].centre - m.centre;
            const vec3 md = d * own[i].volume;
            const fp64 dd = dot( d, md );
            // clang-format off
            const mat3 away(
              dd - md.x * d.x,     -md.x * d.y,     -md.x * d.z,
                  -md.y * d.x, dd - md.y * d.y,     -md.y * d.z,
                  -md.z * d.x,     -md.z * d.y, dd - md.z * d.z
            );
            // clang-format on
            m.inertia += r * own[i].inertia * transpose( r ) + away;
          }
        } else if( count > 0 ) {
          axis_box b = box_of( parts[0] );
          for( uint32 i = 1; i < count; ++i ) {
            b = joined( b, box_of( parts[i] ) );
          }
          m.centre = ( b.lower + b.upper ) * 0.5;
        }
        scratch.pop( scratch.pos() - mark );
        return m;
      }

      // ---- Which parts are near ----

      // A box in the space of a combined shape's own that parts are looked for in, and the same
      // box in the space of what it is of: the way there, and the box, by its middle and half
      // sizes.
      struct part_search {
        axis_boxf here;
        fp32      turn[3][3], size[3][3], at[3]; // size: turn without its signs
        fp32      half[3];                       // the middle is taken from `at`
      };

      // How B goes as seen from A, in A's space: both move, only A or only B.
      struct part_ways {
        vec3 both, only_a, only_b;
      };
      inline part_ways ways_of( const parts_reach &r, const quat &rotation_a ) {
        const quat back = conj( rotation_a );
        const vec3 a = rotate( r.move_a, back ), b = rotate( r.move_b, back );
        part_ways  w;
        w.both   = b - a;
        w.only_a = -a;
        w.only_b = b;
        return w;
      }

      // A box with all that it passes over as it goes any of the ways.
      inline axis_box swept_by( const axis_box &b, const part_ways &w ) {
        const vec3 none( 0, 0, 0 );
        axis_box   r;
        r.lower = b.lower + emin( emin( w.both, w.only_a ), emin( w.only_b, none ) );
        r.upper = b.upper + emax( emax( w.both, w.only_a ), emax( w.only_b, none ) );
        return r;
      }

      // For what lies at `position` and `rotation` in the combined shape's space, with the box
      // `here` in that space and `there` in its own.
      inline part_search search_for(
        const vec3 &position, const quat &rotation, const axis_box &here, const axis_box &own,
        const part_ways &ways, fp64 reach
      ) {
        part_search s;
        const quat  back = conj( rotation );
        const mat3  m    = mat3( back );
        const vec3  at   = rotate( -position, back );
        part_ways   turned;
        turned.both           = rotate( ways.both, back );
        turned.only_a         = rotate( ways.only_a, back );
        turned.only_b         = rotate( ways.only_b, back );
        const axis_box there  = swept_by( own, turned );
        const vec3     half   = ( there.upper - there.lower ) * 0.5;
        const vec3     middle = ( there.upper + there.lower ) * 0.5;
        // for the rounding of floats, a millionth of how far away what meets it can be
        const fp64 slack = reach + 1e-6 * ( len( position ) + len( half ) + len( middle ) );
        for( uint32 r = 0; r < 3; ++r ) {
          for( uint32 c = 0; c < 3; ++c ) {
            s.turn[r][c] = fp32( m( r, c ) );
            s.size[r][c] = std::fabs( s.turn[r][c] );
          }
          s.at[r]   = fp32( at.a[r] - middle.a[r] );
          s.half[r] = fp32( half.a[r] + slack );
        }
        s.here = rounded_out( grown( swept_by( here, ways ), reach ) );
        return s;
      }

      // Which of the node's boxes, turned into that other space, meet the box there, as bits. May
      // have those of empty places. Loops that compilers make vectors of.
      inline uint32 boxes_met_there( const box_node &n, const part_search &s ) {
        fp32 middle[3][8], half[3][8], gap[8];
        for( uint32 k = 0; k < 3; ++k ) {
          for( uint32 j = 0; j < 8; ++j ) {
            middle[k][j] = ( n.lower[k][j] + n.upper[k][j] ) * 0.5f;
            half[k][j]   = ( n.upper[k][j] - n.lower[k][j] ) * 0.5f;
          }
        }
        for( uint32 j = 0; j < 8; ++j ) {
          gap[j] = -1;
        }
        for( uint32 k = 0; k < 3; ++k ) {
          const fp32 *t = s.turn[k], *u = s.size[k], at = s.at[k], own = s.half[k];
          for( uint32 j = 0; j < 8; ++j ) {
            const fp32 way  = t[0] * middle[0][j] + t[1] * middle[1][j] + t[2] * middle[2][j] + at;
            const fp32 room = u[0] * half[0][j] + u[1] * half[1][j] + u[2] * half[2][j] + own;
            const fp32 over = std::fabs( way ) - room;
            gap[j]          = over > gap[j] ? over : gap[j];
          }
        }
        uint32 bits = 0;
        for( uint32 j = 0; j < 8; ++j ) {
          bits |= uint32( gap[j] <= 0 ) << j;
        }
        return bits;
      }

      // Adds the parts whose boxes meet both. No tree of most_parts is more than 8 nodes deep, and
      // each leaves up to 7 to come back to.
      inline void find_in_parts( const combined_shape &c, const part_search &s, slot_list &out ) {
        uint32 stack[64], top = 0;
        stack[top++] = 0;
        while( top > 0 ) {
          const box_node &n    = c.nodes[stack[--top]];
          uint32          bits = boxes_met( n, s.here );
          bits                 = bits != 0 ? bits & boxes_met_there( n, s ) : 0;
          make_room( out );
          for( ; bits != 0; bits &= bits - 1 ) {
            const uint32 child = n.child[styx::helpers::lowest_bit( bits )];
            if( ( child & box_leaf ) != 0 ) {
              out.data[out.count++] = child & ~box_leaf;
            } else {
              stack[top++] = child;
            }
          }
        }
      }

      inline axis_box own_box( const shape_core &core ) {
        return box_of( vec3( 0, 0, 0 ), quat::identity(), core );
      }

      // The convex shape b, in a's space, is looked for among a's parts.
      inline void find_near_shape(
        const combined_shape &a, const shape &b, const part_ways &ways, fp64 reach, slot_list &out
      ) {
        const part_search s =
          search_for( b.position, b.rotation, box_of( b ), own_box( b.core ), ways, reach );
        find_in_parts( a, s, out );
      }

      struct by_number {
        bool before( uint32 a, uint32 b ) const { return a < b; }
      };
      struct by_parts {
        uint64 key( const part_pair &p ) const { return uint64( p.a ) << 32 | p.b; }
        bool before( const part_pair &p, const part_pair &q ) const { return key( p ) < key( q ); }
      };

      // The box of a turned box.
      inline axis_box turned_box(
        const mat3 &turn, const mat3 &size, const vec3 &at, const axis_box &b
      ) {
        const vec3 middle = turn * ( ( b.lower + b.upper ) * 0.5 ) + at;
        const vec3 half   = size * ( ( b.upper - b.lower ) * 0.5 );
        return axis_box{ middle - half, middle + half };
      }

      inline axis_box turned_box( const vec3 &position, const quat &rotation, const axis_box &b ) {
        const mat3 turn = mat3( rotation );
        const mat3 size(
          emax( turn( 0 ), -turn( 0 ) ), emax( turn( 1 ), -turn( 1 ) ),
          emax( turn( 2 ), -turn( 2 ) )
        );
        return turned_box( turn, size, position, b );
      }

      // A placement as seen from another.
      inline combined_placed seen_from( const combined_placed &a, const combined_placed &b ) {
        const quat back = conj( a.rotation );
        return combined_placed{
          rotate( b.position - a.position, back ), back * b.rotation, b.combined
        };
      }
      inline shape seen_from( const combined_placed &a, const shape &b ) {
        const quat back = conj( a.rotation );
        return shape{ rotate( b.position - a.position, back ), back * b.rotation, b.core };
      }

      // A search of one's parts along a path, as box_search is of the trees of a world. The path is
      // in the shape's space.
      inline box_search search_parts( const axis_box &b, const vec3 &move ) {
        box_search q;
        q.path     = path_of( b, move );
        q.count    = 1;
        q.child[0] = 0;
        q.time[0]  = 0;
        return q;
      }
      inline box_met next_part_met( const combined_shape &c, box_search &q, fp64 until ) {
        while( q.count > 0 ) {
          const uint32 child = q.child[--q.count];
          const fp32   time  = q.time[q.count];
          if( time > until ) {
            continue;
          }
          if( ( child & box_leaf ) != 0 ) {
            return box_met{ child & ~box_leaf, time };
          }
          add_children( c.nodes[child], q, fp32( until ) );
        }
        return box_met{ no_box, 1 };
      }

      // Goes through a node, the closest boxes first; `at` is the shape's box in the parts' space.
      // What is found before leaves out what is further away.
      inline void find_closest_part(
        const shape &s, const combined_placed &c, uint32 node, const axis_box &at, fp64 reach,
        part_distance &best
      ) {
        const box_node &n = c.combined->nodes[node];
        uint32          child[8];
        fp64            gap[8]; // squared
        uint32          count = 0;
        for( uint32 j = 0; j < 8 && n.child[j] != no_box; ++j ) {
          fp64 sum = 0;
          for( uint32 k = 0; k < 3; ++k ) {
            const fp64 over  = fp64( n.lower[k][j] ) - at.upper.a[k];
            const fp64 under = at.lower.a[k] - fp64( n.upper[k][j] );
            const fp64 d     = std::fmax( std::fmax( over, under ), 0.0 );
            sum += d * d;
          }
          uint32 i = count++;
          for( ; i > 0 && gap[i - 1] > sum; --i ) {
            gap[i]   = gap[i - 1];
            child[i] = child[i - 1];
          }
          gap[i]   = sum;
          child[i] = n.child[j];
        }
        for( uint32 i = 0; i < count && best.d.status != gjk_deep; ++i ) {
          const fp64 most  = best.part == no_part ? reach : std::fmin( reach, best.d.distance );
          const fp64 slack = std::fmax( most, 0.0 ) + 1e-6 * ( 1 + len( at.upper ) ); // rounding
          if( gap[i] > slack * slack ) {
            return;
          }
          if( ( child[i] & box_leaf ) == 0 ) {
            find_closest_part( s, c, child[i], at, reach, best );
            continue;
          }
          const uint32       part = child[i] & ~box_leaf;
          const distance_res d    = distance_within( s, part_of( c, part ), most );
          if(
            d.status != gjk_beyond &&
            ( best.part == no_part || d.status == gjk_deep || d.distance < best.d.distance ||
              ( d.distance == best.d.distance && part < best.part ) )
          ) {
            best = part_distance{ part, d };
          }
        }
      }

      inline bool part_is_earlier( fp64 time, uint32 part, fp64 than_time, uint32 than_part ) {
        return than_part == no_part || time < than_time ||
               ( time == than_time && part < than_part );
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
