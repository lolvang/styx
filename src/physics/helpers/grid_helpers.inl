#pragma once
#include <cmath>

#include "borders_helpers.inl"
#include "removal_helpers.inl"
#include "storing_helpers.inl"

namespace styx {
  namespace physics {
    namespace helpers {
      // How far from the middle one a cell can be to be told from the next, and how far out the
      // middle can go, so that twice its number is still one.
      constexpr fp64  most_off  = 1e15;
      constexpr int64 most_cell = int64( 1 ) << 60;

      inline uint32 places_across( const cell_grid &g ) { return 4 * g.options.around + 3; }

      inline bool has_axis( const cell_grid &g, uint32 axis ) {
        return axis != 1 || g.options.cubes;
      }

      // The cell at a coordinate, counted from the middle one, whose centre is at 0.
      inline fp64 cell_of( const cell_grid &g, fp64 at ) {
        return std::floor( at / g.options.side + 0.5 );
      }

      // Where a cell begins.
      inline fp64 border_of( const cell_grid &g, int64 cell, uint32 axis ) {
        return ( fp64( cell - g.middle.at[axis] ) - 0.5 ) * g.options.side;
      }

      // What the positions of the bodies stored at a place are relative to: its centre, or for
      // everywhere that of the middle cell.
      inline stored_origin origin_of( const cell_grid &g, place_id p ) {
        const grid_cell &m = g.middle;
        if( p == place_everywhere ) {
          return stored_origin{ vec3( 0, 0, 0 ), { 2 * m.at[0], 2 * m.at[1], 2 * m.at[2] } };
        }
        return stored_origin{ place_centre( g, p ), { p.x, p.y, p.z } };
      }

      // Whether the place belongs to the cells round the middle.
      inline bool is_round( const cell_grid &g, place_id p ) {
        if( !g.open ) {
          return false;
        }
        if( p == place_everywhere ) {
          return true;
        }
        const int64 at[3] = { p.x, p.y, p.z }, reach = 2 * int64( g.options.around ) + 1;
        bool        in = true;
        for( uint32 k = 0; k < 3; ++k ) {
          const int64 from = at[k] - 2 * g.middle.at[k];
          in               = in && ( !has_axis( g, k ) || ( from >= -reach && from <= reach ) );
        }
        return in;
      }

      // Where a place of the cells is kept: at the same index while the grid moves.
      inline grid_place &place_at( const cell_grid &g, place_id p ) {
        if( p == place_everywhere ) {
          return g.places[g.place_count - 1];
        }
        const int64 n     = int64( places_across( g ) );
        const int64 at[3] = { p.x, p.y, p.z };
        uint32      index = 0;
        for( uint32 k = 0; k < 3; ++k ) {
          if( has_axis( g, k ) ) {
            index = index * uint32( n ) + uint32( ( at[k] % n + n ) % n );
          }
        }
        return g.places[index];
      }

      // The place of what fills a box, by the first and last cell that it reaches.
      inline place_id place_of( const cell_grid &g, const geometric::axis_box &b ) {
        int64 at[3] = { 0, 0, 0 };
        for( uint32 k = 0; k < 3; ++k ) {
          if( !has_axis( g, k ) ) {
            continue;
          }
          const fp64 first = cell_of( g, b.lower.a[k] ), last = cell_of( g, b.upper.a[k] );
          if( !( first >= -most_off && last <= most_off && last - first <= 1 ) ) {
            return place_everywhere; // or its position is no number
          }
          at[k] = 2 * g.middle.at[k] + int64( first ) + int64( last );
        }
        return place_id{ at[0], at[1], at[2] };
      }

      // One of the bodies that leave.
      struct leaver {
        place_id place;
        uint32   root, slot; // the first body of those it is joined to, and its own
      };
      struct by_place {
        bool before( const leaver &a, const leaver &b ) const {
          return a.place.x != b.place.x ? a.place.x < b.place.x :
                 a.place.y != b.place.y ? a.place.y < b.place.y :
                 a.place.z != b.place.z ? a.place.z < b.place.z :
                 a.root != b.root       ? a.root < b.root :
                                          a.slot < b.slot;
        }
      };

      // Lists the bodies whose place isn't among the cells any more, sorted by place, with what is
      // joined side by side.
      inline void list_leaving( const world &w, cell_grid &g, mem::arena_ref scratch ) {
        const usize         mark   = scratch.pos();
        algo::disjoint_sets joined = algo::make_disjoint_sets( w.body_count, scratch );
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          if( w.joints[i].used ) {
            algo::join( joined, w.joints[i].a, w.joints[i].b );
          }
        }
        algo::flatten( joined );
        geometric::axis_box *box =
          scratch.push_array<geometric::axis_box>( w.body_count ); // of all that is joined
        uint32 n = 0;
        for( uint32 i = 0; i < w.body_count; ++i ) {
          const uint32 root = joined.root[i]; // never above i
          const bool   known =
            w.broad.options.enabled && w.broad.trees.items[i].tree != geometric::no_tree;
          if( !w.bodies[i].used ) {
            continue;
          }
          const geometric::axis_box b = known ? w.broad.exact[i] : box_of( w.bodies[i], 0 );
          if( root == i ) {
            box[i] = b;
          } else {
            box[root] = geometric::joined( b, box[root] );
          }
        }
        leaver *list = scratch.push_array<leaver>( w.body_count );
        for( uint32 i = 0; i < w.body_count; ++i ) {
          if( w.bodies[i].used ) {
            const place_id p = place_of( g, box[joined.root[i]] );
            if( !is_round( g, p ) ) {
              list[n++] = leaver{ p, joined.root[i], i };
            }
          }
        }
        algo::quick_sort( list, n, by_place() );
        g.mark          = g.memory.pos();
        g.leaving       = g.memory.push_array<body_id>( n );
        g.leaving_group = g.memory.push_array<uint32>( n );
        g.leaving_place = g.memory.push_array<place_id>( n );
        g.leaving_count = n;
        g.saved = g.removed = 0;
        for( uint32 i = 0; i < n; ++i ) {
          const bool same    = i > 0 && list[i].root == list[i - 1].root;
          g.leaving[i]       = id_of_body( w, list[i].slot );
          g.leaving_group[i] = same ? g.leaving_group[i - 1] : i;
          g.leaving_place[i] = list[i].place;
        }
        scratch.pop( scratch.pos() - mark );
      }

      // Lists of what a call did, in scratch until it is done.
      struct work_lists {
        stored_place *stored;
        done_place   *done;
        uint32        stored_count, done_count;
        body_id       unstored; // the last that couldn't be saved
      };

      // Saves the next of the bodies that leave: up to `most` of one place, or more when they are
      // joined. How many.
      inline uint32 save_next(
        const world &w, cell_grid &g, uint32 most, col::slice<const geometric::named_hull> hulls,
        work_lists &lists, mem::arena_ref out, mem::arena_ref scratch
      ) {
        const uint32 from = g.saved;
        uint32       end  = from;
        while( end < g.leaving_count && g.leaving_place[end] == g.leaving_place[from] ) {
          uint32 next = end + 1;
          while( next < g.leaving_count && g.leaving_group[next] == g.leaving_group[end] ) {
            ++next;
          }
          if( end > from && next - from > most ) {
            break;
          }
          end = next;
        }
        const saved_bodies s = save_bodies(
          w, g.leaving + from, end - from, hulls, out, scratch,
          origin_of( g, g.leaving_place[from] )
        );
        if( s.status == storing_ok ) {
          lists.stored[lists.stored_count++] = stored_place{ g.leaving_place[from], s.bytes };
          g.saved                            = end;
          return end - from;
        }
        // take what is joined to the body that failed off the list, and try again
        uint32 bad = from;
        while( bad < end && g.leaving[bad].slot != s.at.slot ) {
          ++bad;
        }
        lists.unstored     = s.at;
        const uint32 first = g.leaving_group[bad];
        uint32       last  = bad + 1;
        while( last < end && g.leaving_group[last] == first ) {
          ++last;
        }
        const uint32 gone = last - first;
        for( uint32 i = last; i < g.leaving_count; ++i ) {
          g.leaving[i - gone]       = g.leaving[i];
          g.leaving_group[i - gone] = g.leaving_group[i] - gone;
          g.leaving_place[i - gone] = g.leaving_place[i];
        }
        g.leaving_count -= gone;
        return gone;
      }

      // Saves and removes what leaves. How many bodies it still may handle.
      inline uint32 go_on_leaving(
        world &w, cell_grid &g, uint32 left, col::slice<const geometric::named_hull> hulls,
        work_lists &lists, mem::arena_ref out, mem::arena_ref scratch
      ) {
        while( left > 0 && g.saved < g.leaving_count ) {
          const uint32 n = save_next( w, g, left, hulls, lists, out, scratch );
          left -= n < left ? n : left;
        }
        if( g.saved == g.leaving_count && left > 0 ) {
          const uint32 rest = g.leaving_count - g.removed, n = rest < left ? rest : left;
          if( n > 0 ) {
            remove_listed( w, g.leaving + g.removed, n, false, scratch );
          }
          g.removed += n;
          left -= n;
          if( g.removed == g.leaving_count ) {
            g.leaving_count = g.saved = g.removed = 0;
            g.memory.pop( g.memory.pos() - g.mark );
          }
        }
        return left;
      }

      // The next of the blocks that a place's bytes are, by the size it says it has. None when it
      // isn't one.
      inline col::slice<const uint8> block_at( col::slice<const uint8> bytes, usize at ) {
        const usize left = bytes.count - at;
        if( left < header_size ) {
          return col::slice<const uint8>{ nullptr, 0 };
        }
        stored_header    h;
        mem::byte_stream s = mem::read_stream( bytes.data + at, left );
        pass_header( s, h );
        if( h.size < header_size || h.size > left ) {
          return col::slice<const uint8>{ nullptr, 0 };
        }
        return col::slice<const uint8>{ bytes.data + at, usize( h.size ) };
      }

      // What a place's blocks hold, after looking through them all: it comes whole or not at all.
      struct blocks_seen {
        storing_status status;
        uint64         bodies, joints;
      };
      inline blocks_seen check_blocks(
        col::slice<const uint8> bytes, col::slice<const geometric::named_hull> hulls,
        mem::arena_ref scratch
      ) {
        blocks_seen                    seen{ storing_ok, 0, 0 };
        const usize                    mark  = scratch.pos();
        const geometric::hulls_by_name named = geometric::sort_by_name( hulls, scratch );
        for( usize at = 0; at < bytes.count && seen.status == storing_ok; ) {
          const col::slice<const uint8> b = block_at( bytes, at );
          const bytes_seen              l = look_through( b, named );
          seen.status                     = l.status;
          seen.bodies += l.h.bodies;
          seen.joints += l.h.joints;
          at += b.count;
        }
        scratch.pop( scratch.pos() - mark );
        return seen;
      }

      // The given place that is closest to the middle, with everywhere first, or nullptr.
      inline grid_place *next_given( const cell_grid &g ) {
        grid_place *best   = nullptr;
        fp64        best_d = 0;
        for( uint32 i = 0; i < g.place_count; ++i ) {
          grid_place &p = g.places[i];
          if( p.state != place_given ) {
            continue;
          }
          if( p.id == place_everywhere ) {
            return &p;
          }
          const fp64 x = p.id.x - 2.0 * g.middle.at[0], y = p.id.y - 2.0 * g.middle.at[1];
          const fp64 z = p.id.z - 2.0 * g.middle.at[2], d = x * x + y * y + z * z;
          if( best == nullptr || d < best_d ) {
            best   = &p;
            best_d = d;
          }
        }
        return best;
      }

      inline void finish_place(
        cell_grid &g, place_id place, storing_status status, work_lists &lists
      ) {
        const place_result r           = status == storing_ok      ? place_came :
                                         status == storing_damaged ? place_damaged :
                                                                     place_unnamed_hull;
        lists.done[lists.done_count++] = done_place{ place, r };
        place_at( g, place ).state     = place_loaded;
      }

      inline bool has_room( const world &w, uint64 bodies, uint64 joints ) {
        return bodies <= w.body_capacity - w.body_count + w.free_body_count &&
               joints <= w.joint_capacity - w.joint_count + w.free_joint_count;
      }

      // Loads what was given. True when the world is too full for the next place.
      inline bool go_on_loading(
        world &w, cell_grid &g, uint32 left, col::slice<const geometric::named_hull> hulls,
        const contact_options &o, work_lists &lists, mem::arena_ref scratch
      ) {
        for( uint32 i = 0; i < g.place_count && !g.loading; ++i ) { // most have nothing
          if( g.places[i].state == place_given && g.places[i].bytes.count == 0 ) {
            finish_place( g, g.places[i].id, storing_ok, lists );
          }
        }
        while( left > 0 ) {
          if( !g.loading ) {
            const grid_place *p = next_given( g );
            if( p == nullptr ) {
              return false;
            }
            if(
              g.waiting_bodies > 0 && g.waiting == p->id &&
              !has_room( w, g.waiting_bodies, g.waiting_joints )
            ) {
              return true;
            }
            g.waiting_bodies       = 0;
            const blocks_seen seen = check_blocks( p->bytes, hulls, scratch );
            if( seen.status != storing_ok ) {
              finish_place( g, p->id, seen.status, lists );
              continue;
            }
            if( !has_room( w, seen.bodies, seen.joints ) ) {
              g.waiting        = p->id;
              g.waiting_bodies = seen.bodies;
              g.waiting_joints = seen.joints;
              return true;
            }
            g.loading    = true;
            g.in_block   = false;
            g.now        = *p;
            g.next_block = 0;
          }
          if( !g.in_block ) {
            if( g.next_block == g.now.bytes.count ) {
              g.loading = false;
              finish_place( g, g.now.id, storing_ok, lists );
              continue;
            }
            const col::slice<const uint8> b = block_at( g.now.bytes, g.next_block );
            g.mark                          = g.memory.pos();
            g.block = begin_load( b, geometric::sort_by_name( hulls, g.memory ), g.memory );
            const int64 *cell = g.block.origin.cell;
            g.block.origin.at = place_centre( g, place_id{ cell[0], cell[1], cell[2] } );
            g.in_block        = true;
            g.next_block += b.count;
          }
          const uint32 before = g.block.loaded;
          const bool   more   = load_some( w, g.block, left, o, scratch );
          left -= g.block.loaded - before;
          if( !more ) {
            g.in_block = false;
            g.memory.pop( g.memory.pos() - g.mark );
          }
        }
        return false;
      }

      // The middle cell for a focus: the one it is in, once it is far enough out of the last.
      inline grid_cell middle_for( const cell_grid &g, const vec3 &focus ) {
        const fp64 at[3] = { focus.x, focus.y, focus.z };
        const fp64 past  = g.open ? g.options.past : 0;
        grid_cell  c     = g.middle;
        for( uint32 k = 0; k < 3; ++k ) {
          const fp64 off = cell_of( g, at[k] );
          if(
            has_axis( g, k ) && std::fabs( at[k] ) > ( 0.5 + past ) * g.options.side &&
            std::fabs( off ) <= most_off && c.at[k] + int64( off ) <= most_cell &&
            c.at[k] + int64( off ) >= -most_cell
          ) {
            c.at[k] += int64( off );
          }
        }
        return c;
      }

      // What moves the centre of another cell to 0.
      inline vec3 middle_shift( const cell_grid &g, const grid_cell &to ) {
        const fp64 side = g.options.side;
        return vec3(
          fp64( g.middle.at[0] - to.at[0] ) * side, fp64( g.middle.at[1] - to.at[1] ) * side,
          fp64( g.middle.at[2] - to.at[2] ) * side
        );
      }

      // Puts the middle elsewhere, or closes the grid, and lists what then leaves.
      inline void put_middle(
        const world &w, cell_grid &g, const grid_cell &middle, bool open, work_lists &lists,
        mem::arena_ref scratch
      ) {
        g.middle         = middle;
        g.waiting_bodies = 0; // it may be dropped here, and come back with other bytes
        g.open           = open;
        g.emptied        = !open;
        for( uint32 i = 0; i < g.place_count; ++i ) {
          grid_place &p = g.places[i];
          if( p.state != place_absent && !is_round( g, p.id ) ) {
            if( p.state == place_given ) {
              lists.done[lists.done_count++] = done_place{ p.id, place_dropped };
            }
            p.state = place_absent;
          }
        }
        for( uint32 k = 0; k < 3; ++k ) {
          if( has_axis( g, k ) ) {
            const int64 low = middle.at[k] - int64( g.options.around );
            const int64 top = middle.at[k] + int64( g.options.around );
            g.lower.at[k]   = g.lower.at[k] > low ? g.lower.at[k] : low;
            g.upper.at[k]   = g.upper.at[k] < top ? g.upper.at[k] : top;
            g.any_loaded    = g.any_loaded && g.lower.at[k] <= g.upper.at[k];
          }
        }
        g.any_loaded = g.any_loaded && open;
        list_leaving( w, g, scratch );
      }

      // Asks for the places that aren't here.
      inline col::slice<place_id> want_places( cell_grid &g, mem::arena_ref out ) {
        place_id   *wanted = out.push_array<place_id>( g.place_count );
        usize       n      = 0;
        const int64 reach = 2 * int64( g.options.around ) + 1, up = g.options.cubes ? reach : 0;
        const int64 x = 2 * g.middle.at[0], z = 2 * g.middle.at[2];
        const int64 y   = has_axis( g, 1 ) ? 2 * g.middle.at[1] : 0; // as place_of has it
        grid_place &all = place_at( g, place_everywhere );
        if( all.state == place_absent ) {
          all         = grid_place{ place_everywhere, place_wanted, { nullptr, 0 } };
          wanted[n++] = place_everywhere;
        }
        for( int64 i = -reach; i <= reach; ++i ) {
          for( int64 j = -up; j <= up; ++j ) {
            for( int64 k = -reach; k <= reach; ++k ) {
              const place_id id{ x + i, y + j, z + k };
              grid_place    &p = place_at( g, id );
              if( p.state == place_absent ) {
                p           = grid_place{ id, place_wanted, { nullptr, 0 } };
                wanted[n++] = id;
              }
            }
          }
        }
        out.resize_last( wanted, g.place_count * sizeof( place_id ), n * sizeof( place_id ) );
        return col::slice<place_id>{ wanted, n };
      }

      // Whether all of the cells from `a` to `b` are loaded, with the borders round them.
      inline bool all_loaded( const cell_grid &g, const grid_cell &a, const grid_cell &b ) {
        int64 from[3], to[3];
        for( uint32 k = 0; k < 3; ++k ) {
          from[k] = has_axis( g, k ) ? 2 * a.at[k] - 1 : 0;
          to[k]   = has_axis( g, k ) ? 2 * b.at[k] + 1 : 0;
        }
        for( int64 x = from[0]; x <= to[0]; ++x ) {
          for( int64 y = from[1]; y <= to[1]; ++y ) {
            for( int64 z = from[2]; z <= to[2]; ++z ) {
              if( place_at( g, place_id{ x, y, z } ).state != place_loaded ) {
                return false;
              }
            }
          }
        }
        return true;
      }

      // Makes the loaded box as large as the loaded cells allow, a side at a time, and sets
      // w.loaded to it.
      inline void grow_loaded( world &w, cell_grid &g ) {
        const bool ready = g.open && place_at( g, place_everywhere ).state == place_loaded;
        bool       in    = g.any_loaded; // the middle, where the focus is
        for( uint32 k = 0; k < 3; ++k ) {
          in = in && g.middle.at[k] >= g.lower.at[k] && g.middle.at[k] <= g.upper.at[k];
        }
        if( ready && !in && all_loaded( g, g.middle, g.middle ) ) {
          g.any_loaded = true;
          g.lower = g.upper = g.middle;
        }
        bool more = ready && g.any_loaded;
        while( more ) {
          more = false;
          for( uint32 side = 0; side < 6; ++side ) {
            const uint32 k = side >> 1;
            const int64  s = ( side & 1 ) != 0 ? 1 : -1;
            grid_cell    a = g.lower, b = g.upper; // the layer of cells beyond that side
            a.at[k] = b.at[k] = ( s > 0 ? g.upper.at[k] : g.lower.at[k] ) + s;
            const int64 off   = a.at[k] - g.middle.at[k];
            if(
              !has_axis( g, k ) || ( off < 0 ? -off : off ) > int64( g.options.around ) ||
              !all_loaded( g, a, b )
            ) {
              continue;
            }
            ( s > 0 ? g.upper : g.lower ).at[k] += s;
            more = true;
          }
        }
        for( uint32 k = 0; k < 3; ++k ) {
          const bool all      = g.any_loaded && !has_axis( g, k );
          w.loaded.lower.a[k] = all          ? -unbounded :
                                g.any_loaded ? border_of( g, g.lower.at[k], k ) :
                                               unbounded; // nothing is inside
          w.loaded.upper.a[k] = all          ? unbounded :
                                g.any_loaded ? border_of( g, g.upper.at[k] + 1, k ) :
                                               -unbounded;
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
