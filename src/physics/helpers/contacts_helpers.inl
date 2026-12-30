#pragma once
#include <cmath>
#include <new>

#include "motion_helpers.inl"

// Internals of contacts.inl (namespace styx::physics::helpers, not part of the API).

namespace styx {
  namespace physics {
    namespace helpers {
      // The bodies in use as the pair search reads them: arrays padded so that a load of a
      // register's lanes from any of the `count` stays inside, the padding out of everyone's reach.
      struct search_bodies {
        fp64   *x, *y, *z, *bound;
        uint32 *slot; // rising
        uint32  count;
      };

      inline search_bodies gather_bodies( const world &w, mem::arena_ref scratch ) {
        uint32 count = 0;
        for( uint32 i = 0; i < w.body_count; ++i ) {
          count += w.bodies[i].used ? 1 : 0;
        }
        constexpr uint32 padding = uint32( batch::helpers::lanes::width ) - 1;
        search_bodies    s;
        s.x     = scratch.push_array<fp64>( count + padding );
        s.y     = scratch.push_array<fp64>( count + padding );
        s.z     = scratch.push_array<fp64>( count + padding );
        s.bound = scratch.push_array<fp64>( count + padding );
        s.slot  = scratch.push_array<uint32>( count );
        s.count = 0;
        for( uint32 i = 0; i < w.body_count; ++i ) {
          const body &b = w.bodies[i];
          if( b.used ) {
            s.x[s.count]     = b.position.x;
            s.y[s.count]     = b.position.y;
            s.z[s.count]     = b.position.z;
            s.bound[s.count] = b.bound;
            s.slot[s.count]  = i;
            ++s.count;
          }
        }
        for( uint32 i = count; i < count + padding; ++i ) {
          s.x[i]     = 1e150; // its square still fits a double
          s.y[i]     = 0;
          s.z[i]     = 0;
          s.bound[i] = 0;
        }
        return s;
      }

      // One register of bodies, as bits: which of the bodies from j on come within `reach` of body
      // i, compared as the scalar code would: | d |^2 <= ( the bounds' sum + reach )^2.
      STYX_FORCE_INLINE uint32 within_reach(
        const search_bodies &s, const batch::helpers::lanes::reg at[4], fp64 reach, uint32 j
      ) {
        using lanes            = batch::helpers::lanes;
        const lanes::reg dx    = lanes::sub( at[0], lanes::loadu( s.x + j ) );
        const lanes::reg dy    = lanes::sub( at[1], lanes::loadu( s.y + j ) );
        const lanes::reg dz    = lanes::sub( at[2], lanes::loadu( s.z + j ) );
        const lanes::reg bound = lanes::add( at[3], lanes::loadu( s.bound + j ) );
        const lanes::reg most  = lanes::add( bound, lanes::set1( reach ) );
        const lanes::reg d2    = batch::helpers::dot_lanes( dx, dy, dz, dx, dy, dz );
        return ~lanes::bits( lanes::gt( d2, lanes::mul( most, most ) ) ) &
               ( ( 1u << lanes::width ) - 1 );
      }

      // The boxes of the bodies searched, each made when it is first asked for: a body without
      // neighbours needs none.
      struct search_boxes {
        geometric::axis_box *box;
        uint8               *made;
      };

      inline search_boxes no_boxes( uint32 count, mem::arena_ref scratch ) {
        search_boxes s;
        s.box  = scratch.push_array<geometric::axis_box>( count );
        s.made = scratch.push_array_zeroed<uint8>( count );
        return s;
      }

      inline const geometric::axis_box &box_at(
        search_boxes &s, uint32 i, const body &b, fp64 reach
      ) {
        if( !s.made[i] ) {
          s.box[i]  = box_of( b, reach );
          s.made[i] = 1;
        }
        return s.box[i];
      }

      // The room for pairs grown in place to at least `needed`, doubling. A full arena reports it.
      inline usize grow_pairs(
        mem::arena_ref scratch, body_pair *pairs, usize room, usize needed
      ) {
        const usize to = needed > 2 * room ? needed : 2 * room;
        if( !scratch.resize_last( pairs, room * sizeof( body_pair ), to * sizeof( body_pair ) ) ) {
          if( !scratch
                 .resize_last( pairs, room * sizeof( body_pair ), needed * sizeof( body_pair ) ) ) {
            scratch.push_bytes( ( needed - room ) * sizeof( body_pair ), alignof( body_pair ) );
          }
          return needed;
        }
        return to;
      }

      inline bool spheres_meet( const vec3 &d, fp64 bound_a, fp64 bound_b, fp64 reach ) {
        const fp64 most = bound_a + bound_b + reach;
        return !( dot( d, d ) > most * most ); // as within_reach: true for bodies at infinity
      }

      // Whether two bodies, with their boxes, may come within the reach in the time `ahead`, as
      // they move or if one of them is stopped at once: each way of finding pairs asks this last,
      // so that they give the same ones.
      inline bool may_meet(
        const body &a, const geometric::axis_box &box_a, const body &b,
        const geometric::axis_box &box_b, fp64 reach, fp64 ahead
      ) {
        const travel              ta = travel_of( a, ahead ), tb = travel_of( b, ahead );
        const vec3                closing = ta.along - tb.along;
        const fp64                room    = reach + ta.turned + tb.turned;
        const geometric::axis_box ga = grown( box_a, room / 2 ), gb = grown( box_b, room / 2 );
        const vec3                between = a.position - b.position;
        if(
          boxes_meet( swept( ga, closing ), gb ) &&
          spheres_meet( between, a.bound, b.bound, room + len( closing ) )
        ) {
          return true;
        }
        const fp64 la = dot( ta.along, ta.along ), lb = dot( tb.along, tb.along );
        if( la == 0 || lb == 0 ) {
          return false; // one is as good as stopped already
        }
        return ( boxes_meet( swept( ga, ta.along ), gb ) ||
                 boxes_meet( ga, swept( gb, tb.along ) ) ) &&
               spheres_meet( between, a.bound, b.bound, room + std::sqrt( std::fmax( la, lb ) ) );
      }

      // Whether two bodies whose bounding spheres meet may collide at all.
      inline bool may_collide( const world &w, uint32 a, uint32 b ) {
        const body &ba = w.bodies[a], &bb = w.bodies[b];
        if( is_static( ba ) && is_static( bb ) ) {
          return false;
        }
        if( ba.group != 0 && ba.group == bb.group ) {
          return false;
        }
        return !w.joined.contains( styx::helpers::pair_key( a, b ) );
      }

      // Whether one of the two moves.
      inline bool one_moves( const world &w, uint32 a, uint32 b ) {
        return w.bodies[a].inverse_mass != 0 || w.bodies[b].inverse_mass != 0;
      }

      // find_pairs without a broad phase: every body against every other.
      inline col::slice<body_pair> compare_all(
        world &w, fp64 reach, fp64 ahead, mem::arena_ref scratch
      ) {
        drop_idle( w );
        const search_bodies s = gather_bodies( w, scratch );
        for( uint32 i = 0; i < s.count && ahead > 0; ++i ) {
          const travel t = travel_of( w.bodies[s.slot[i]], ahead );
          s.bound[i] += ( len( t.along ) + t.turned ) * ( 1 + 1e-12 );
        }
        const uint32 width = uint32( batch::helpers::lanes::width );
        search_boxes boxes = no_boxes( s.count, scratch );
        // The list is scratch's last block all along, with room for all of the next row's pairs.
        usize      count = 0, room = s.count;
        body_pair *pairs = static_cast<body_pair *>(
          scratch.push_bytes( room * sizeof( body_pair ), alignof( body_pair ) )
        );
        for( uint32 i = 0; i < s.count; ++i ) {
          if( room < count + s.count - i ) {
            room = grow_pairs( scratch, pairs, room, count + s.count );
          }
          const batch::helpers::lanes::reg at[4] =
            { batch::helpers::lanes::set1( s.x[i] ), batch::helpers::lanes::set1( s.y[i] ),
              batch::helpers::lanes::set1( s.z[i] ), batch::helpers::lanes::set1( s.bound[i] ) };
          const uint32 a = s.slot[i];
          for( uint32 j = i + 1; j < s.count; j += width ) {
            uint32 hits = within_reach( s, at, reach, j );
            if( s.count - j < width ) { // a fast body may reach the padding
              hits &= ( 1u << ( s.count - j ) ) - 1;
            }
            while( hits != 0 ) {
              const uint32 k = j + styx::helpers::lowest_bit( hits );
              const uint32 b = s.slot[k];
              hits &= hits - 1;
              if(
                one_moves( w, a, b ) && may_collide( w, a, b ) &&
                may_meet(
                  w.bodies[a], box_at( boxes, i, w.bodies[a], 0 ), w.bodies[b],
                  box_at( boxes, k, w.bodies[b], 0 ), reach, ahead
                )
              ) {
                pairs[count++] = body_pair{ a, b };
              }
            }
          }
        }
        scratch.resize_last( pairs, room * sizeof( body_pair ), count * sizeof( body_pair ) );
        return col::slice<body_pair>{ pairs, count };
      }

      // Asking which of the kept pairs may meet. Each piece puts its own from its first one's place
      // on.
      struct kept_check {
        const world     *w;
        thr::worker     *threads;
        const body_pair *kept;
        body_pair       *pairs;
        uint32           piece;  // how many each takes
        uint32          *counts; // per piece
        fp64             reach, ahead;
      };

      enum kept_pass : uint8 { do_check };

      inline void do_pass( const kept_check &s, kept_pass, uint32 from, uint32 to ) {
        const world &w  = *s.w;
        uint32       at = from;
        for( uint32 i = from; i < to; ++i ) {
          const body_pair q    = s.kept[i];
          const bool      meet = may_meet(
            w.bodies[q.a], w.broad.exact[q.a], w.bodies[q.b], w.broad.exact[q.b], s.reach, s.ahead
          );
          if( meet && may_collide( w, q.a, q.b ) ) {
            s.pairs[at++] = q;
          }
        }
        s.counts[from / s.piece] = at - from;
      }

      // Of the pairs whose larger boxes meet, those that find_pairs gives.
      inline col::slice<body_pair> find_kept_pairs(
        world &w, fp64 reach, fp64 ahead, mem::arena_ref scratch, thr::worker *threads
      ) {
        update_trees( w, reach, ahead, scratch, threads );
        tend_trees( w.broad.trees, scratch, threads );
        const col::slice<body_pair> kept  = bring_pairs_up_to_date( w, scratch, threads );
        const uint32                many  = uint32( kept.count );
        body_pair                  *pairs = scratch.push_array<body_pair>( many );
        if( many == 0 ) {
          return col::slice<body_pair>{ pairs, 0 };
        }
        uint32           counts[64]; // no pool has more threads
        const uint32     most  = threads_for( threads, many, least_checks );
        const uint32     piece = piece_for( many, most );
        const kept_check check = { &w, threads, kept.data, pairs, piece, counts, reach, ahead };
        run_on( most, check, do_check, 0, many );
        usize count = counts[0];
        for( uint32 from = piece; from < many; from += piece ) {
          const uint32 some = counts[from / piece];
          std::memmove( pairs + count, pairs + from, some * sizeof( body_pair ) );
          count += some;
        }
        scratch.resize_last( pairs, many * sizeof( body_pair ), count * sizeof( body_pair ) );
        return col::slice<body_pair>{ pairs, count };
      }

      // The pairs that find_pairs would give more if the bodies in `raised`, above 1 in `up`, were
      // awake: each has one of them and none that already moved, 1 there. Scratch's last block,
      // with more before it.
      inline col::slice<body_pair> pairs_of_raised(
        const world &w, const uint8 *up, col::slice<const uint32> raised, fp64 reach,
        mem::arena_ref scratch
      ) {
        usize               *ends  = scratch.push_array<usize>( raised.count );
        geometric::slot_list found = geometric::no_slots( scratch );
        const bool           trees = w.broad.options.enabled;
        for( usize i = 0; i < raised.count; ++i ) {
          const uint32              slot = raised.data[i];
          const body               &b    = w.bodies[slot];
          const usize               from = found.count;
          const geometric::axis_box box  = trees ? w.broad.exact[slot] : box_of( b, 0 );
          if( trees ) {
            find_in_tree( w.broad.trees, 0, w.broad.trees.items[slot].box, found );
            find_in_tree( w.broad.trees, 1, w.broad.trees.items[slot].box, found );
          }
          usize       kept = from;
          const usize most = trees ? found.count - from : w.body_count;
          for( usize j = 0; j < most; ++j ) {
            const uint32 other = trees ? found.data[from + j] : uint32( j );
            const body  &o     = w.bodies[other];
            if(
              other == slot || !o.used || up[other] == 1 || ( up[other] > 1 && other < slot ) ||
              !may_collide( w, slot, other ) ||
              !may_meet( b, box, o, trees ? w.broad.exact[other] : box_of( o, 0 ), reach, 0 )
            ) {
              continue;
            }
            if( !trees ) {
              found.count = kept;
              make_room( found );
            }
            found.data[kept++] = other;
          }
          found.count = kept;
          ends[i]     = kept;
        }
        body_pair *pairs = scratch.push_array<body_pair>( found.count );
        usize      j     = 0;
        for( usize i = 0; i < raised.count; ++i ) {
          const uint32 slot = raised.data[i];
          for( ; j < ends[i]; ++j ) {
            const uint32 other = found.data[j];
            pairs[j]           = other < slot ? body_pair{ other, slot } : body_pair{ slot, other };
          }
        }
        algo::radix_sort( pairs, found.count, by_slots(), scratch );
        return col::slice<body_pair>{ pairs, found.count };
      }

      inline contact_impulse no_impulse() {
        return contact_impulse{ {}, vec3( 0, 0, 0 ), 0, vec3( 0, 0, 0 ) };
      }

      // What the next search reads of a contact, wherever it lies; all null for none.
      struct old_contact {
        const contact_key                 *key;
        const geometric::manifold_history *history;
        const contact_anchors             *anchors;
        const contact_impulse             *impulse;
        const contact_sleep               *sleep;
      };
      constexpr old_contact no_old_contact = { nullptr, nullptr, nullptr, nullptr, nullptr };
      inline old_contact    old_at( const contact_set &s, uint32 i ) {
        return { s.keys + i, s.histories + i, s.anchors + i, s.impulses + i, s.sleeps + i };
      }
      inline old_contact old_of( const contact_pair &c ) {
        return { &c.key, &c.h, &c.anchors, &c.impulse, &c.sleep };
      }

      // The old point, not taken yet, closest to the new point i and within one slop of it: on
      // both bodies, or on either one. no_point if there is none.
      inline uint8 closest_old_point(
        const contact_anchors &c, uint32 i, const contact_anchors &old, uint32 old_count,
        const bool *taken, bool either
      ) {
        uint8 best   = no_point;
        fp64  best_d = linear_slop * linear_slop;
        for( uint32 j = 0; j < old_count; ++j ) {
          if( taken[j] ) {
            continue;
          }
          const vec3 da = c.local_a[i] - old.local_a[j], db = c.local_b[i] - old.local_b[j];
          const fp64 aa = dot( da, da ), bb = dot( db, db );
          const fp64 d = either ? std::fmin( aa, bb ) : std::fmax( aa, bb );
          if( d <= best_d ) {
            best_d = d;
            best   = uint8( j );
          }
        }
        return best;
      }

      // Which old point each of the new contact's points continues, each old one taken once, and
      // its normal impulse: first the points that stayed where they were on both bodies, then
      // those that stayed on one of them (a box's corner sliding over the ground), and a lone
      // point to a lone point. The friction, at the contact's centre, comes along whole.
      inline void match_points( contact_pair &c, const old_contact &old ) {
        const uint32 count = c.key.count, old_count = old.key->count;
        bool         taken[geometric::manifold_point_room] = {};
        c.impulse.friction                                 = old.impulse->friction;
        c.impulse.twist                                    = old.impulse->twist;
        c.impulse.rolling                                  = old.impulse->rolling;
        for( uint32 pass = 0; pass < 2; ++pass ) {
          for( uint32 i = 0; i < count; ++i ) {
            if( c.key.from_point[i] != no_point ) {
              continue;
            }
            uint8 best =
              closest_old_point( c.anchors, i, *old.anchors, old_count, taken, pass == 1 );
            if( pass == 1 && count == 1 && old_count == 1 ) {
              best = 0;
            }
            if( best != no_point ) {
              taken[best]         = true;
              c.key.from_point[i] = best;
              c.impulse.normal[i] = old.impulse->normal[best];
            }
          }
        }
      }

      template <class T> inline void push_copies( T *&items, contact_set &s, uint32 room ) {
        T *to = s.arena.push_array<T>( room );
        for( uint32 i = 0; i < s.count; ++i ) {
          to[i] = items[i];
        }
        items = to;
      }

      // Has room for n contacts in all. Those there are stay; without any the arrays give their
      // memory back first. Nothing else pushes to the arena.
      inline void make_room( contact_set &s, uint32 n ) {
        if( n <= s.room ) {
          return;
        }
        if( s.count == 0 ) {
          s.arena.pop( s.bytes );
          s.bytes = 0;
        }
        const usize before = s.arena.pos();
        s.room             = n + n / 4;
        push_copies( s.keys, s, s.room );
        push_copies( s.manifolds, s, s.room );
        push_copies( s.histories, s, s.room );
        push_copies( s.anchors, s, s.room );
        push_copies( s.impulses, s, s.room );
        push_copies( s.blows, s, s.room );
        push_copies( s.sleeps, s, s.room );
        s.hits = col::scan_array<contact_hit>( s.arena ); // made anew by each step
        s.hits.reserve( s.room );
        s.bytes += s.arena.pos() - before;
      }

      // Copies of the parts with points, without the places that hold none. Most contacts use four
      // or fewer of the seven, and the search is held back by how much memory it goes through.
      inline void copy_manifold( contact_manifold &to, const contact_manifold &from, uint32 n ) {
        to.normal = from.normal;
        for( uint32 k = 0; k < n; ++k ) {
          to.points[k] = from.points[k];
        }
      }
      inline void copy_anchors( contact_anchors &to, const contact_anchors &from, uint32 n ) {
        to.normal_b = from.normal_b;
        for( uint32 k = 0; k < n; ++k ) {
          to.local_a[k] = from.local_a[k];
          to.local_b[k] = from.local_b[k];
        }
      }
      // It may have more points than the contact, as those out of reach are left out there.
      inline void copy_history(
        geometric::manifold_history &to, const geometric::manifold_history &from
      ) {
        to.count = from.count;
        for( uint32 k = 0; k < from.count; ++k ) {
          to.point_a[k] = from.point_a[k];
          to.point_b[k] = from.point_b[k];
        }
        to.normal_b        = from.normal_b;
        to.found_offset    = from.found_offset;
        to.found_turn      = from.found_turn;
        to.still_frames    = from.still_frames;
        to.refine_depth[0] = from.refine_depth[0];
        to.refine_depth[1] = from.refine_depth[1];
        to.refine_rising   = from.refine_rising;
      }

      inline void copy_contact( contact_pair &to, const contact_pair &from ) {
        to.key = from.key;
        copy_manifold( to.m, from.m, from.key.count );
        copy_history( to.h, from.h );
        copy_anchors( to.anchors, from.anchors, from.key.count );
        to.impulse = from.impulse;
        to.blow    = from.blow;
        to.sleep   = from.sleep;
      }

      // How many contacts ahead of the search their memory is asked for. As the places without
      // points are skipped, the processor doesn't see by itself what comes next.
      constexpr uint32 contacts_ahead = 3;
      // From how many old contacts on: fewer are in the cache already, and asking costs time.
      constexpr uint32 fetch_contacts_from = 1024;

      // Asks for what a search reads of an old contact with n points, to continue it.
      inline void fetch_continued( const contact_set &s, uint32 i, uint32 n ) {
        const geometric::manifold_history &h    = s.histories[i];
        const contact_anchors             &a    = s.anchors[i];
        const char                        *rest = reinterpret_cast<const char *>( &h.normal_b );
        thr::fetch( &h.count, sizeof( h.count ) );
        thr::fetch( h.point_a, n * sizeof( h.point_a[0] ) );
        thr::fetch( h.point_b, n * sizeof( h.point_b[0] ) );
        thr::fetch( rest, usize( reinterpret_cast<const char *>( &h + 1 ) - rest ) );
        thr::fetch( a.local_a, n * sizeof( a.local_a[0] ) );
        thr::fetch( a.local_b, n * sizeof( a.local_b[0] ) );
        thr::fetch( &a.normal_b, sizeof( a.normal_b ) );
        thr::fetch( &s.impulses[i], sizeof( s.impulses[i] ) );
        thr::fetch( &s.sleeps[i], sizeof( s.sleeps[i] ) );
      }

      // Asks for the place that a new contact with n points is put in.
      inline void fetch_place( const contact_set &s, uint32 i, uint32 n ) {
        const contact_manifold &m = s.manifolds[i];
        fetch_continued( s, i, n );
        thr::fetch( &m.normal, sizeof( m.normal ) );
        thr::fetch( m.points, n * sizeof( m.points[0] ) );
        thr::fetch( &s.blows[i], sizeof( s.blows[i] ) );
      }

      // For a search on one thread that has come to `next` in the old contacts and puts one with n
      // points: the threads of a pool gain nothing by it.
      inline void fetch_ahead(
        const contact_set &s, const contact_set &old, uint32 next, uint32 n
      ) {
        const uint32 soon = next + contacts_ahead, place = s.count + contacts_ahead;
        if( soon < old.count ) {
          fetch_continued( old, soon, old.keys[soon].count );
        }
        if( place < s.room ) {
          fetch_place( s, place, n );
        }
      }

      inline void put_contact( contact_set &s, uint32 i, const contact_pair &c ) {
        s.keys[i] = c.key;
        copy_manifold( s.manifolds[i], c.m, c.key.count );
        copy_history( s.histories[i], c.h );
        copy_anchors( s.anchors[i], c.anchors, c.key.count );
        s.impulses[i] = c.impulse;
        s.blows[i]    = c.blow;
        s.sleeps[i]   = c.sleep;
      }

      inline void move_contact( contact_set &s, uint32 to, uint32 from ) {
        s.keys[to] = s.keys[from];
        copy_manifold( s.manifolds[to], s.manifolds[from], s.keys[from].count );
        copy_history( s.histories[to], s.histories[from] );
        copy_anchors( s.anchors[to], s.anchors[from], s.keys[from].count );
        s.impulses[to] = s.impulses[from];
        s.blows[to]    = s.blows[from];
        s.sleeps[to]   = s.sleeps[from];
      }

      // The order of contacts and pairs, by a, then b, then the parts.
      inline bool comes_before( const contact_key &c, const body_parts &p ) {
        return c.a != p.a           ? c.a < p.a :
               c.b != p.b           ? c.b < p.b :
               c.part_a != p.part_a ? c.part_a < p.part_a :
                                      c.part_b < p.part_b;
      }

      // Whether the old contact is between the pair's shapes, and not ones since removed.
      inline bool continues( const world &w, const contact_key &old, const body_parts &p ) {
        return old.a == p.a && old.b == p.b && old.part_a == p.part_a && old.part_b == p.part_b &&
               old.generation_a == w.bodies[p.a].generation &&
               old.generation_b == w.bodies[p.b].generation;
      }

      // contact_blow::closing, from where the points and how fast the bodies are.
      inline void set_closing(
        contact_blow &blow, const contact_manifold &m, uint32 count, const body &ba, const body &bb
      ) {
        for( uint32 k = 0; k < count; ++k ) {
          const geometric::manifold_point &q = m.points[k];
          const vec3 va   = ba.velocity + cross( ba.angular_velocity, q.point_a - ba.position );
          const vec3 vb   = bb.velocity + cross( bb.angular_velocity, q.point_b - bb.position );
          blow.closing[k] = dot( vb - va, m.normal );
        }
      }

      // The manifolds hold overlapping shapes only, and points up to their margin apart. So both
      // shapes grow by half of what the reach is above that margin; the points are moved back to
      // the true surfaces after, and those further apart than the reach dropped.
      struct grown_pair {
        geometric::shape a, b;
        fp64             by; // both together
      };

      inline grown_pair grown_to( const body &a, const body &b, const body_parts &p, fp64 reach ) {
        grown_pair g;
        g.by = std::fmax( reach - contact_margin, 0.0 );
        g.a  = shape_of( a, p.part_a );
        g.b  = shape_of( b, p.part_b );
        g.a.core.radius += g.by / 2;
        g.b.core.radius += g.by / 2;
        return g;
      }

      // The manifold of two grown shapes. With a motion, the contact in it also tells how far apart
      // they are when they have no points but could come together.
      inline geometric::manifold_res manifold_of(
        const grown_pair &g, const geometric::manifold_history *old, const contact_options &o,
        const geometric::contact_motion *motion, mem::arena_ref scratch
      ) {
        geometric::manifold_history h;
        if( old != nullptr ) {
          copy_history( h, *old );
        }
        const vec3              no_direction( 0, 0, 0 );
        geometric::manifold_res m;
        switch( o.kind ) {
          case manifold_kind_face: {
            m = geometric::manifold(
              g.a, g.b, scratch, contact_margin, no_direction, h, o.face, motion
            );
          } break;
          case manifold_kind_cap: {
            m = geometric::cap_manifold(
              g.a, g.b, scratch, contact_margin, no_direction, h, o.cap, motion
            );
          } break;
        }
        return m;
      }

      // The contact of two bodies from the manifold of their grown shapes.
      inline contact_pair contact_from(
        const geometric::manifold_res &m, const grown_pair &g, const body &ba, const body &bb,
        const body_parts &p, fp64 reach
      ) {
        contact_pair c;
        c.key.a            = p.a;
        c.key.b            = p.b;
        c.key.generation_a = ba.generation;
        c.key.generation_b = bb.generation;
        c.key.part_a       = p.part_a;
        c.key.part_b       = p.part_b;
        c.key.from         = no_contact;
        c.key.from_resting = false;
        c.key.count        = 0;
        c.sleep.force      = -1;
        c.sleep.slot       = no_island;
        c.impulse          = no_impulse();
        for( uint32 k = 0; k < geometric::manifold_point_room; ++k ) {
          c.key.from_point[k] = no_point;
          c.blow.given[k]     = 0;
          c.blow.closing[k]   = 0;
        }
        if( m.count == 0 ) {
          return c;
        }
        c.h         = geometric::manifold_history_of( m, g.a, g.b );
        uint32 kept = 0;
        for( uint32 k = 0; k < m.count; ++k ) {
          geometric::manifold_point q = m.points[k];
          q.point_a                   = q.point_a + m.normal * ( g.by / 2 );
          q.point_b                   = q.point_b - m.normal * ( g.by / 2 );
          q.distance += g.by;
          if( q.distance <= reach ) {
            c.m.points[kept++] = q;
          }
        }
        c.key.count        = uint8( kept );
        c.m.normal         = m.normal;
        c.anchors.normal_b = rotate( m.normal, conj( bb.rotation ) );
        for( uint32 k = 0; k < kept; ++k ) {
          const geometric::manifold_point &q = c.m.points[k];
          c.anchors.local_a[k] = rotate( q.point_a - ba.position, conj( ba.rotation ) );
          c.anchors.local_b[k] = rotate( q.point_b - bb.position, conj( bb.rotation ) );
        }
        set_closing( c.blow, c.m, kept, ba, bb );
        return c;
      }

      // The two bodies' contact, with its history from `old` when that isn't null; without points
      // when they are further apart than the reach. Impulses and matches are left empty.
      inline contact_pair contact_between(
        const body &ba, const body &bb, const body_parts &p, const geometric::manifold_history *old,
        const contact_options &o, mem::arena_ref scratch
      ) {
        const grown_pair g = grown_to( ba, bb, p, o.reach );
        return contact_from( manifold_of( g, old, o, nullptr, scratch ), g, ba, bb, p, o.reach );
      }

      inline contact_pair contact_of(
        const world &w, const body_parts &p, const geometric::manifold_history *old,
        const contact_options &o, mem::arena_ref scratch
      ) {
        return contact_between( w.bodies[p.a], w.bodies[p.b], p, old, o, scratch );
      }

      // The parts of two bodies that may come within the reach in the time `ahead`, by their boxes
      // and as may_meet judges bodies: of which one has several. Scratch's last block, with others
      // before it.
      inline col::slice<geometric::part_pair> parts_near(
        const world &w, body_pair p, fp64 reach, fp64 ahead, mem::arena_ref scratch
      ) {
        const body            &a = w.bodies[p.a], &b = w.bodies[p.b];
        const travel           ta = travel_of( a, ahead ), tb = travel_of( b, ahead );
        geometric::parts_reach r;
        r.reach  = reach + ta.turned + tb.turned;
        r.move_a = ta.along;
        r.move_b = tb.along;
        if( a.combined != nullptr && b.combined != nullptr ) {
          return find_part_pairs( placed_parts( a ), placed_parts( b ), r, scratch );
        }
        const bool several_a = a.combined != nullptr;
        if( !several_a ) {
          util::swap( r.move_a, r.move_b );
        }
        const col::slice<uint32> found = find_parts(
          placed_parts( several_a ? a : b ), shape_of( several_a ? b : a ), r, scratch
        );
        geometric::part_pair *pairs = scratch.push_array<geometric::part_pair>( found.count );
        for( usize i = 0; i < found.count; ++i ) {
          const uint32 part = found.data[i];
          pairs[i] = several_a ? geometric::part_pair{ part, 0 } : geometric::part_pair{ 0, part };
        }
        return col::slice<geometric::part_pair>{ pairs, found.count };
      }

      inline bool has_parts( const world &w, body_pair p ) {
        return w.bodies[p.a].combined != nullptr || w.bodies[p.b].combined != nullptr;
      }

      // The shapes of the pairs of bodies that may touch, in the same order: all pairs of theirs
      // where one has several parts. Scratch's last block, with others before it.
      inline col::slice<body_parts> shapes_of_pairs(
        const world &w, col::slice<const body_pair> pairs, fp64 reach, fp64 ahead,
        mem::arena_ref scratch
      ) {
        usize several = 0;
        for( usize i = 0; i < pairs.count; ++i ) {
          several += has_parts( w, pairs.data[i] ) ? 1 : 0;
        }
        using list  = col::slice<geometric::part_pair>;
        list *lists = scratch.push_array<list>( several );
        usize count = pairs.count - several, at = 0;
        for( usize i = 0; i < pairs.count && at < several; ++i ) {
          if( has_parts( w, pairs.data[i] ) ) {
            lists[at] = parts_near( w, pairs.data[i], reach, ahead, scratch );
            count += lists[at++].count;
          }
        }
        body_parts *shapes = scratch.push_array<body_parts>( count );
        usize       n      = 0;
        at                 = 0;
        for( usize i = 0; i < pairs.count; ++i ) {
          const body_pair p = pairs.data[i];
          if( several == 0 || !has_parts( w, p ) ) {
            shapes[n++] = body_parts{ p.a, p.b, 0, 0 };
            continue;
          }
          const list &l = lists[at++];
          for( usize k = 0; k < l.count; ++k ) {
            shapes[n++] = body_parts{ p.a, p.b, uint16( l.data[k].a ), uint16( l.data[k].b ) };
          }
        }
        return col::slice<body_parts>{ shapes, count };
      }

      // The body as it is after t seconds, if it goes on as it moves now.
      inline body body_after( body b, fp64 t ) {
        if( b.inverse_mass > 0 ) {
          b.position = b.position + b.velocity * t;
          b.rotation = rotation_step( b.rotation, b.angular_velocity, t );
        }
        return b;
      }

      // The contact of two bodies that are apart, by the query that found their closest points:
      // `apart`, and those points, are of the bodies' true shapes. They grow to `g`, where they
      // overlap.
      inline contact_pair contact_at(
        const body &ba, const body &bb, const body_parts &p, const grown_pair &g, fp64 apart,
        const vec3 &point_a, const vec3 &point_b, const vec3 &normal, const contact_options &o,
        fp64 reach, mem::arena_ref scratch
      ) {
        geometric::contact_res touching{};
        touching.status    = geometric::contact_shallow;
        touching.converged = true;
        touching.distance  = apart - g.by;
        touching.point_a   = point_a - normal * ( g.by / 2 );
        touching.point_b   = point_b + normal * ( g.by / 2 );
        touching.normal    = normal;
        geometric::manifold_res m;
        switch( o.kind ) {
          case manifold_kind_face: {
            m = geometric::manifold_at( g.a, g.b, scratch, touching, contact_margin, o.face );
          } break;
          case manifold_kind_cap: {
            m = geometric::cap_manifold_at( g.a, g.b, scratch, touching, contact_margin, o.cap );
          } break;
        }
        return contact_from( m, g, ba, bb, p, reach );
      }

      // How the body's part goes on in the time `ahead`, for a cast.
      inline geometric::shape_motion path_of( const body &b, uint32 part, fp64 ahead ) {
        const vec3              none( 0, 0, 0 );
        const bool              moves = b.inverse_mass > 0;
        geometric::shape_motion m;
        m.move = moves ? b.velocity * ahead : none;
        m.turn = moves ? b.angular_velocity * ahead : none;
        if( b.combined != nullptr ) {
          m.arm   = part_arm( b, part );
          m.about = -rotate( b.combined->parts[part].position, b.rotation );
        } else {
          m.arm = std::fmax( b.bound - b.core.radius, 0.0 );
        }
        return m;
      }

      // Whether two bodies that meet in the time `ahead` overlap by no more than the margin at its
      // end. One that slides over the next of several bodies side by side would else catch on its
      // edge, which it is about to pass over; and where it does stop, the next step finds it
      // hardly deeper than bodies rest.
      inline bool grazes(
        const body &ba, const body &bb, const body_parts &p, const contact_options &o, fp64 ahead,
        mem::arena_ref scratch
      ) {
        const grown_pair g =
          grown_to( body_after( ba, ahead ), body_after( bb, ahead ), p, o.reach );
        // the exact shapes: rounded edges would seem to miss where a corner grazes
        const geometric::contact_res end = geometric::contact( g.a, g.b, scratch, 0 );
        return end.status != geometric::contact_separated && end.distance + g.by >= -contact_margin;
      }

      // The contact of a pair further apart than the reach that would first touch in the time
      // `ahead`; without points when it wouldn't, or would overlap by no more than the margin.
      // `normal` is their contact's where they start.
      //
      // The points and the normal are those of where they first come so close that a contact would
      // be found. A normal found where they start instead would hold back bodies that pass by.
      inline contact_pair coming_contact(
        const body &ba, const body &bb, const body_parts &p, const contact_options &o, fp64 ahead,
        const vec3 &normal, mem::arena_ref scratch
      ) {
        contact_pair none;
        none.key.count = 0;
        // a contact is found from this close
        const fp64 room = o.reach - contact_margin;
        if( !( room > 0 ) ) {
          return none;
        }
        geometric::cast_options how;
        how.touch                     = 0.1 * room;
        how.overlap                   = contact_margin;
        const geometric::cast_res met = geometric::cast(
          shape_of( ba, p.part_a ), path_of( ba, p.part_a, ahead ), shape_of( bb, p.part_b ),
          path_of( bb, p.part_b, ahead ), how, normal
        );
        if( met.status != geometric::cast_touches || grazes( ba, bb, p, o, ahead, scratch ) ) {
          return none;
        }
        const body   a = body_after( ba, met.time * ahead ), b = body_after( bb, met.time * ahead );
        contact_pair c = contact_at(
          a, b, p, grown_to( a, b, p, o.reach ), met.distance, met.point_a, met.point_b, met.normal,
          o, o.reach, scratch
        );
        for( uint32 k = 0; k < c.key.count; ++k ) {
          geometric::manifold_point &q = c.m.points[k];
          q.point_a                    = ba.position + rotate( c.anchors.local_a[k], ba.rotation );
          q.point_b                    = bb.position + rotate( c.anchors.local_b[k], bb.rotation );
          q.distance                   = dot( q.point_a - q.point_b, c.m.normal );
        }
        c.anchors.normal_b = rotate( c.m.normal, conj( bb.rotation ) );
        return c;
      }

      // How far apart two moving bodies may be and still get a contact in case one of them is
      // stopped, m. Fast ones that are further apart than this seldom need it, and are many.
      constexpr fp64 stopping_reach = 0.05;

      // How two bodies come together in the time `ahead`, for the query on their grown shapes: as
      // coming_contact and stopping_contact ask, so that a pair whose shapes the query shows to be
      // too far apart has neither.
      inline geometric::contact_motion motion_of(
        const body &a, const body &b, const body_parts &p, const grown_pair &g, fp64 ahead
      ) {
        const travel ta = travel_of( a, p.part_a, ahead ), tb = travel_of( b, p.part_b, ahead );
        const fp64   turned = ta.turned + tb.turned;
        const bool   both   = dot( ta.along, ta.along ) > 0 && dot( tb.along, tb.along ) > 0;
        geometric::contact_motion m;
        m.move_a     = ta.along;
        m.move_b     = tb.along;
        m.room       = turned - contact_margin - g.by; // coming contacts overlap by the margin
        m.stop_room  = turned + contact_margin - g.by;
        m.stop_reach = both ? stopping_reach - g.by : 0;
        return m;
      }

      // The contact of two moving bodies further apart than the reach that would touch in the time
      // `ahead` if one of them were stopped at once; without points when they wouldn't, or are
      // further apart than stopping_reach. `found` is the contact of their grown shapes.
      //
      // Two rows of a pile that fall together don't close on each other. But when the lower one
      // lands, the upper one falls on, and without a contact by then it ends inside the other.
      // While neither is stopped, the contact holds nothing back: a pair whose motion as it is
      // would press on it gets none, as that is for coming_contact to judge.
      inline contact_pair stopping_contact(
        const body &ba, const body &bb, const body_parts &p, const grown_pair &g,
        const geometric::contact_res &found, const contact_options &o, fp64 ahead,
        mem::arena_ref scratch
      ) {
        const travel ta = travel_of( ba, p.part_a, ahead ), tb = travel_of( bb, p.part_b, ahead );
        contact_pair none;
        none.key.count = 0;
        if( dot( ta.along, ta.along ) == 0 || dot( tb.along, tb.along ) == 0 ) {
          return none; // one lies still, so coming_contact has seen all there is
        }
        const vec3 n = found.normal;
        const fp64 distance =
          geometric::distance_along( shape_of( ba, p.part_a ), shape_of( bb, p.part_b ), n );
        const fp64 by_a = -dot( ta.along, n ), by_b = dot( tb.along, n );
        if(
          distance > stopping_reach ||
          std::fmax( by_a, by_b ) + ta.turned + tb.turned + contact_margin <= distance ||
          by_a + by_b >= distance + contact_margin
        ) {
          return none;
        }
        // The same contact, of shapes grown until they overlap by the margin. The query rounds
        // edges, so what it found may be a little further apart than the shapes are.
        const fp64   apart = std::fmax( distance, found.distance + g.by );
        const fp64   reach = apart + 2 * contact_margin;
        const vec3   back  = n * ( g.by / 2 );
        contact_pair c     = contact_at(
          ba, bb, p, grown_to( ba, bb, p, reach ), found.distance + g.by, found.point_a + back,
          found.point_b - back, n, o, reach, scratch
        );
        c.h.count = 0; // it holds points of shapes grown by more than the next search's
        return c;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
