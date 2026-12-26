#pragma once
#include <cmath>
#include <new>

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
        axis_box *box;
        uint8    *made;
      };

      inline search_boxes no_boxes( uint32 count, mem::arena_ref scratch ) {
        search_boxes s;
        s.box  = scratch.push_array<axis_box>( count );
        s.made = scratch.push_array_zeroed<uint8>( count );
        return s;
      }

      inline const axis_box &box_at( search_boxes &s, uint32 i, const body &b, fp64 reach ) {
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

      // Whether two bodies whose bounding spheres meet may collide at all.
      inline bool may_collide( const world &w, uint32 a, uint32 b ) {
        const body &ba = w.bodies[a], &bb = w.bodies[b];
        if( is_static( ba ) && is_static( bb ) ) {
          return false;
        }
        if( ba.group != 0 && ba.group == bb.group ) {
          return false;
        }
        return !w.joined.contains( pair_key( a, b ) );
      }

      // find_pairs without a broad phase: every body against every other.
      inline col::slice<body_pair> compare_all(
        const world &w, fp64 reach, mem::arena_ref scratch
      ) {
        const search_bodies s     = gather_bodies( w, scratch );
        const uint32        width = uint32( batch::helpers::lanes::width );
        search_boxes        boxes = no_boxes( s.count, scratch );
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
            while( hits != 0 ) {
              const uint32 k = j + uint32( col::helpers::lowest_bit( hits ) );
              const uint32 b = s.slot[k];
              hits &= hits - 1;
              if(
                may_collide( w, a, b ) &&
                boxes_meet(
                  box_at( boxes, i, w.bodies[a], reach ), box_at( boxes, k, w.bodies[b], reach )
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

      // Of the pairs whose larger boxes meet, those that find_pairs gives.
      inline col::slice<body_pair> find_kept_pairs( world &w, fp64 reach, mem::arena_ref scratch ) {
        update_trees( w, reach, scratch );
        tend_trees( w.broad, scratch );
        const col::slice<body_pair> kept  = bring_pairs_up_to_date( w, scratch );
        body_pair                  *pairs = scratch.push_array<body_pair>( kept.count );
        usize                       count = 0;
        for( usize i = 0; i < kept.count; ++i ) {
          const body_pair q = kept.data[i];
          if( !boxes_meet(
                grown( w.broad.exact[q.a], reach / 2 ), grown( w.broad.exact[q.b], reach / 2 )
              ) ) {
            continue;
          }
          const body &a = w.bodies[q.a], &b = w.bodies[q.b];
          if(
            spheres_meet( a.position - b.position, a.bound, b.bound, reach ) &&
            may_collide( w, q.a, q.b )
          ) {
            pairs[count++] = q;
          }
        }
        scratch.resize_last( pairs, kept.count * sizeof( body_pair ), count * sizeof( body_pair ) );
        return col::slice<body_pair>{ pairs, count };
      }

      inline contact_impulse no_impulse() {
        return contact_impulse{ {}, vec3( 0, 0, 0 ), 0, vec3( 0, 0, 0 ), {} };
      }

      // The old point, not taken yet, closest to the new point i and within one slop of it: on
      // both bodies, or on either one. no_point if there is none.
      inline uint8 closest_old_point(
        const contact_pair &c, uint32 i, const contact_pair &old, const bool *taken, bool either
      ) {
        uint8 best   = no_point;
        fp64  best_d = linear_slop * linear_slop;
        for( uint32 j = 0; j < old.m.count; ++j ) {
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
      inline void match_points( contact_pair &c, const contact_pair &old ) {
        bool taken[geometric::manifold_point_room] = {};
        c.impulse.friction                         = old.impulse.friction;
        c.impulse.twist                            = old.impulse.twist;
        c.impulse.rolling                          = old.impulse.rolling;
        for( uint32 pass = 0; pass < 2; ++pass ) {
          for( uint32 i = 0; i < c.m.count; ++i ) {
            if( c.from_point[i] != no_point ) {
              continue;
            }
            uint8 best = closest_old_point( c, i, old, taken, pass == 1 );
            if( pass == 1 && c.m.count == 1 && old.m.count == 1 ) {
              best = 0;
            }
            if( best != no_point ) {
              taken[best]         = true;
              c.from_point[i]     = best;
              c.impulse.normal[i] = old.impulse.normal[best];
            }
          }
        }
      }

      // The set without its contacts, their memory given back to its arena.
      inline contact_set emptied( contact_set s ) {
        s.arena.pop( usize( s.count ) * sizeof( contact_pair ) );
        s.count = 0;
        return s;
      }

      // Adds a contact after the others. Nothing else pushes to the arena, so they lie in a row.
      inline void add_contact( contact_set &s, const contact_pair &c ) {
        void         *place = s.arena.push_bytes( sizeof( contact_pair ), alignof( contact_pair ) );
        contact_pair *added = new( place ) contact_pair( c );
        if( s.count == 0 ) {
          s.items = added;
        }
        ++s.count;
      }

      // The order of contacts and pairs, by a, then b.
      inline bool comes_before( const contact_pair &c, body_pair p ) {
        return c.a != p.a ? c.a < p.a : c.b < p.b;
      }

      // Whether the old contact is between the pair's bodies, and not ones since removed.
      inline bool continues( const world &w, const contact_pair &old, body_pair p ) {
        return old.a == p.a && old.b == p.b && old.generation_a == w.bodies[p.a].generation &&
               old.generation_b == w.bodies[p.b].generation;
      }

      // The two bodies' contact, with its history from `old` when that isn't null; without points
      // when they are further apart than the reach. Impulses and matches are left empty.
      inline contact_pair contact_of(
        const world &w, body_pair p, const contact_pair *old, const contact_options &o,
        mem::arena_ref scratch
      ) {
        const body  &ba = w.bodies[p.a], &bb = w.bodies[p.b];
        contact_pair c;
        c.a            = p.a;
        c.b            = p.b;
        c.generation_a = ba.generation;
        c.generation_b = bb.generation;
        c.from         = no_contact;
        c.impulse      = no_impulse();
        for( uint32 k = 0; k < geometric::manifold_point_room; ++k ) {
          c.from_point[k] = no_point;
        }
        // The manifolds hold overlapping shapes only, and points up to their margin apart. So both
        // shapes grow by half of what the reach is above that margin; the points are moved
        // back to the true surfaces after, and those further apart than the reach dropped.
        const fp64       grow = std::fmax( o.reach - contact_margin, 0.0 );
        geometric::shape sa = shape_of( ba ), sb = shape_of( bb );
        sa.core.radius += grow / 2;
        sb.core.radius += grow / 2;
        geometric::manifold_history h;
        if( old != nullptr ) {
          h = old->h;
        }
        const vec3 no_direction( 0, 0, 0 );
        switch( o.kind ) {
          case manifold_kind_face: {
            c.m = geometric::manifold( sa, sb, scratch, contact_margin, no_direction, h, o.face );
          } break;
          case manifold_kind_cap: {
            c.m =
              geometric::cap_manifold( sa, sb, scratch, contact_margin, no_direction, h, o.cap );
          } break;
        }
        geometric::manifold_res &m = c.m;
        if( m.count == 0 ) {
          return c;
        }
        c.h         = geometric::manifold_history_of( m, sa, sb );
        uint32 kept = 0;
        for( uint32 k = 0; k < m.count; ++k ) {
          geometric::manifold_point q = m.points[k];
          q.point_a                   = q.point_a + m.normal * ( grow / 2 );
          q.point_b                   = q.point_b - m.normal * ( grow / 2 );
          q.distance += grow;
          if( q.distance <= o.reach ) {
            m.points[kept++] = q;
          }
        }
        m.count    = kept;
        c.normal_b = rotate( m.normal, conj( bb.rotation ) );
        for( uint32 k = 0; k < m.count; ++k ) {
          c.local_a[k] = rotate( m.points[k].point_a - ba.position, conj( ba.rotation ) );
          c.local_b[k] = rotate( m.points[k].point_b - bb.position, conj( bb.rotation ) );
        }
        return c;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
