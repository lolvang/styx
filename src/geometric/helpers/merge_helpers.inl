#pragma once
#include <cmath>
#include <new>

// Internals of combined.inl (namespace styx::geometric::helpers, not part of the API): one manifold
// for each normal along which two shapes touch, from those of each two of their parts.

namespace styx {
  namespace geometric {
    namespace helpers {
      // ---- Seams ----

      // How two contacts of one body lie to each other: with P along np, and with Q along nq, both
      // towards the body.
      struct seam_sides {
        fp64 along, sine; // nq's part along np, and the sine of the angle between them
        vec3 up;          // along P's surface, away from Q
        vec3 into;        // along Q's surface, into P
      };

      inline seam_sides sides_of( const vec3 &np, const vec3 &nq ) {
        seam_sides r;
        r.along           = dot( np, nq );
        const vec3 across = nq - np * r.along;
        r.sine            = len( across );
        const fp64 by     = r.sine > 1e-9 ? 1 / r.sine : 0;
        r.up              = across * by;
        r.into            = ( nq * r.along - np ) * by;
        return r;
      }

      // Whether a point on P can be covered by Q at all. Normals within 0.8 degrees agree; straight
      // against each other they squeeze the body.
      inline bool may_cover( const seam_sides &s ) { return s.along <= 0.9999 && s.sine >= 1e-9; }

      // Lengths, each well below a part's size.
      struct seam_limits {
        fp64 step;  // how much higher than Q's surface P may be
        fp64 reach; // how far from Q the point may be
        fp64 probe; // how far along a direction the surfaces are looked at
      };

      // Whether Q covers the point `at` on P's surface: it lies on Q or close to it, Q is the
      // nearest surface in the direction in which P pushes, and P doesn't rise above Q there. Q is
      // touched at `touch`, and its box is `box`.
      inline bool is_covered(
        const vec3 &at, const vec3 &touch, const vec3 &np, const vec3 &nq, const seam_sides &s,
        const shape &p, const shape &q, const axis_box &box, const seam_limits &o
      ) {
        // On Q's surface, taken as the plane where it is touched, or close to it?
        const fp64 height = dot( at - touch, nq );
        if( height > o.step || height < -o.reach || !in_box( at, box, o.reach ) ) {
          return false;
        }
        const surface_point on = nearest_surface( at, q );
        if( on.distance > o.reach ) {
          return false;
        }
        // The rest starts from Q's surface, so that a piece slightly higher or lower, or a point
        // down P's side, doesn't matter. A step along a normal that Q has there leads as far from Q
        // as the step is long; along one that leans over Q, less far.
        const vec3 base = on.at + nq * dot( touch - on.at, nq );
        if( nearest_surface( base + np * o.probe, q ).distance > ( 1 - 5e-5 ) * o.probe ) {
          return false;
        }
        // Does P rise above Q there?
        if( nearest_surface( base + s.up * o.probe, p ).distance < 0.25 * s.sine * o.probe ) {
          return false;
        }
        // Is P higher than a step, a little further in? The point may lie down its side.
        const vec3 in_p = at + s.into * ( 0.5 * o.probe ) + nq * ( o.step - height );
        return nearest_surface( in_p, p ).distance > 0;
      }

      // ---- The manifolds of two shapes' parts ----

      // The cosine from which a normal is taken for the same place's as one of last frame's, about
      // 5 degrees: a body may turn that far in a frame.
      constexpr fp64 goes_on = 0.996;

      constexpr uint32 no_way  = 0xFFFFFFFFu; // without points
      constexpr uint32 dropped = 0xFFFFFFFEu;

      // The manifolds that are worked on, and which of the ways that the shapes touch along each
      // has: those with about the same normal as the first of a way have that way.
      struct part_manifolds {
        const shape         *a, *b; // the whole ones
        fp64                 margin;
        const merge_options *o;
        manifold_res        *list; // sorted by their parts
        usize                count;
        uint32              *way;   // per manifold
        uint32              *first; // per way, its first manifold
        uint32               ways;
      };

      inline void find_ways( part_manifolds &m ) {
        const fp64 same = std::cos( m.o->same_normal );
        m.ways          = 0;
        for( usize i = 0; i < m.count; ++i ) {
          if( m.way[i] == dropped ) {
            continue;
          }
          m.way[i] = no_way;
          for( uint32 k = 0; k < m.ways && m.list[i].count > 0 && m.way[i] == no_way; ++k ) {
            m.way[i] = dot( m.list[i].normal, m.list[m.first[k]].normal ) > same ? k : no_way;
          }
          if( m.list[i].count > 0 && m.way[i] == no_way ) {
            m.first[m.ways] = uint32( i );
            m.way[i]        = m.ways++;
          }
        }
      }

      // Lets go of the manifolds of two parts that touch along another way than most do, but lie no
      // deeper along that one than what holds the shapes apart there: it keeps them apart too.
      inline void drop_held( part_manifolds &m, mem::arena_ref scratch ) {
        const usize mark = scratch.pos();
        uint32     *has  = scratch.push_array_zeroed<uint32>( m.ways ); // points not yet led by
        uint8      *led  = scratch.push_array_zeroed<uint8>( m.ways );
        for( usize i = 0; i < m.count; ++i ) {
          if( m.way[i] < m.ways ) {
            has[m.way[i]] += m.list[i].count;
          }
        }
        for( uint32 round = 0; round + 1 < m.ways; ++round ) {
          uint32 lead = no_way;
          for( uint32 k = 0; k < m.ways; ++k ) {
            if( !led[k] && has[k] > 0 && ( lead == no_way || has[k] > has[lead] ) ) {
              lead = k;
            }
          }
          if( lead == no_way ) {
            break;
          }
          led[lead]       = 1;
          const vec3 n    = m.list[m.first[lead]].normal;
          fp64       deep = 0;
          for( usize i = 0; i < m.count; ++i ) {
            for( uint32 k = 0; m.way[i] == lead && k < m.list[i].count; ++k ) {
              deep = std::fmin( deep, m.list[i].points[k].distance );
            }
          }
          for( usize i = 0; i < m.count; ++i ) {
            if( m.way[i] >= m.ways || led[m.way[i]] ) {
              continue;
            }
            const contact_res &c = m.list[i].contact;
            const shape        a = part_of( *m.a, c.part_a ), b = part_of( *m.b, c.part_b );
            if( distance_along( a, b, n ) >= deep - 0.05 * m.margin ) {
              has[m.way[i]] -= m.list[i].count;
              m.way[i] = dropped;
            }
          }
        }
        scratch.pop( scratch.pos() - mark );
      }

      // A manifold as one of the two shapes has it: the other's part, and the normal towards it.
      struct manifold_side {
        uint32 part;
        vec3   normal;
      };

      inline manifold_side side_of( const manifold_res &m, bool of_a ) {
        return of_a ? manifold_side{ m.contact.part_b, m.normal } :
                      manifold_side{ m.contact.part_a, -m.normal };
      }

      // Point k on the other shape's true surface, which the skin lies around.
      inline vec3 point_on_other( const manifold_res &m, bool of_a, uint32 k, fp64 skin ) {
        const vec3 &n = m.normal;
        return of_a ? m.points[k].point_b - n * skin : m.points[k].point_a + n * skin;
      }

      // Per manifold, the one whose part covered its last open point, or no_way: seen from one of
      // the shapes, of the other's parts.
      inline void find_covers(
        const part_manifolds &m, bool of_a, uint32 *cover, mem::arena_ref scratch
      ) {
        const usize mark  = scratch.pos();
        shape       other = of_a ? *m.b : *m.a;
        other.core.radius -= m.o->skin;
        const fp64        probe = m.margin;
        const seam_limits limits =
          { m.o->seam_step * m.margin + 5e-4 * probe, // over the rounding
            m.o->seam_reach * m.margin, probe };
        shape    *parts = scratch.push_array<shape>( m.count ); // per manifold, the other's part
        axis_box *boxes = scratch.push_array<axis_box>( m.count );
        for( usize i = 0; i < m.count; ++i ) {
          parts[i] = part_of( other, side_of( m.list[i], of_a ).part );
          boxes[i] = box_of( parts[i] );
        }
        for( usize i = 0; i < m.count; ++i ) {
          if( m.way[i] >= m.ways ) {
            continue;
          }
          const manifold_side p    = side_of( m.list[i], of_a );
          const uint32        all  = ( 1u << m.list[i].count ) - 1;
          uint32              done = 0;
          for( usize j = 0; j < m.count && cover[i] == no_way; ++j ) {
            const manifold_side q = side_of( m.list[j], of_a );
            if( m.way[j] >= m.ways || m.way[j] == m.way[i] || q.part == p.part ) {
              continue;
            }
            const seam_sides sides = sides_of( p.normal, q.normal );
            if( !may_cover( sides ) ) {
              continue;
            }
            const vec3 touch = point_on_other( m.list[j], of_a, 0, m.o->skin );
            for( uint32 k = 0; k < m.list[i].count; ++k ) {
              if( ( done >> k & 1u ) != 0 ) {
                continue;
              }
              const vec3 at    = point_on_other( m.list[i], of_a, k, m.o->skin );
              const bool under = is_covered(
                at, touch, p.normal, q.normal, sides, parts[i], parts[j], boxes[j], limits
              );
              done |= under ? 1u << k : 0;
            }
            cover[i] = done == all ? uint32( j ) : no_way;
          }
        }
        scratch.pop( scratch.pos() - mark );
      }

      // Gives a manifold another normal; the points on the shape and their distances stay.
      inline void turn_manifold( manifold_res &m, bool of_a, const vec3 &to_shape ) {
        m.normal = of_a ? to_shape : -to_shape;
        for( uint32 k = 0; k < m.count; ++k ) {
          manifold_point &q = m.points[k];
          if( of_a ) {
            q.point_b = q.point_a - to_shape * q.distance;
          } else {
            q.point_a = q.point_b - to_shape * q.distance;
          }
        }
      }

      // Lets go of the manifolds with a part of one shape that another part of it covers. Some can
      // cover each other, in a ring of two or more, as when a ball is right over a seam. Then the
      // first of the ring is kept, with the normal between all of theirs.
      inline void drop_covered( part_manifolds &m, bool of_a, mem::arena_ref scratch ) {
        const usize mark  = scratch.pos();
        uint32     *cover = scratch.push_array<uint32>( m.count );
        uint32     *seen  = scratch.push_array_zeroed<uint32>( m.count );
        for( usize i = 0; i < m.count; ++i ) {
          cover[i] = no_way;
        }
        find_covers( m, of_a, cover, scratch );
        for( usize i = 0; i < m.count; ++i ) {
          const uint32 walk = uint32( i ) + 1;
          uint32       k    = uint32( i );
          while( cover[k] != no_way && seen[k] == 0 ) {
            seen[k] = walk;
            k       = cover[k];
          }
          if( cover[k] == no_way || seen[k] != walk ) {
            continue; // held by one that stays, or seen to on an earlier walk
          }
          uint32 first = k;
          vec3   sum   = side_of( m.list[k], of_a ).normal;
          for( uint32 j = cover[k]; j != k; j = cover[j] ) {
            first = j < first ? j : first;
            sum   = sum + side_of( m.list[j], of_a ).normal;
          }
          const fp64 l = len( sum );
          if( l > 0.1 ) {
            turn_manifold( m.list[first], of_a, sum / l );
          }
          cover[first] = no_way;
        }
        for( usize i = 0; i < m.count; ++i ) {
          m.way[i] = cover[i] != no_way ? dropped : m.way[i];
        }
        scratch.pop( scratch.pos() - mark );
      }

      // How far something reaches along the four diagonals of a plane's two axes, and what does.
      struct four_corners {
        fp64  most[4];
        usize at[4];
      };

      inline four_corners no_corners() {
        four_corners r;
        for( uint32 k = 0; k < 4; ++k ) {
          r.most[k] = -1e300;
          r.at[k]   = 0;
        }
        return r;
      }

      // Adds the box between the lower and the upper corner, item i, where it reaches further.
      inline void reach_to(
        four_corners &r, fp64 low_x, fp64 low_y, fp64 high_x, fp64 high_y, usize i
      ) {
        const fp64 ends[4] = { high_x + high_y, high_y - low_x, -low_x - low_y, high_x - low_y };
        for( uint32 k = 0; k < 4; ++k ) {
          if( ends[k] > r.most[k] ) {
            r.most[k] = ends[k];
            r.at[k]   = i;
          }
        }
      }

      // Last frame's manifold along about the same normal, or null.
      inline const manifold_history *history_along(
        const part_manifolds &m, col::slice<const manifold_history> last, const vec3 &n
      ) {
        const manifold_history *best = nullptr;
        fp64                    most = goes_on;
        for( usize i = 0; i < last.count; ++i ) {
          const manifold_history &h = last.data[i];
          if( h.count == 0 ) {
            continue;
          }
          const fp64 along = dot( rotate( h.normal_b, part_of( *m.b, h.part_b ).rotation ), n );
          if( along > most ) {
            most = along;
            best = &h;
          }
        }
        return best;
      }

      // The points again, for the choice of the deepest: of those that are about as deep the ones
      // further out are given as deeper. It would else be any of the many points of a flat side,
      // and one amid the others leaves only three for the shape to stand on.
      inline const manifold_point *outer_deeper(
        const manifold_point *pts, uint32 count, fp64 slack, mem::arena_ref scratch
      ) {
        manifold_point *r = scratch.push_array<manifold_point>( count );
        vec3            sum( 0, 0, 0 );
        fp64            lowest = 1e300, most = 0;
        for( uint32 k = 0; k < count; ++k ) {
          r[k]   = pts[k];
          sum    = sum + pts[k].point_b;
          lowest = std::fmin( lowest, pts[k].distance );
        }
        const vec3 middle = sum / count;
        for( uint32 k = 0; k < count; ++k ) {
          most = std::fmax( most, len( pts[k].point_b - middle ) );
        }
        for( uint32 k = 0; k < count && most > 0; ++k ) {
          if( pts[k].distance <= lowest + slack ) { // by more than last frame's are favoured
            r[k].distance = lowest - 2 * slack * ( len( pts[k].point_b - middle ) / most );
          }
        }
        return r;
      }

      // One manifold of all those that touch along the way: the first's, with at most four of the
      // points of all of them.
      inline manifold_res merge_way(
        const part_manifolds &m, uint32 way, col::slice<const manifold_history> last,
        mem::arena_ref scratch
      ) {
        manifold_res r       = m.list[m.first[way]];
        usize        members = 0;
        uint32       count   = 0;
        vec3         sum( 0, 0, 0 );
        for( usize i = m.first[way]; i < m.count; ++i ) {
          if( m.way[i] == way ) {
            ++members;
            count += m.list[i].count;
            sum = sum + m.list[i].normal;
          }
        }
        if( members == 1 ) {
          return r;
        }
        const usize     mark = scratch.pos();
        manifold_point *pts  = scratch.push_array<manifold_point>( count );
        r.normal             = norm( sum );
        count                = 0;
        for( usize i = m.first[way]; i < m.count; ++i ) {
          const manifold_res &from = m.list[i];
          if( m.way[i] != way ) {
            continue;
          }
          for( uint32 k = 0; k < from.count; ++k ) {
            pts[count++] = from.points[k];
          }
          for( uint32 k = 0; k < 2; ++k ) {
            r.refine_depth[k] =
              r.refine_depth[k] > from.refine_depth[k] ? r.refine_depth[k] : from.refine_depth[k];
          }
          r.refine_rising = r.refine_rising || from.refine_rising;
        }
        uint32 pick[4] = { 0, 1, 2, 3 };
        r.count        = count < 4 ? count : 4;
        if( count > 4 ) {
          const manifold_history *h   = history_along( m, last, r.normal );
          const bool             *old = nullptr;
          if( h != nullptr ) {
            old = old_candidates(
              pts, count, part_of( *m.a, h->part_a ), part_of( *m.b, h->part_b ), *h,
              0.5 * m.margin, scratch
            );
          }
          const fp64 slack = 0.02 * m.margin;
          r.count          = reduce(
            outer_deeper( pts, count, slack, scratch ), count, r.normal, pick, far_pick_distance,
            old, m.o->pick_keep, slack
          );
        }
        uint32 deepest = 0;
        for( uint32 k = 0; k < r.count; ++k ) {
          r.points[k] = pts[pick[k]];
          deepest     = r.points[k].distance < r.points[deepest].distance ? k : deepest;
        }
        r.contact.normal   = r.normal;
        r.contact.distance = r.points[deepest].distance;
        r.contact.point_a  = r.points[deepest].point_a;
        r.contact.point_b  = r.points[deepest].point_b;
        r.still_frames     = 0;
        scratch.pop( scratch.pos() - mark );
        return r;
      }

      inline part_manifolds to_merge(
        const shape &a, const shape &b, fp64 margin, const merge_options &o, manifold_res *list,
        usize count, mem::arena_ref scratch
      ) {
        part_manifolds m = { &a, &b, margin, &o, list, count, nullptr, nullptr, 0 };
        m.way            = scratch.push_array_zeroed<uint32>( count );
        m.first          = scratch.push_array<uint32>( count );
        find_ways( m );
        return m;
      }

      // Takes out the manifolds of two shapes' parts that aren't needed: those of parts that others
      // hold apart, and those of seams. Those without points stay: which of them will touch, and
      // from which side, isn't known yet. How many are left, in the same order.
      inline usize drop_unneeded(
        const shape &a, const shape &b, fp64 margin, const merge_options &o, manifold_res *list,
        usize count, mem::arena_ref scratch
      ) {
        if( count < 2 ) {
          return count;
        }
        const usize    mark = scratch.pos();
        part_manifolds m    = to_merge( a, b, margin, o, list, count, scratch );
        if( m.ways > 1 ) {
          drop_held( m, scratch );
          if( is_combined( b.core ) ) {
            drop_covered( m, true, scratch );
          }
          if( is_combined( a.core ) ) {
            drop_covered( m, false, scratch );
          }
        }
        usize kept = 0;
        for( usize i = 0; i < count; ++i ) {
          if( m.way[i] == dropped ) {
            continue;
          }
          if( kept != i ) {
            list[kept] = list[i];
          }
          ++kept;
        }
        scratch.pop( scratch.pos() - mark );
        return kept;
      }

      // Makes one manifold for each normal of what drop_unneeded left, in place. How many there are
      // then, sorted by the parts that each names, with those without points. `last` is what was
      // made of last frame's.
      inline usize merge_manifolds(
        const shape &a, const shape &b, fp64 margin, const merge_options &o, manifold_res *list,
        usize count, col::slice<const manifold_history> last, mem::arena_ref scratch
      ) {
        if( count < 2 ) {
          return count;
        }
        const usize          mark = scratch.pos();
        const part_manifolds m    = to_merge( a, b, margin, o, list, count, scratch );
        usize                kept = 0;
        for( usize i = 0; i < count; ++i ) {
          if( m.way[i] == no_way ) {
            if( kept != i ) {
              list[kept] = list[i];
            }
            ++kept;
          } else if( m.first[m.way[i]] == i ) {
            // it reads only from i on
            list[kept++] = merge_way( m, m.way[i], last, scratch );
          }
        }
        scratch.pop( scratch.pos() - mark );
        return kept;
      }

      // Last frame's manifolds again, when the shapes have hardly moved in each other's space since
      // they were found: without looking at a part. Null, and nothing taken, when they have, or
      // when the motion is enough for parts that don't touch to come together.
      inline manifold_res *still_manifolds(
        const shape &a, const shape &b, fp64 margin, col::slice<const manifold_history> last,
        fp64 move, fp64 angle, uint32 limit, const contact_motion *motion, mem::arena_ref arena
      ) {
        const bool meets =
          motion != nullptr && len( motion->move_a - motion->move_b ) + motion->room > 0;
        if( last.count == 0 || meets ) {
          return nullptr;
        }
        manifold_res *list = arena.push_array<manifold_res>( last.count );
        for( usize i = 0; i < last.count; ++i ) {
          const manifold_history &h  = last.data[i];
          const shape             pa = part_of( a, h.part_a ), pb = part_of( b, h.part_b );
          // made where it lies: assigned, its kilobyte would be copied
          new( list + i ) manifold_res( still_points( pa, pb, margin, h, move, angle, limit ) );
          if( list[i].count == 0 ) {
            arena.pop( last.count * sizeof( manifold_res ) );
            return nullptr;
          }
          list[i].contact.part_a = h.part_a;
          list[i].contact.part_b = h.part_b;
        }
        return list;
      }

      // What the parts' own manifolds go on from when last frame's were merged: how deep split
      // faces had to grow. The points and the normals are of several parts.
      inline manifold_history merged_history( col::slice<const manifold_history> last ) {
        manifold_history h;
        for( usize i = 0; i < last.count; ++i ) {
          for( uint32 k = 0; k < 2; ++k ) {
            const uint8 depth = last.data[i].refine_depth[k];
            h.refine_depth[k] = depth > h.refine_depth[k] ? depth : h.refine_depth[k];
          }
        }
        return h;
      }

      // What manifold() was asked, or cap_manifold() when it is `cap` that isn't null.
      struct manifold_question {
        const shape                       *a, *b;
        fp64                               margin;
        vec3                               direction;
        col::slice<const manifold_history> last;
        const manifold_options            *face;
        const cap_manifold_options        *cap;
        const contact_motion              *motion;
      };

      // The manifold of two parts. It is a kilobyte: make it where it is to lie.
      inline manifold_res ask_parts(
        const manifold_question &q, const part_pair &p, const manifold_history &h,
        mem::arena_ref arena
      ) {
        const shape  a = part_of( *q.a, p.a ), b = part_of( *q.b, p.b );
        manifold_res m =
          q.cap != nullptr ?
            convex_cap_manifold( a, b, arena, q.margin, q.direction, h, *q.cap, q.motion ) :
            convex_manifold( a, b, arena, q.margin, q.direction, h, *q.face, q.motion );
        m.contact.part_a = uint16( p.a );
        m.contact.part_b = uint16( p.b );
        return m;
      }

      // Whether a manifold is for the list: it has points, or its contact is.
      inline bool is_listed( const manifold_res &m, const contact_motion *motion ) {
        return m.count > 0 || is_told( m.contact, motion );
      }

      // ---- Asking only the outer parts ----

      // How far a part, or where two of them lie over each other, reaches along three axes.
      struct part_span {
        fp64 low[3], high[3];
      };

      inline part_span span_of( const shape &s, const vec3 axis[3] ) {
        part_span r;
        for( uint32 k = 0; k < 3; ++k ) {
          r.low[k]  = dot( support( s, -axis[k] ), axis[k] );
          r.high[k] = dot( support( s, axis[k] ), axis[k] );
        }
        return r;
      }

      // The four points found so far that reach furthest along the diagonals.
      struct outer_points {
        fp64   most[4], x[4], y[4];
        uint32 count; // that were added
      };

      inline void add_outer( outer_points &r, fp64 x, fp64 y ) {
        const fp64 ends[4] = { x + y, y - x, -x - y, x - y };
        for( uint32 k = 0; k < 4; ++k ) {
          if( r.count == 0 || ends[k] > r.most[k] ) {
            r.most[k] = ends[k];
            r.x[k]    = x;
            r.y[k]    = y;
          }
        }
        ++r.count;
      }

      // Whether they have the rectangle that the span covers along the first two axes between them,
      // or no further out than `room` (0 or more).
      inline bool lies_within( const outer_points &r, const part_span &e, fp64 room ) {
        for( uint32 k = 0; k < 4; ++k ) {
          const uint32 next = ( k + 1 ) & 3;
          const fp64   ex = r.x[next] - r.x[k], ey = r.y[next] - r.y[k];
          // the rectangle's corner furthest out over this side, and how far out it is, negative
          // there, times the side's length
          const fp64 x   = ey > 0 ? e.high[0] : e.low[0];
          const fp64 y   = ex > 0 ? e.low[1] : e.high[1];
          const fp64 out = ex * ( y - r.y[k] ) - ey * ( x - r.x[k] );
          const fp64 ll  = ex * ex + ey * ey;
          if( ll > 1e-18 && out < 0 && out * out > room * room * ll ) {
            return false;
          }
        }
        return r.count > 0;
      }

      enum pair_state : uint8 {
        pair_open  = 0,
        pair_asked = 1, // and nothing found
        pair_found = 2, // its manifold is in the list
        pair_out   = 3, // needn't be asked
      };

      // Two shapes that touched along one normal in the last frame, n.
      struct outer_search {
        const manifold_question *q;
        col::slice<part_pair>    pairs;
        const part_span         *over;  // per pair; along n, how far apart it is and nothing
        uint8                   *state; // per pair
        manifold_history         none;
        vec3                     axis[3]; // the last is n
        fp64                     same;    // the cosine from which a normal is n
        manifold_res            *list;    // per pair, its manifold once one is found
        uint32                  *found;   // the pairs with a manifold, in the order they were asked
        usize                    count;   // of them
        outer_points             held;    // the points along n
        fp64                     deep;    // their deepest
      };

      inline void ask_pair( outer_search &s, usize i, mem::arena_ref arena ) {
        const manifold_res *m =
          new( s.list + i ) manifold_res( ask_parts( *s.q, s.pairs.data[i], s.none, arena ) );
        const bool any = is_listed( *m, s.q->motion );
        s.state[i]     = any ? pair_found : pair_asked;
        if( !any ) {
          return;
        }
        s.found[s.count++] = uint32( i );
        if( m->count > 0 && dot( m->normal, s.axis[2] ) > s.same ) {
          for( uint32 k = 0; k < m->count; ++k ) {
            const vec3 &p = m->points[k].point_b;
            add_outer( s.held, dot( p, s.axis[0] ), dot( p, s.axis[1] ) );
            s.deep = std::fmin( s.deep, m->points[k].distance );
          }
        }
      }

      // Whether what was found holds the pair's parts apart too: they lie no deeper along n, and
      // where they lie over each other is within it.
      inline bool is_inner( const outer_search &s, const part_span &e ) {
        if(
          s.held.count == 0 || e.low[2] < s.deep - 0.05 * s.q->margin || e.low[0] > e.high[0] ||
          e.low[1] > e.high[1]
        ) {
          return false;
        }
        const fp64 wide =
          std::fmax( s.held.most[0] + s.held.most[2], s.held.most[1] + s.held.most[3] );
        const fp64 room = 0.025 * wide + 0.1 * s.q->margin;
        return lies_within( s.held, e, room );
      }

      // Asks also the pairs beside a point of a pair's manifold, as their parts may cover it.
      inline void ask_beside( outer_search &s, uint32 pair, mem::arena_ref arena ) {
        const manifold_res &r    = s.list[pair];
        const fp64          room = 3 * s.q->margin;
        for( usize i = 0; i < s.pairs.count; ++i ) {
          const part_span &e = s.over[i];
          for( uint32 k = 0; k < r.count && s.state[i] == pair_open; ++k ) {
            const vec3 &p = r.points[k].point_b;
            const fp64  x = dot( p, s.axis[0] ), y = dot( p, s.axis[1] );
            if(
              x > e.low[0] - room && x < e.high[0] + room && y > e.low[1] - room &&
              y < e.high[1] + room
            ) {
              ask_pair( s, i, arena );
            }
          }
        }
      }

      // Along how many normals the shapes touched in the last frame, and the first of them.
      struct last_ways {
        uint32 count;
        vec3   normal, along; // and one across it, towards the first manifold's furthest point
      };

      inline last_ways ways_of_last( const manifold_question &q, const merge_options &o ) {
        last_ways  r    = { 0, vec3( 0, 0, 0 ), vec3( 0, 0, 0 ) };
        fp64       most = 1e-8;
        const fp64 same = std::cos( o.same_normal );
        for( usize i = 0; i < q.last.count; ++i ) {
          const manifold_history &h    = q.last.data[i];
          const quat              turn = part_of( *q.b, h.part_b ).rotation;
          const vec3              n    = rotate( h.normal_b, turn );
          if( r.count > 0 ) {
            r.count += dot( n, r.normal ) > same ? 0 : 1;
            continue;
          }
          r.count  = 1;
          r.normal = n;
          r.along  = epa_perpendicular( n );
          for( uint32 k = 1; k < h.count; ++k ) {
            const vec3 to     = rotate( h.point_b[k] - h.point_b[0], turn );
            const vec3 across = to - n * dot( to, n );
            const fp64 l      = dot( across, across );
            if( l > most ) {
              most    = l;
              r.along = across / std::sqrt( l );
            }
          }
        }
        return r;
      }

      // The manifolds of two shapes' parts that touched along one normal in the last frame, and
      // most often do still. Of the parts that lie on each other only the outermost are asked, and
      // those that reach further out or deeper than what is found then. When a normal is another
      // after all, the parts around it are too.
      inline usize ask_outer(
        const manifold_question &q, const last_ways &ways, const merge_options &o,
        col::slice<part_pair> pairs, manifold_res *list, mem::arena_ref arena
      ) {
        outer_search s;
        s.q                  = &q;
        s.pairs              = pairs;
        s.none               = merged_history( q.last );
        s.axis[0]            = ways.along;
        s.axis[1]            = cross( ways.normal, ways.along );
        s.axis[2]            = ways.normal;
        s.same               = std::cos( o.same_normal );
        s.list               = list;
        s.count              = 0;
        s.held               = {};
        s.deep               = 0;
        const uint32 count_a = part_count( q.a->core ), count_b = part_count( q.b->core );
        part_span   *of_a = arena.push_array<part_span>( count_a );
        part_span   *of_b = arena.push_array<part_span>( count_b );
        uint8       *has  = arena.push_array_zeroed<uint8>( usize( count_a ) + count_b );
        part_span   *over = arena.push_array<part_span>( pairs.count );
        s.over            = over;
        s.state           = arena.push_array_zeroed<uint8>( pairs.count );
        s.found           = arena.push_array<uint32>( pairs.count );
        fp64 room         = q.margin; // how far apart along n parts may be to be told of
        if( q.motion != nullptr ) {
          const contact_motion &m = *q.motion;
          room +=
            std::fmax( std::fmax( m.room, m.stop_room ), 0.0 ) +
            std::fmax(
              std::fabs( dot( m.move_a - m.move_b, ways.normal ) ),
              std::fmax(
                std::fabs( dot( m.move_a, ways.normal ) ), std::fabs( dot( m.move_b, ways.normal ) )
              )
            );
        }
        four_corners near_by = no_corners();
        for( uint32 k = 0; k < 4; ++k ) {
          near_by.at[k] = pairs.count;
        }
        for( usize i = 0; i < pairs.count; ++i ) {
          const part_pair &p = pairs.data[i];
          if( !has[p.a] ) {
            has[p.a]  = 1;
            of_a[p.a] = span_of( part_of( *q.a, p.a ), s.axis );
          }
          if( !has[count_a + p.b] ) {
            has[count_a + p.b] = 1;
            of_b[p.b]          = span_of( part_of( *q.b, p.b ), s.axis );
          }
          const part_span &a = of_a[p.a], &b = of_b[p.b];
          part_span       &e = over[i];
          for( uint32 k = 0; k < 2; ++k ) {
            e.low[k]  = std::fmax( a.low[k], b.low[k] );
            e.high[k] = std::fmin( a.high[k], b.high[k] );
          }
          e.low[2] = e.high[2] = a.low[2] - b.high[2];
          if( e.low[2] > room ) {
            s.state[i] = pair_out;
          } else if( e.low[2] <= q.margin && e.low[0] <= e.high[0] && e.low[1] <= e.high[1] ) {
            reach_to( near_by, e.low[0], e.low[1], e.high[0], e.high[1], i );
          }
        }
        for( uint32 k = 0; k < 4; ++k ) {
          const usize i = near_by.at[k];
          if( i < pairs.count && s.state[i] == pair_open ) {
            ask_pair( s, i, arena );
          }
        }
        for( usize i = 0; i < pairs.count; ++i ) {
          if( s.state[i] == pair_open && !is_inner( s, over[i] ) ) {
            ask_pair( s, i, arena );
          }
        }
        const usize asked = s.count;
        for( usize k = 0; k < asked; ++k ) {
          const uint32        i     = s.found[k];
          const manifold_res &m     = list[i];
          const bool          other = m.count > 0 && dot( m.normal, ways.normal ) <= s.same;
          if( other && ( s.held.count == 0 || over[i].low[2] < s.deep - 0.05 * q.margin ) ) {
            ask_beside( s, i, arena );
          }
        }
        // the pairs are sorted by their parts, and so are the manifolds once moved together
        usize n = 0;
        for( usize i = 0; i < pairs.count; ++i ) {
          if( s.state[i] == pair_found ) {
            if( n != i ) {
              list[n] = list[i];
            }
            ++n;
          }
        }
        return n;
      }

      // The manifolds of two shapes' parts before they are put together, or with `merged` already
      // those that manifold() gives.
      struct found_manifolds {
        manifold_res *list;
        usize         count;
        bool          merged;
      };

      // For shapes of which one or both are combined. The list is the arena's last block.
      inline found_manifolds manifolds_to_merge(
        const manifold_question &q, const merge_options &o, mem::arena_ref arena
      ) {
        manifold_res *same = still_manifolds(
          *q.a, *q.b, q.margin, q.last, q.cap != nullptr ? q.cap->still_move : q.face->still_move,
          q.cap != nullptr ? q.cap->still_angle : q.face->still_angle,
          q.cap != nullptr ? q.cap->still_limit : q.face->still_limit, q.motion, arena
        );
        if( same != nullptr ) {
          return found_manifolds{ same, q.last.count, true };
        }
        const col::slice<part_pair> pairs = parts_to_ask( *q.a, *q.b, q.margin, q.motion, arena );
        manifold_res               *list  = arena.push_array<manifold_res>( pairs.count );
        const usize                 mark  = arena.pos();
        const last_ways             ways  = ways_of_last( q, o );
        usize                       n     = 0;
        if( ways.count == 1 && pairs.count > 4 ) {
          n = ask_outer( q, ways, o, pairs, list, arena );
        } else {
          const manifold_history none = merged_history( q.last );
          for( usize i = 0; i < pairs.count; ++i ) {
            new( list + n ) manifold_res( ask_parts( q, pairs.data[i], none, arena ) );
            n += is_listed( list[n], q.motion ) ? 1 : 0;
          }
        }
        n = drop_unneeded( *q.a, *q.b, q.margin, o, list, n, arena );
        arena.pop( arena.pos() - mark );
        arena.resize_last( list, pairs.count * sizeof( manifold_res ), n * sizeof( manifold_res ) );
        return found_manifolds{ list, n, false };
      }

      inline col::slice<manifold_res> manifolds_of(
        const manifold_question &q, mem::arena_ref arena
      ) {
        const merge_options &o = q.cap != nullptr ? q.cap->merged : q.face->merged;
        if( o.enabled && ( is_combined( q.a->core ) || is_combined( q.b->core ) ) ) {
          const found_manifolds f = manifolds_to_merge( q, o, arena );
          if( f.merged ) {
            return col::slice<manifold_res>{ f.list, f.count };
          }
          const usize n =
            merge_manifolds( *q.a, *q.b, q.margin, o, f.list, f.count, q.last, arena );
          arena.resize_last( f.list, f.count * sizeof( manifold_res ), n * sizeof( manifold_res ) );
          return col::slice<manifold_res>{ f.list, n };
        }
        const col::slice<part_pair> pairs = parts_to_ask( *q.a, *q.b, q.margin, q.motion, arena );
        const manifold_history      none;
        manifold_res               *list = arena.push_array<manifold_res>( pairs.count );
        usize                       n = 0, at = 0;
        for( usize i = 0; i < pairs.count; ++i ) {
          const part_pair &p        = pairs.data[i];
          at                        = find_history( q.last, p, at );
          const manifold_history &h = is_history_of( q.last, p, at ) ? q.last.data[at] : none;
          new( list + n ) manifold_res( ask_parts( q, p, h, arena ) );
          n += is_listed( list[n], q.motion ) ? 1 : 0;
        }
        arena.resize_last( list, pairs.count * sizeof( manifold_res ), n * sizeof( manifold_res ) );
        return col::slice<manifold_res>{ list, n };
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
