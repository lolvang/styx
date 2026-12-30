#pragma once

// Internals of queries.inl (namespace styx::physics::helpers, not part of the API).

namespace styx {
  namespace physics {
    namespace helpers {
      // What a search reads of a body, in a world or in a still one.
      struct searched_body {
        const vec3                  &position;
        const quat                  &rotation;
        const geometric::shape_core &core;
        fp64                         bound;
        uint32                       group;
        bool                         used, fixed;
      };

      // What is searched: one of the two is nullptr.
      struct searched_world {
        const world                *moving;
        const still_world          *still;
        const geometric::box_trees *trees; // nullptr when there are none
        uint32                      count; // slots
      };
      inline searched_world search_in( const world &w ) {
        return searched_world{
          &w, nullptr, w.broad.options.enabled ? &w.broad.trees : nullptr, w.body_count
        };
      }
      inline searched_world search_in( const still_world &s ) {
        return searched_world{ nullptr, &s, s.has_trees ? &s.trees : nullptr, s.poses.count };
      }

      inline searched_body body_in( const searched_world &w, uint32 slot ) {
        if( w.moving != nullptr ) {
          const body &b = w.moving->bodies[slot];
          return searched_body{ b.position, b.rotation, b.core,        b.bound,
                                b.group,    b.used,     is_static( b ) };
        }
        const body_pose   &p = w.still->poses.bodies[slot];
        const still_shape &s = w.still->shapes[slot];
        return searched_body{
          p.at.position,     p.at.rotation,         s.core, s.bound, s.group,
          p.generation != 0, !p.moves && !p.asleep,
        };
      }

      inline geometric::shape whole_shape( const searched_body &b ) {
        return geometric::shape{ b.position, b.rotation, b.core };
      }

      // What a search from a shape compares the bodies with.
      struct search_shape {
        const geometric::shape *s; // nullptr when only the bounds count
        vec3                    position;
        fp64                    bound, reach;
        geometric::axis_box     box; // grown by half the reach
        geometric::axis_box     own; // the shape's
      };

      inline search_shape searched( const geometric::shape &s, fp64 reach ) {
        const geometric::axis_box own = box_of( s );
        return search_shape{ &s, s.position, bound_of( s.core ), reach, grown( own, reach / 2 ),
                             own };
      }
      inline search_shape searched( const body &b, fp64 reach ) {
        const geometric::axis_box own = box_of( b );
        return search_shape{ nullptr, b.position, b.bound, reach, grown( own, reach / 2 ), own };
      }

      inline bool passes( const searched_body &b, uint32 slot, const body_filter &f ) {
        const uint32 kind = b.fixed ? body_kinds_static : body_kinds_moving;
        return b.used && ( f.kinds & kind ) != 0 && slot != f.except &&
               ( f.group == 0 || b.group != f.group );
      }

      // Whether the search looks at the body and the bounds let it be within the reach. The
      // spheres come first, as they rule out most.
      inline bool may_reach(
        const search_shape &q, const searched_body &b, uint32 slot, const body_filter &f
      ) {
        return spheres_meet( q.position - b.position, q.bound, b.bound, q.reach ) &&
               passes( b, slot, f ) &&
               boxes_meet( q.box, grown( box_of( b.position, b.rotation, b.core ), q.reach / 2 ) );
      }

      // Whether any of the body's shapes is within the reach.
      inline bool is_within( const geometric::shape &s, const searched_body &b, fp64 reach ) {
        return geometric::gjk_within( s, whole_shape( b ), reach );
      }

      // Adds a slot to a list that is the arena's last block, or empty.
      inline void add_slot( col::slice<uint32> &list, uint32 slot, mem::arena_ref arena ) {
        uint32 *place = arena.push_array<uint32>( 1 );
        *place        = slot;
        list.data     = list.count == 0 ? place : list.data;
        ++list.count;
      }

      // Whether a body at distance d comes before the closest so far.
      inline bool is_closer(
        const geometric::distance_res &d, uint32 slot, const closest_body &than
      ) {
        if( than.slot == no_body ) {
          return true;
        }
        const bool deep = d.status == geometric::gjk_deep;
        if( deep != ( than.d.status == geometric::gjk_deep ) ) {
          return deep;
        }
        return deep || d.distance == than.d.distance ? slot < than.slot :
                                                       d.distance < than.d.distance;
      }

      // Takes the body if it is the closest so far, and then has the search look only at what may
      // be as close.
      inline void try_closest(
        const searched_world &w, uint32 slot, fp64 reach, const body_filter &f, search_shape &q,
        closest_body &best
      ) {
        const searched_body b = body_in( w, slot );
        if( !may_reach( q, b, slot, f ) ) {
          return;
        }
        const geometric::distance_res d =
          geometric::distance_within( *q.s, whole_shape( b ), q.reach );
        if(
          d.status == geometric::gjk_beyond || d.distance > reach || !is_closer( d, slot, best )
        ) {
          return;
        }
        best.slot = slot;
        best.part = d.part_b;
        best.d    = d;
        // the slop is far above the rounding of the bounds
        const fp64 closer = std::fmax( d.distance, 0.0 ) + linear_slop;
        if( closer < q.reach ) {
          q.reach = closer;
          q.box   = grown( q.own, closer / 2 );
        }
      }

      // Goes through a node, the closest boxes first. `at` is the shape's own box.
      inline void find_closest_in_node(
        const searched_world &w, uint32 node, fp64 reach, const body_filter &f,
        const geometric::axis_boxf &at, search_shape &q, closest_body &best
      ) {
        const geometric::box_node &n = w.trees->nodes[node];
        uint32                     child[8];
        fp64                       gap[8]; // squared
        uint32                     count = 0;
        for( uint32 j = 0; j < 8; ++j ) {
          if( n.child[j] == geometric::no_box ) {
            continue;
          }
          fp64 sum = 0;
          for( uint32 k = 0; k < 3; ++k ) {
            const fp64 over  = fp64( n.lower[k][j] ) - at.upper.a[k];
            const fp64 under = fp64( at.lower.a[k] ) - n.upper[k][j];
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
        for( uint32 i = 0; i < count; ++i ) {
          const fp64 most = q.reach + linear_slop;
          if( gap[i] > most * most ) {
            return;
          }
          if( ( child[i] & geometric::box_leaf ) != 0 ) {
            try_closest( w, child[i] & ~geometric::box_leaf, reach, f, q, best );
          } else {
            find_closest_in_node( w, child[i], reach, f, at, q, best );
          }
        }
      }

      // Whether a body met at a time comes before the first so far.
      inline bool is_earlier( fp64 time, uint32 slot, fp64 than_time, uint32 than_slot ) {
        return than_slot == no_body || time < than_time ||
               ( time == than_time && slot < than_slot );
      }

      // Take the body if it is the first that is met so far.
      inline void try_ray(
        const searched_world &w, uint32 slot, const vec3 &from, const vec3 &move,
        const body_filter &f, ray_body &best
      ) {
        const searched_body b = body_in( w, slot );
        if( !passes( b, slot, f ) ) {
          return;
        }
        const geometric::ray_res r = geometric::cast_ray( from, move, whole_shape( b ) );
        if(
          r.status != geometric::cast_missed && is_earlier( r.time, slot, best.hit.time, best.slot )
        ) {
          best = ray_body{ slot, r.part, r };
        }
      }

      inline void try_cast(
        const searched_world &w, uint32 slot, const geometric::shape &s,
        const geometric::shape_motion &m, const body_filter &f, const geometric::cast_options &o,
        cast_body &best
      ) {
        const searched_body b = body_in( w, slot );
        if( !passes( b, slot, f ) ) {
          return;
        }
        const vec3                    none( 0, 0, 0 );
        const geometric::shape_motion still = { none, none, 0 };
        const geometric::cast_res     r     = geometric::cast( s, m, whole_shape( b ), still, o );
        if(
          r.status != geometric::cast_missed && is_earlier( r.time, slot, best.hit.time, best.slot )
        ) {
          best = cast_body{ slot, r.part_b, r };
        }
      }

      struct by_slot {
        bool before( uint32 a, uint32 b ) const { return a < b; }
      };

      // The bodies whose larger boxes meet a box, by slot, as the arena's last block.
      inline geometric::slot_list slots_near(
        const geometric::box_trees &s, const geometric::axis_box &box, body_kinds kinds,
        mem::arena_ref arena
      ) {
        geometric::axis_boxf b = rounded_out( box );
        for( uint32 k = 0; k < 3; ++k ) { // more than the bounds are rounded by
          b.lower.a[k] = geometric::helpers::stepped_down( b.lower.a[k] );
          b.upper.a[k] = -geometric::helpers::stepped_down( -b.upper.a[k] );
        }
        geometric::slot_list found = geometric::no_slots( arena );
        if( ( kinds & body_kinds_static ) != 0 ) {
          find_in_tree( s, 0, b, found );
        }
        if( ( kinds & body_kinds_moving ) != 0 ) {
          find_in_tree( s, 1, b, found );
        }
        algo::quick_sort( found.data, found.count, by_slot() );
        return found;
      }

      // The bodies that may be within the search's reach, by slot, as the arena's last block. The
      // list holds up to twice what it needs and all bodies that are close while it is made.
      inline col::slice<uint32> slots_reached(
        const searched_world &w, const search_shape &q, const body_filter &f, mem::arena_ref arena
      ) {
        if( w.trees != nullptr ) {
          const geometric::slot_list l =
            slots_near( *w.trees, grown( q.box, q.reach / 2 ), f.kinds, arena );
          usize count = 0;
          for( usize i = 0; i < l.count; ++i ) {
            const uint32 slot = l.data[i];
            if( may_reach( q, body_in( w, slot ), slot, f ) ) {
              l.data[count++] = slot;
            }
          }
          arena.resize_last( l.data, l.room * sizeof( uint32 ), count * sizeof( uint32 ) );
          return col::slice<uint32>{ count > 0 ? l.data : nullptr, count };
        }
        col::slice<uint32> found{ nullptr, 0 };
        for( uint32 i = 0; i < w.count; ++i ) {
          if( may_reach( q, body_in( w, i ), i, f ) ) {
            add_slot( found, i, arena );
          }
        }
        return found;
      }

      // ---- The searches of queries.h, in either kind of world ----

      inline col::slice<uint32> all_within(
        const searched_world &w, const geometric::shape &s, fp64 reach, const body_filter &f,
        mem::arena_ref arena
      ) {
        const col::slice<uint32> close = slots_reached( w, searched( s, reach ), f, arena );
        usize                    count = 0;
        for( usize i = 0; i < close.count; ++i ) {
          const uint32 slot = close.data[i];
          if( is_within( s, body_in( w, slot ), std::fmax( reach, 0.0 ) ) ) {
            close.data[count++] = slot;
          }
        }
        arena.pop( ( close.count - count ) * sizeof( uint32 ) );
        return col::slice<uint32>{ close.data, count };
      }

      inline closest_body closest_in(
        const searched_world &w, const geometric::shape &s, fp64 reach, const body_filter &f
      ) {
        search_shape q = searched( s, reach );
        closest_body best;
        best.slot = no_body;
        best.part = 0;
        best.d    = geometric::distance_res{};
        if( w.trees != nullptr ) {
          const geometric::axis_boxf at = geometric::rounded_out( box_of( s, 0 ) );
          for( uint32 tree = 0; tree < 2; ++tree ) {
            const uint32 kind = tree == 0 ? body_kinds_static : body_kinds_moving;
            const uint32 root = w.trees->tree[tree].root;
            if( ( f.kinds & kind ) != 0 && root != geometric::no_box ) {
              find_closest_in_node( w, root, reach, f, at, q, best );
            }
          }
          return best;
        }
        for( uint32 i = 0; i < w.count; ++i ) {
          try_closest( w, i, reach, f, q, best );
        }
        return best;
      }

      inline ray_body first_on_ray(
        const searched_world &w, const vec3 &from, const vec3 &move, const body_filter &f
      ) {
        ray_body best;
        best.slot = no_body;
        best.part = 0;
        best.hit = geometric::ray_res{ geometric::cast_missed, 0, 1, from + move, vec3( 0, 0, 0 ) };
        if( w.trees != nullptr ) {
          const geometric::box_trees &trees = *w.trees;
          // more than a hit is found early by
          const geometric::axis_box box = grown( geometric::axis_box{ from, from }, linear_slop );
          geometric::box_search     q   = search_path( trees, f.kinds, box, move );
          geometric::box_met        m   = next_met( trees, q, 1 );
          for( ; m.slot != geometric::no_box; m = next_met( trees, q, best.hit.time ) ) {
            try_ray( w, m.slot, from, move, f, best );
          }
          return best;
        }
        for( uint32 i = 0; i < w.count; ++i ) {
          try_ray( w, i, from, move, f, best );
        }
        return best;
      }

      inline cast_body first_in_way(
        const searched_world &w, const geometric::shape &s, const geometric::shape_motion &m,
        const body_filter &f, const geometric::cast_options &o
      ) {
        cast_body best;
        best.slot       = no_body;
        best.part       = 0;
        best.hit        = geometric::cast_res{};
        best.hit.status = geometric::cast_missed;
        best.hit.time   = 1;
        if( w.trees != nullptr ) {
          const geometric::box_trees &trees = *w.trees;
          // whichever way it has turned, and as far from it as it touches
          const fp64 more = len( m.turn ) * m.arm + o.touch + linear_slop;

          geometric::box_search q =
            search_path( trees, f.kinds, grown( box_of( s ), more ), m.move );
          geometric::box_met at = next_met( trees, q, 1 );
          for( ; at.slot != geometric::no_box; at = next_met( trees, q, best.hit.time ) ) {
            try_cast( w, at.slot, s, m, f, o, best );
          }
          return best;
        }
        for( uint32 i = 0; i < w.count; ++i ) {
          try_cast( w, i, s, m, f, o, best );
        }
        return best;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
