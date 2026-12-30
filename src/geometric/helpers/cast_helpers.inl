#pragma once
#include "gjk_helpers.inl"

// Internals of cast.inl (namespace styx::geometric::helpers, not part of the API).

namespace styx {
  namespace geometric {
    namespace helpers {
      // A turn about its own axis moves nothing of a round shape, but only if that goes through
      // what it turns about.
      inline bool turns_round( const shape &s, const shape_motion &m ) {
        return is_round( s.core.type ) && dot( m.about, m.about ) == 0;
      }

      // How far at most turning takes any point of the shape over the whole motion: a turn about
      // its own axis moves nothing of a round shape.
      inline fp64 most_turned( const shape &s, const shape_motion &m ) {
        vec3 turn = m.turn;
        if( turns_round( s, m ) ) {
          const vec3 axle = rotate( vec3( 0, 1, 0 ), s.rotation );
          turn            = turn - axle * dot( turn, axle );
        }
        return len( turn ) * m.arm;
      }

      // The same along a direction n of length 1: a turn about n moves nothing along it. A round
      // shape's own axis turns with it, so only the whole bound holds there.
      inline fp64 turned_along( const shape &s, const shape_motion &m, fp64 most, const vec3 &n ) {
        return turns_round( s, m ) ? most : std::fmin( most, len( cross( m.turn, n ) ) * m.arm );
      }

      inline vec3 position_at( const shape &s, const shape_motion &m, fp64 time ) {
        const vec3 straight = s.position + m.move * time;
        if( dot( m.about, m.about ) == 0 ) {
          return straight;
        }
        return straight + m.about -
               rotate( m.about, rotation_step( quat::identity(), m.turn, time ) );
      }

      inline void place_at( gjk_shape &g, const shape &s, const shape_motion &m, fp64 time ) {
        g.position = position_at( s, m, time );
        if( m.arm > 0 ) {
          g.rotation = mat3( rotation_step( s.rotation, m.turn, time ) );
        }
      }

      // Lets the two go on until they are at most o.touch apart. Each round goes until they could
      // be `aim` apart by the last normal, which is less than that.
      inline cast_res advance(
        const shape &a, const shape_motion &ma, const shape &b, const shape_motion &mb,
        const cast_options &o, fp64 aim, const vec3 &direction
      ) {
        cast_res res;
        res.part_a = res.part_b = 0;
        res.status              = cast_missed;
        res.time                = 1;
        res.distance            = 0;
        res.point_a             = vec3( 0, 0, 0 );
        res.point_b             = vec3( 0, 0, 0 );
        res.normal              = vec3( 0, 0, 0 );
        res.rounds              = 0;
        res.iterations          = 0;

        const fp64 ra = a.core.radius, rb = b.core.radius;
        const fp64 turned_a = most_turned( a, ma ), turned_b = most_turned( b, mb );
        const vec3 closing = ma.move - mb.move;
        gjk_shape  sa = gjk_prepare( a ), sb = gjk_prepare( b );
        fp64       time = 0;

        // The guess alone shows most pairs that miss, and takes the others some of the way: they
        // are at least as far apart as they are along it.
        vec3       normal = direction == vec3( 0, 0, 0 ) ? a.position - b.position : direction;
        const fp64 length = len( normal );
        if( length > 0 ) {
          normal = normal / length;
          const fp64 gap =
            dot( gjk_support( sa, -normal ) - gjk_support( sb, normal ), normal ) - ( ra + rb );
          const fp64 rate = turned_along( a, ma, turned_a, normal ) +
                            turned_along( b, mb, turned_b, normal ) - dot( closing, normal );
          ++res.iterations;
          if( gap > 0 && !( gap - rate < -o.overlap ) ) {
            return res;
          }
          if( gap > o.touch ) {
            time = std::fmin( ( gap - aim ) / rate, 1.0 );
            place_at( sa, a, ma, time );
            place_at( sb, b, mb, time );
          }
        }
        while( res.rounds < o.most_rounds ) {
          const fp64     left = 1 - time;
          contact_motion rest;
          rest.move_a            = ma.move * left;
          rest.move_b            = mb.move * left;
          rest.room              = ( turned_a + turned_b ) * left - o.overlap;
          rest.stop_room         = 0;
          rest.stop_reach        = 0;
          const gjk_vertex first = gjk_first( sa, sb, normal );
          gjk_run          run   = gjk_seeded( sa, sb, &first, 1, ra + rb, 1, &rest );
          ++res.rounds;
          res.iterations += run.iterations;
          if( run.apart ) {
            return res;
          }
          if( run.intersect && time == 0 ) {
            res.status = cast_overlaps;
            res.time   = 0;
            return res;
          }
          if( run.intersect && !run.deep ) { // within the radii: on to the distance
            run = gjk_seeded( sa, sb, run.simplex, run.count, -1.0, 0 );
            res.iterations += run.iterations;
          }
          // Only rounding brings the cores together here. The last normal then holds, and any
          // point that they share will do.
          const fp64 core    = run.deep ? 0 : len( run.v );
          const vec3 n       = run.deep ? normal : run.v / core;
          const fp64 d       = core - ( ra + rb );
          const fp64 rate    = turned_along( a, ma, turned_a, n ) +
                               turned_along( b, mb, turned_b, n ) - dot( closing, n );
          const bool arrived = d <= o.touch;
          if( !( d - rate * left < -o.overlap ) && !( arrived && time > 0 ) ) {
            return res;
          }
          if( arrived ) {
            res.status   = cast_touches;
            res.time     = time;
            res.distance = d;
            res.normal   = time > 0 && core < 0.01 * o.touch ? normal : n;
            res.point_a  = run.point_a - res.normal * ra;
            res.point_b  = run.point_b + res.normal * rb;
            return res;
          }
          normal = n;
          time   = std::fmin( time + ( d - aim ) / rate, 1.0 );
          place_at( sa, a, ma, time );
          place_at( sb, b, mb, time );
        }
        res.status = cast_undecided;
        res.time   = time;
        return res;
      }

      inline ray_res ray_result( cast_status status, fp64 time, const vec3 &at, const vec3 &n ) {
        return ray_res{ status, 0, time, at, n };
      }

      inline ray_res ray_to_sphere(
        const vec3 &from, const vec3 &move, const vec3 &centre, fp64 radius
      ) {
        const vec3 none( 0, 0, 0 ), to = from - centre;
        const fp64 c = dot( to, to ) - radius * radius;
        if( c <= 0 ) {
          return ray_result( cast_overlaps, 0, from, none );
        }
        const fp64 mm = dot( move, move ), b = -dot( to, move );
        if( !( b > 0 ) ) {
          return ray_result( cast_missed, 1, from + move, none ); // away from it, or no ray
        }
        // the root from how far the line passes the centre, which stays exact from far away
        const vec3 off  = to + move * ( b / mm );
        const fp64 room = radius * radius - dot( off, off );
        if( room < 0 ) {
          return ray_result( cast_missed, 1, from + move, none );
        }
        const fp64 time = c / ( b + std::sqrt( mm * room ) );
        if( time > 1 ) {
          return ray_result( cast_missed, 1, from + move, none );
        }
        const vec3 at = from + move * time;
        const fp64 l  = len( at - centre );
        return ray_result( cast_touches, time, at, l > 0 ? ( at - centre ) / l : norm( -move ) );
      }

      // Between the planes of each pair of sides: the ray is inside from the last that it enters
      // until the first that it leaves.
      inline ray_res ray_to_box( const vec3 &from, const vec3 &move, const shape &s ) {
        const vec3  none( 0, 0, 0 );
        const quat  back = conj( s.rotation );
        const vec3  p = rotate( from - s.position, back ), d = rotate( move, back );
        const fp64 *half = s.core.params.values;
        fp64        in = 0, out = 1;
        uint32      side = 3;
        for( uint32 k = 0; k < 3; ++k ) {
          if( d.a[k] == 0 ) {
            if( std::fabs( p.a[k] ) > half[k] ) {
              return ray_result( cast_missed, 1, from + move, none );
            }
            continue;
          }
          const fp64 way   = d.a[k] > 0 ? 1 : -1;
          const fp64 enter = ( -way * half[k] - p.a[k] ) / d.a[k];
          const fp64 leave = ( way * half[k] - p.a[k] ) / d.a[k];
          if( enter > in || ( enter == in && side == 3 && p.a[k] * way < -half[k] ) ) {
            in   = enter;
            side = k;
          }
          out = std::fmin( out, leave );
        }
        if( in > out ) {
          return ray_result( cast_missed, 1, from + move, none );
        }
        if( side == 3 ) {
          return ray_result( cast_overlaps, 0, from, none );
        }
        vec3 n( 0, 0, 0 );
        n.a[side] = d.a[side] > 0 ? -1 : 1;
        return ray_result( cast_touches, in, from + move * in, rotate( n, s.rotation ) );
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
