#pragma once

// The scans for the furthest point (namespace styx::batch::helpers, not part of the API), written
// once over the level's lanes. The formulas are vecmath's: dot is fmadd( ax, bx, ay by ) + az bz,
// fused with VECMATH_HAS_FMA, so the distances equal the per-value code's bit for bit.

namespace styx {
  namespace batch {
    namespace helpers {

      STYX_FORCE_INLINE lanes::reg dot_lanes(
        const lanes::reg &ax, const lanes::reg &ay, const lanes::reg &az, const lanes::reg &bx,
        const lanes::reg &by, const lanes::reg &bz
      ) {
        return lanes::add( lanes::fmadd( ax, bx, lanes::mul( ay, by ) ), lanes::mul( az, bz ) );
      }

      // The two layouts: lanes::width points from i (past n, point i again), the same with them
      // all there, and point i alone.
      struct from_vec3s {
        const vec3            *p;
        STYX_FORCE_INLINE void load(
          usize i, usize n, lanes::reg &x, lanes::reg &y, lanes::reg &z
        ) const {
          lanes::load_aos( p, i, n, x, y, z );
        }
        STYX_FORCE_INLINE void full( usize i, lanes::reg &x, lanes::reg &y, lanes::reg &z ) const {
          lanes::load_aos_full( p, i, x, y, z );
        }
        STYX_FORCE_INLINE vec3 at( usize i ) const { return p[i]; }
      };

      struct from_arrays {
        const fp64            *px, *py, *pz;
        STYX_FORCE_INLINE void load(
          usize i, usize n, lanes::reg &x, lanes::reg &y, lanes::reg &z
        ) const {
          x = lanes::load( px, i, n );
          y = lanes::load( py, i, n );
          z = lanes::load( pz, i, n );
        }
        STYX_FORCE_INLINE void full( usize i, lanes::reg &x, lanes::reg &y, lanes::reg &z ) const {
          x = lanes::loadu( px + i );
          y = lanes::loadu( py + i );
          z = lanes::loadu( pz + i );
        }
        STYX_FORCE_INLINE vec3 at( usize i ) const { return vec3( px[i], py[i], pz[i] ); }
      };

      // What a scan measures: `all` the values it needs in every lane, `of` the distances of
      // lanes::width points from i (past n, point i again).
      struct line_distance {
        vec3 a, u;
        struct all {
          lanes::reg ax, ay, az, ux, uy, uz;
        };
        STYX_FORCE_INLINE all spread() const {
          all r;
          r.ax = lanes::set1( a.x );
          r.ay = lanes::set1( a.y );
          r.az = lanes::set1( a.z );
          r.ux = lanes::set1( u.x );
          r.uy = lanes::set1( u.y );
          r.uz = lanes::set1( u.z );
          return r;
        }
        STYX_FORCE_INLINE lanes::reg of(
          const all &s, const lanes::reg &x, const lanes::reg &y, const lanes::reg &z, usize, usize
        ) const {
          const lanes::reg dx = lanes::sub( x, s.ax );
          const lanes::reg dy = lanes::sub( y, s.ay );
          const lanes::reg dz = lanes::sub( z, s.az );
          const lanes::reg t  = dot_lanes( dx, dy, dz, s.ux, s.uy, s.uz );
          const lanes::reg ex = lanes::sub( dx, lanes::mul( s.ux, t ) );
          const lanes::reg ey = lanes::sub( dy, lanes::mul( s.uy, t ) );
          const lanes::reg ez = lanes::sub( dz, lanes::mul( s.uz, t ) );
          return lanes::sqrt( dot_lanes( ex, ey, ez, ex, ey, ez ) );
        }
      };

      struct plane_distance {
        vec3 a, normal;
        struct all {
          lanes::reg ax, ay, az, nx, ny, nz;
        };
        STYX_FORCE_INLINE all spread() const {
          all r;
          r.ax = lanes::set1( a.x );
          r.ay = lanes::set1( a.y );
          r.az = lanes::set1( a.z );
          r.nx = lanes::set1( normal.x );
          r.ny = lanes::set1( normal.y );
          r.nz = lanes::set1( normal.z );
          return r;
        }
        STYX_FORCE_INLINE lanes::reg of(
          const all &s, const lanes::reg &x, const lanes::reg &y, const lanes::reg &z, usize, usize
        ) const {
          const lanes::reg h = dot_lanes(
            lanes::sub( x, s.ax ), lanes::sub( y, s.ay ), lanes::sub( z, s.az ), s.nx, s.ny, s.nz
          );
          return lanes::emax( h, lanes::sub( lanes::zero(), h ) ); // | h |
        }
      };

      // The same from a plane given by its offset.
      struct plane_height {
        vec3 normal;
        fp64 offset;
        struct all {
          lanes::reg nx, ny, nz, offset;
        };
        STYX_FORCE_INLINE all spread() const {
          all r;
          r.nx     = lanes::set1( normal.x );
          r.ny     = lanes::set1( normal.y );
          r.nz     = lanes::set1( normal.z );
          r.offset = lanes::set1( offset );
          return r;
        }
        STYX_FORCE_INLINE lanes::reg of(
          const all &s, const lanes::reg &x, const lanes::reg &y, const lanes::reg &z, usize, usize
        ) const {
          const lanes::reg h = lanes::sub( dot_lanes( s.nx, s.ny, s.nz, x, y, z ), s.offset );
          return lanes::emax( h, lanes::sub( lanes::zero(), h ) );
        }
      };

      // cross( e, p - a ) as vecmath's: each element fmsub( a, b, c d ).
      struct triangle_size {
        vec3 a, e;
        struct all {
          lanes::reg ax, ay, az, ex, ey, ez;
        };
        STYX_FORCE_INLINE all spread() const {
          all r;
          r.ax = lanes::set1( a.x );
          r.ay = lanes::set1( a.y );
          r.az = lanes::set1( a.z );
          r.ex = lanes::set1( e.x );
          r.ey = lanes::set1( e.y );
          r.ez = lanes::set1( e.z );
          return r;
        }
        STYX_FORCE_INLINE lanes::reg of(
          const all &s, const lanes::reg &x, const lanes::reg &y, const lanes::reg &z, usize, usize
        ) const {
          const lanes::reg dx = lanes::sub( x, s.ax );
          const lanes::reg dy = lanes::sub( y, s.ay );
          const lanes::reg dz = lanes::sub( z, s.az );
          const lanes::reg cx = lanes::fmsub( s.ey, dz, lanes::mul( s.ez, dy ) );
          const lanes::reg cy = lanes::fmsub( s.ez, dx, lanes::mul( s.ex, dz ) );
          const lanes::reg cz = lanes::fmsub( s.ex, dy, lanes::mul( s.ey, dx ) );
          return dot_lanes( cx, cy, cz, cx, cy, cz );
        }
      };

      // -1 for a point whose value is below the floor.
      struct point_distance {
        vec3        c;
        const fp64 *values;
        fp64        floor;
        struct all {
          lanes::reg cx, cy, cz, floor, none;
        };
        STYX_FORCE_INLINE all spread() const {
          all r;
          r.cx    = lanes::set1( c.x );
          r.cy    = lanes::set1( c.y );
          r.cz    = lanes::set1( c.z );
          r.floor = lanes::set1( floor );
          r.none  = lanes::set1( -1 );
          return r;
        }
        STYX_FORCE_INLINE lanes::reg of(
          const all &s, const lanes::reg &x, const lanes::reg &y, const lanes::reg &z, usize i,
          usize n
        ) const {
          const lanes::reg dx = lanes::sub( x, s.cx );
          const lanes::reg dy = lanes::sub( y, s.cy );
          const lanes::reg dz = lanes::sub( z, s.cz );
          const lanes::reg v  = lanes::load( values, i, n );
          return lanes::select(
            lanes::lt( v, s.floor ), s.none, dot_lanes( dx, dy, dz, dx, dy, dz )
          );
        }
      };

      // lanes::width points at a time, each lane keeping its largest distance and the index of the
      // first point that reached it (strictly greater replaces, from -1, so a distance that isn't
      // a number is passed over); then of the lanes that reach the overall largest, the lowest
      // index. The groups go round C chains (8 lanes in all, at least 2 chains), as in
      // furthest_along_chains. Store: writes every point's distance to out.
      template <bool Store, class Points, class Measure>
      STYX_FORCE_INLINE furthest_point
        furthest_measured( const Points &pts, const Measure &m, usize n, fp64 *out ) {
        typedef lanes               L;
        typedef L::reg              reg;
        constexpr usize             W = L::width, C = W >= 4 ? 2 : 8 / W;
        const typename Measure::all s    = m.spread();
        const reg                   iota = L::indices( 0, W );
        const reg                   step = L::set1( fp64( C * W ) );
        reg                         best[C], best_at[C], at[C];
        for( usize c = 0; c < C; ++c ) {
          best[c]    = L::set1( -1 );
          best_at[c] = L::zero();
          at[c]      = L::add( L::set1( fp64( c * W ) ), iota );
        }
        usize i = 0;
        for( ; i + C * W <= n; i += C * W ) {
          for( usize c = 0; c < C; ++c ) {
            const usize k = i + c * W;
            reg         x, y, z;
            pts.full( k, x, y, z );
            const reg v = m.of( s, x, y, z, k, n );
            if( Store ) {
              L::store( out + k, v );
            }
            const L::mask up = L::gt( v, best[c] );
            best[c]          = L::select( up, v, best[c] );
            best_at[c]       = L::select( up, at[c], best_at[c] );
            at[c]            = L::add( at[c], step );
          }
        }
        // The last groups: full ones on the chain whose indices come next, then a short one.
        for( usize c = 0; i + W <= n; i += W, ++c ) {
          reg x, y, z;
          pts.full( i, x, y, z );
          const reg v = m.of( s, x, y, z, i, n );
          if( Store ) {
            L::store( out + i, v );
          }
          const L::mask up = L::gt( v, best[c] );
          best[c]          = L::select( up, v, best[c] );
          best_at[c]       = L::select( up, at[c], best_at[c] );
        }
        if( i < n ) {
          reg x, y, z;
          pts.load( i, n, x, y, z );
          const reg v = m.of( s, x, y, z, i, n );
          if( Store ) {
            L::store( out + i, n - i, v );
          }
          const L::mask up = L::gt( v, best[0] );
          best[0]          = L::select( up, v, best[0] );
          best_at[0]       = L::select( up, L::indices( i, n ), best_at[0] );
        }
        reg top = best[0];
        for( usize c = 1; c < C; ++c ) {
          top = L::emax( top, best[c] );
        }
        top           = L::hmax( top );
        const reg big = L::set1( 4294967296.0 );
        reg       low = L::select( L::eq( best[0], top ), best_at[0], big );
        for( usize c = 1; c < C; ++c ) {
          low = L::emin( low, L::select( L::eq( best[c], top ), best_at[c], big ) );
        }
        const furthest_point r = { uint32( L::first( L::hmin( low ) ) ), L::first( top ) };
        return r;
      }

      // The largest squared distance from c per side and lane, as furthest_measured. A group with
      // no point at a side, the common one, is passed over after one test. Its indices count on
      // past the end and it is not inlined, both as in direction_extremes_lanes.
      template <class Points>
      STYX_NOINLINE side_points furthest_at_sides_lanes(
        const Points &pts, usize n, const vec3 &c, const fp64 *side, const uint32 *from
      ) {
        typedef lanes   L;
        typedef L::reg  reg;
        constexpr usize W  = L::width;
        const reg       cx = L::set1( c.x ), cy = L::set1( c.y ), cz = L::set1( c.z );
        const reg       none = L::set1( -1 ), zero = L::zero(), step = L::set1( fp64( W ) );
        const uint32    full = ( 1u << W ) - 1;
        reg             s[6], best[6], best_at[6];
        reg             at = L::indices( 0, W );
        fp64            start[6];
        for( int k = 0; k < 6; ++k ) {
          const vec3 d = pts.at( from[k] ) - c;
          start[k]     = dot( d, d );
          s[k]         = L::set1( side[k] );
          best[k]      = L::set1( start[k] );
          best_at[k]   = L::set1( fp64( from[k] ) );
        }
        for( usize i = 0; i < n; i += W, at = L::add( at, step ) ) {
          reg x, y, z;
          if( i + W <= n ) {
            pts.full( i, x, y, z );
          } else {
            pts.load( i, n, x, y, z );
          }
          // How far inside each side: above 0 for all six, the point is at none.
          const reg in[6] = { L::sub( x, s[0] ), L::sub( s[1], x ), L::sub( y, s[2] ),
                              L::sub( s[3], y ), L::sub( z, s[4] ), L::sub( s[5], z ) };
          const reg least = L::emin(
            L::emin( L::emin( in[0], in[1] ), L::emin( in[2], in[3] ) ), L::emin( in[4], in[5] )
          );
          if( L::bits( L::gt( least, zero ) ) == full ) {
            continue;
          }
          const reg dx = L::sub( x, cx ), dy = L::sub( y, cy ), dz = L::sub( z, cz );
          const reg v = dot_lanes( dx, dy, dz, dx, dy, dz );
          for( int k = 0; k < 6; ++k ) {
            const reg     w  = L::select( L::gt( in[k], zero ), none, v );
            const L::mask up = L::gt( w, best[k] );
            best[k]          = L::select( up, w, best[k] );
            best_at[k]       = L::select( up, at, best_at[k] );
          }
        }
        side_points r;
        for( int k = 0; k < 6; ++k ) {
          const reg top = L::hmax( best[k] );
          const reg low =
            L::hmin( L::select( L::eq( best[k], top ), best_at[k], L::set1( 4294967296.0 ) ) );
          r.index[k] = L::first( top ) > start[k] ? uint32( L::first( low ) ) : from[k];
        }
        return r;
      }

      // For few points, one after another: the lanes' start and end cost more than they save.
      template <class Points>
      inline side_points furthest_at_sides_plain(
        const Points &pts, usize n, const vec3 &c, const fp64 *side, const uint32 *from
      ) {
        side_points r;
        fp64        best[6];
        for( int k = 0; k < 6; ++k ) {
          r.index[k] = from[k];
          best[k]    = len_sqr( pts.at( from[k] ) - c );
        }
        for( usize i = 0; i < n; ++i ) {
          const vec3 q     = pts.at( i );
          const bool at[6] = { q.x <= side[0], q.x >= side[1], q.y <= side[2],
                               q.y >= side[3], q.z <= side[4], q.z >= side[5] };
          const fp64 d     = len_sqr( q - c );
          for( int k = 0; k < 6; ++k ) {
            if( at[k] && d > best[k] ) {
              best[k]    = d;
              r.index[k] = uint32( i );
            }
          }
        }
        return r;
      }

      // From how many points the lanes are faster (Zen 5, clang at v3, 2026-12-25).
      constexpr usize sides_lanes_from = 16;

      template <class Points>
      inline side_points furthest_at_sides(
        const Points &pts, usize n, const vec3 &c, const fp64 *side, const uint32 *from
      ) {
        return n >= sides_lanes_from ? furthest_at_sides_lanes( pts, n, c, side, from ) :
                                       furthest_at_sides_plain( pts, n, c, side, from );
      }
    } // namespace helpers
  } // namespace batch
} // namespace styx
