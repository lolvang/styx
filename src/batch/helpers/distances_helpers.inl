#pragma once

// The scans for the furthest point (namespace styx::batch::helpers, not part of the API), written
// once over the level's lanes. The formulas are vecmath's (helpers/lanes.inl), so the distances
// equal the per-value code's bit for bit.

namespace styx {
  namespace batch {
    namespace helpers {

      // The two layouts: lanes::width points from i (past n, point i again), the same with them
      // all there, and point i alone.
      struct from_vec3s {
        const vec3              *p;
        STYX_FORCE_INLINE lanes3 load( usize i, usize n ) const {
          lanes3 r;
          lanes::load_aos( p, i, n, r.x, r.y, r.z );
          return r;
        }
        STYX_FORCE_INLINE lanes3 full( usize i ) const {
          lanes3 r;
          lanes::load_aos_full( p, i, r.x, r.y, r.z );
          return r;
        }
        STYX_FORCE_INLINE vec3 at( usize i ) const { return p[i]; }
      };

      struct from_arrays {
        const fp64              *px, *py, *pz;
        STYX_FORCE_INLINE lanes3 load( usize i, usize n ) const {
          return lanes3{
            lanes::load( px, i, n ), lanes::load( py, i, n ), lanes::load( pz, i, n )
          };
        }
        STYX_FORCE_INLINE lanes3 full( usize i ) const {
          return lanes3{ lanes::loadu( px + i ), lanes::loadu( py + i ), lanes::loadu( pz + i ) };
        }
        STYX_FORCE_INLINE vec3 at( usize i ) const { return vec3( px[i], py[i], pz[i] ); }
      };

      // What a scan measures: made from what it needs, which it keeps in every lane, and `of` the
      // distances of the lanes::width points p from i (past n, point i again).
      struct line_distance {
        lanes3 a, u;
        line_distance( const vec3 &at, const vec3 &along )
        : a( spread( at ) ), u( spread( along ) ) {}
        STYX_FORCE_INLINE lanes::reg of( const lanes3 &p, usize, usize ) const {
          const lanes3 d = sub_lanes( p, a );
          const lanes3 e = sub_lanes( d, mul_lanes( u, dot_lanes( d, u ) ) );
          return lanes::sqrt( dot_lanes( e, e ) );
        }
      };

      struct plane_distance {
        lanes3 a, normal;
        plane_distance( const vec3 &at, const vec3 &n )
        : a( spread( at ) ), normal( spread( n ) ) {}
        STYX_FORCE_INLINE lanes::reg of( const lanes3 &p, usize, usize ) const {
          return abs_lanes( dot_lanes( sub_lanes( p, a ), normal ) );
        }
      };

      // The same from a plane given by its offset.
      struct plane_height {
        lanes3     normal;
        lanes::reg offset;
        plane_height( const vec3 &n, fp64 d ) : normal( spread( n ) ), offset( lanes::set1( d ) ) {}
        STYX_FORCE_INLINE lanes::reg of( const lanes3 &p, usize, usize ) const {
          return abs_lanes( lanes::sub( dot_lanes( normal, p ), offset ) );
        }
      };

      // The squared length of cross( e, p - a ).
      struct triangle_size {
        lanes3 a, e;
        triangle_size( const vec3 &at, const vec3 &edge )
        : a( spread( at ) ), e( spread( edge ) ) {}
        STYX_FORCE_INLINE lanes::reg of( const lanes3 &p, usize, usize ) const {
          const lanes3 c = cross_lanes( e, sub_lanes( p, a ) );
          return dot_lanes( c, c );
        }
      };

#if defined( _MSC_VER )
#pragma warning( push )
#pragma warning( disable : 4324 ) // the padding to the lanes' alignment is meant
#endif
      // -1 for a point whose value is below the floor.
      struct point_distance {
        lanes3      c;
        const fp64 *values;
        lanes::reg  floor, none;
        point_distance( const vec3 &at, const fp64 *v, fp64 least )
        : c( spread( at ) ), values( v ), floor( lanes::set1( least ) ), none( lanes::set1( -1 ) ) {
        }
        STYX_FORCE_INLINE lanes::reg of( const lanes3 &p, usize i, usize n ) const {
          const lanes3     d = sub_lanes( p, c );
          const lanes::reg v = lanes::load( values, i, n ); // before the distance: MSVC is faster
          return lanes::select( lanes::lt( v, floor ), none, dot_lanes( d, d ) );
        }
      };
#if defined( _MSC_VER )
#pragma warning( pop )
#endif

      // lanes::width points at a time, each lane keeping its largest distance and the index of the
      // first point that reached it (strictly greater replaces, from -1, so a distance that isn't
      // a number is passed over); then of the lanes that reach the overall largest, the lowest
      // index. The groups go round C chains, as in furthest_along_chains: 8 lanes in all with 2 or 4
      // lanes a register, and 4 chains with one, as more don't fit in the registers. Store: writes
      // every point's distance to out.
      template <bool Store, class Points, class Measure>
      STYX_FORCE_INLINE furthest_point
        furthest_measured( const Points &pts, const Measure &m, usize n, fp64 *out ) {
        typedef lanes   L;
        typedef L::reg  reg;
        constexpr usize W = L::width, C = W >= 4 ? 2 : 4;
        const reg       iota = L::indices( 0, W );
        const reg       step = L::set1( fp64( C * W ) );
        reg             best[C], best_at[C], at[C];
        for( usize c = 0; c < C; ++c ) {
          best[c]    = L::set1( -1 );
          best_at[c] = L::zero();
          at[c]      = L::add( L::set1( fp64( c * W ) ), iota );
        }
        usize i = 0;
        for( ; i + C * W <= n; i += C * W ) {
          for( usize c = 0; c < C; ++c ) {
            const usize   k  = i + c * W;
            const reg     v  = m.of( pts.full( k ), k, n );
            const L::mask up = L::gt( v, best[c] );
            best[c]          = L::select( up, v, best[c] );
            best_at[c]       = L::select( up, at[c], best_at[c] );
            at[c]            = L::add( at[c], step );
            if( Store ) { // last, as clang then has registers enough for the rest
              L::store( out + k, v );
            }
          }
        }
        // The last groups: full ones on the chain whose indices come next, then a short one.
        for( usize c = 0; i + W <= n; i += W, ++c ) {
          const reg v = m.of( pts.full( i ), i, n );
          if( Store ) {
            L::store( out + i, v );
          }
          const L::mask up = L::gt( v, best[c] );
          best[c]          = L::select( up, v, best[c] );
          best_at[c]       = L::select( up, at[c], best_at[c] );
        }
        if( i < n ) {
          const reg v = m.of( pts.load( i, n ), i, n );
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

      // The same, with the distances written to out unless it is nullptr.
      template <class Points, class Measure>
      STYX_FORCE_INLINE furthest_point
        furthest_written( const Points &pts, const Measure &m, usize n, fp64 *out ) {
        return out != nullptr ? furthest_measured<true>( pts, m, n, out ) :
                                furthest_measured<false>( pts, m, n, out );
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
        constexpr usize W      = L::width;
        const lanes3    middle = spread( c );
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
          const lanes3 p = i + W <= n ? pts.full( i ) : pts.load( i, n );
          // How far inside each side: above 0 for all six, the point is at none.
          const reg in[6] = { L::sub( p.x, s[0] ), L::sub( s[1], p.x ), L::sub( p.y, s[2] ),
                              L::sub( s[3], p.y ), L::sub( p.z, s[4] ), L::sub( s[5], p.z ) };
          const reg least = L::emin(
            L::emin( L::emin( in[0], in[1] ), L::emin( in[2], in[3] ) ), L::emin( in[4], in[5] )
          );
          if( L::bits( L::gt( least, zero ) ) == full ) {
            continue;
          }
          const lanes3 d = sub_lanes( p, middle );
          const reg    v = dot_lanes( d, d );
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
