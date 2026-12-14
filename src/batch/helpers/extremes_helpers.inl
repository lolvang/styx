#pragma once

// The extremes along the 26 directions (namespace styx::batch::helpers, not part of the API),
// written once over the level's lanes.

namespace styx {
  namespace batch {
    namespace helpers {

      // The values along the first Pairs directions, in direction_of_pair's order.
      template <int Pairs, class Ops, typename T>
      STYX_FORCE_INLINE void pair_sums( const T &x, const T &y, const T &z, T *out ) {
        const T xp = Ops::add( x, y ), xm = Ops::sub( x, y );
        out[0] = z;
        out[1] = y;
        out[2] = x;
        out[3] = Ops::sub( xm, z );
        out[4] = Ops::add( xm, z );
        out[5] = Ops::sub( xp, z );
        out[6] = Ops::add( xp, z );
        if( Pairs > 7 ) {
          out[7]  = Ops::sub( y, z );
          out[8]  = Ops::add( y, z );
          out[9]  = xm;
          out[10] = Ops::sub( x, z );
          out[11] = Ops::add( x, z );
          out[12] = xp;
        }
      }

      // The value along direction k alone, the same operations as pair_sums.
      STYX_FORCE_INLINE fp64 pair_value( int k, fp64 x, fp64 y, fp64 z ) {
        fp64 v = 0;
        switch( k ) {
          case 0: {
            v = z;
          } break;
          case 1: {
            v = y;
          } break;
          case 2: {
            v = x;
          } break;
          case 3: {
            v = ( x - y ) - z;
          } break;
          case 4: {
            v = ( x - y ) + z;
          } break;
          case 5: {
            v = ( x + y ) - z;
          } break;
          case 6: {
            v = ( x + y ) + z;
          } break;
          case 7: {
            v = y - z;
          } break;
          case 8: {
            v = y + z;
          } break;
          case 9: {
            v = x - y;
          } break;
          case 10: {
            v = x - z;
          } break;
          case 11: {
            v = x + z;
          } break;
          case 12: {
            v = x + y;
          } break;
        }
        return v;
      }

      // The two layouts: lanes::width points from i, and point i alone.
      struct points_aos {
        const vec3            *p;
        STYX_FORCE_INLINE void load(
          std::size_t i, std::size_t e, lanes::reg &x, lanes::reg &y, lanes::reg &z
        ) const {
          lanes::load_aos( p, i, e, x, y, z );
        }
        STYX_FORCE_INLINE fp64 x( std::size_t i ) const { return p[i].x; }
        STYX_FORCE_INLINE fp64 y( std::size_t i ) const { return p[i].y; }
        STYX_FORCE_INLINE fp64 z( std::size_t i ) const { return p[i].z; }
      };

      struct points_soa {
        const fp64            *px, *py, *pz;
        STYX_FORCE_INLINE void load(
          std::size_t i, std::size_t e, lanes::reg &x, lanes::reg &y, lanes::reg &z
        ) const {
          x = lanes::load( px, i, e );
          y = lanes::load( py, i, e );
          z = lanes::load( pz, i, e );
        }
        STYX_FORCE_INLINE fp64 x( std::size_t i ) const { return px[i]; }
        STYX_FORCE_INLINE fp64 y( std::size_t i ) const { return py[i]; }
        STYX_FORCE_INLINE fp64 z( std::size_t i ) const { return pz[i]; }
      };

      // For few points: lanes::width points at a time, each lane keeping its largest and smallest
      // value per direction with the index of the first point that reached it (strictly greater or
      // smaller replaces); then of the lanes that reach the overall largest (smallest), the
      // lowest index. A short last group repeats its first point under that point's own index.
      template <int Pairs, class Points>
      direction_extremes_res direction_extremes_lanes( const Points &pts, std::size_t n ) {
        lanes::reg hi[Pairs], lo[Pairs], hi_at[Pairs], lo_at[Pairs];
        {
          lanes::reg x, y, z;
          pts.load( 0, n, x, y, z );
          pair_sums<Pairs, lanes>( x, y, z, hi );
          const lanes::reg at = lanes::indices( 0, n );
          for( int k = 0; k < Pairs; ++k ) {
            lo[k]    = hi[k];
            hi_at[k] = lo_at[k] = at;
          }
        }
        for( std::size_t i = lanes::width; i < n; i += lanes::width ) {
          lanes::reg x, y, z, v[direction_pairs];
          pts.load( i, n, x, y, z );
          pair_sums<Pairs, lanes>( x, y, z, v );
          const lanes::reg at = lanes::indices( i, n );
          for( int k = 0; k < Pairs; ++k ) {
            const lanes::mask up = lanes::gt( v[k], hi[k] ), down = lanes::lt( v[k], lo[k] );
            hi[k]    = lanes::select( up, v[k], hi[k] );
            hi_at[k] = lanes::select( up, at, hi_at[k] );
            lo[k]    = lanes::select( down, v[k], lo[k] );
            lo_at[k] = lanes::select( down, at, lo_at[k] );
          }
        }
        direction_extremes_res r;
        for( uint32 k = 0; k < direction_pairs; ++k ) {
          r.along[k] = r.against[k] = 0;
        }
        for( int k = 0; k < Pairs; ++k ) {
          fp64 h[lanes::width], ha[lanes::width], l[lanes::width], la[lanes::width];
          lanes::store( h, hi[k] );
          lanes::store( ha, hi_at[k] );
          lanes::store( l, lo[k] );
          lanes::store( la, lo_at[k] );
          fp64 bh = h[0], bha = ha[0], bl = l[0], bla = la[0];
          for( std::size_t j = 1; j < lanes::width; ++j ) {
            const bool hj = h[j] > bh || ( h[j] == bh && ha[j] < bha );
            bh            = hj ? h[j] : bh;
            bha           = hj ? ha[j] : bha;
            const bool lj = l[j] < bl || ( l[j] == bl && la[j] < bla );
            bl            = lj ? l[j] : bl;
            bla           = lj ? la[j] : bla;
          }
          r.along[k]   = uint32( bha );
          r.against[k] = uint32( bla );
        }
        return r;
      }

      // For many points: lanes::width points at a time in blocks of 64, only the largest and
      // smallest value per block and the first block that reaches each (a third of the index
      // lanes' work per group); then that block alone is searched for the first point.
      template <int Pairs, class Points>
      direction_extremes_res direction_extremes_blocks( const Points &pts, std::size_t n ) {
        const std::size_t block = 64;
        fp64              hi[Pairs], lo[Pairs];
        std::size_t       hi_at[Pairs], lo_at[Pairs];
        for( std::size_t b = 0; b < n; b += block ) {
          const std::size_t e = b + block < n ? b + block : n;
          lanes::reg        bh[Pairs], bl[Pairs];
          {
            lanes::reg x, y, z;
            pts.load( b, e, x, y, z );
            pair_sums<Pairs, lanes>( x, y, z, bh );
            for( int k = 0; k < Pairs; ++k ) {
              bl[k] = bh[k];
            }
          }
          for( std::size_t i = b + lanes::width; i < e; i += lanes::width ) {
            lanes::reg x, y, z, v[direction_pairs];
            pts.load( i, e, x, y, z );
            pair_sums<Pairs, lanes>( x, y, z, v );
            for( int k = 0; k < Pairs; ++k ) {
              bh[k] = lanes::emax( bh[k], v[k] );
              bl[k] = lanes::emin( bl[k], v[k] );
            }
          }
          for( int k = 0; k < Pairs; ++k ) {
            fp64 t[lanes::width], u[lanes::width];
            lanes::store( t, bh[k] );
            lanes::store( u, bl[k] );
            fp64 h = t[0], l = u[0];
            for( std::size_t j = 1; j < lanes::width; ++j ) {
              h = t[j] > h ? t[j] : h;
              l = u[j] < l ? u[j] : l;
            }
            const bool first = b == 0;
            hi_at[k]         = first || h > hi[k] ? b : hi_at[k];
            hi[k]            = first || h > hi[k] ? h : hi[k];
            lo_at[k]         = first || l < lo[k] ? b : lo_at[k];
            lo[k]            = first || l < lo[k] ? l : lo[k];
          }
        }
        direction_extremes_res r;
        for( uint32 k = 0; k < direction_pairs; ++k ) {
          r.along[k] = r.against[k] = 0;
        }
        for( int k = 0; k < Pairs; ++k ) {
          for( int side = 0; side < 2; ++side ) {
            const std::size_t b      = side == 0 ? hi_at[k] : lo_at[k];
            const std::size_t e      = b + block < n ? b + block : n;
            const fp64        target = side == 0 ? hi[k] : lo[k];
            uint32           &out    = side == 0 ? r.along[k] : r.against[k];
            for( std::size_t i = b; i < e; ++i ) {
              if( pair_value( k, pts.x( i ), pts.y( i ), pts.z( i ) ) == target ) {
                out = uint32( i );
                break;
              }
            }
          }
        }
        return r;
      }

      // The level's choice by the number of points (extremes_level, from the level's folder).
      template <class Points>
      direction_extremes_res direction_extremes( const Points &pts, std::size_t n, uint32 pairs ) {
        if( pairs <= 7 ) {
          return n >= extremes_level::blocks_from_7 ? direction_extremes_blocks<7>( pts, n ) :
                                                      direction_extremes_lanes<7>( pts, n );
        }
        return n >= extremes_level::blocks_from_13 ?
                 direction_extremes_blocks<direction_pairs>( pts, n ) :
                 direction_extremes_lanes<direction_pairs>( pts, n );
      }

      // lanes::width points at a time, each lane keeping its largest dot product with d and the
      // index of the first point that reached it (strictly greater replaces); then of all lanes
      // that reach the overall largest, the lowest index. The groups go round furthest_chains
      // chains (8 lanes in all), so that the compare and select feeding the next group overlap
      // instead of forming one long chain; each chain still sees its groups in order. A short
      // last group repeats its first point under that point's own index.
      constexpr std::size_t furthest_chains = lanes::width >= 4 ? 2 : 8 / lanes::width;

      STYX_FORCE_INLINE lanes::reg along(
        const fp64 *x, const fp64 *y, const fp64 *z, std::size_t i, std::size_t n,
        const lanes::reg &dx, const lanes::reg &dy, const lanes::reg &dz
      ) {
        return lanes::add(
          lanes::add(
            lanes::mul( lanes::load( x, i, n ), dx ), lanes::mul( lanes::load( y, i, n ), dy )
          ),
          lanes::mul( lanes::load( z, i, n ), dz )
        );
      }

      // The same for lanes::width points from i, all there (no clamps).
      STYX_FORCE_INLINE lanes::reg along_full(
        const fp64 *x, const fp64 *y, const fp64 *z, std::size_t i, const lanes::reg &dx,
        const lanes::reg &dy, const lanes::reg &dz
      ) {
        return lanes::add(
          lanes::add(
            lanes::mul( lanes::loadu( x + i ), dx ), lanes::mul( lanes::loadu( y + i ), dy )
          ),
          lanes::mul( lanes::loadu( z + i ), dz )
        );
      }

      STYX_FORCE_INLINE uint32 furthest_along_chains(
        const fp64 *x, const fp64 *y, const fp64 *z, std::size_t n, const vec3 &d
      ) {
        if( n == 0 ) {
          return 0;
        }
        constexpr std::size_t C = furthest_chains, W = lanes::width;
        const lanes::reg dx = lanes::set1( d.x ), dy = lanes::set1( d.y ), dz = lanes::set1( d.z );
        const lanes::reg iota     = lanes::indices( 0, W );
        const lanes::reg first    = along( x, y, z, 0, n, dx, dy, dz ),
                         first_at = lanes::indices( 0, n );
        const lanes::reg step     = lanes::set1( fp64( C * W ) );
        lanes::reg       best[C], best_at[C], at[C];
        for( std::size_t c = 0; c < C; ++c ) {
          best[c]    = first;
          best_at[c] = first_at;
          at[c]      = lanes::add( lanes::set1( fp64( ( c + 1 ) * W ) ), iota ); // group c + 1
        }
        std::size_t i = W;
        for( ; i + C * W <= n; i += C * W ) {
          for( std::size_t c = 0; c < C; ++c ) {
            const lanes::reg  v  = along_full( x, y, z, i + c * W, dx, dy, dz );
            const lanes::mask up = lanes::gt( v, best[c] );
            best[c]              = lanes::select( up, v, best[c] );
            best_at[c]           = lanes::select( up, at[c], best_at[c] );
            at[c]                = lanes::add( at[c], step );
          }
        }
        // The last groups, on chain 0 (their indices follow its own), the index counted on except
        // in a short last group (converting a size_t to a double is slow below AVX-512).
        lanes::reg tail_at = lanes::add( lanes::set1( fp64( uint32( i ) ) ), iota );
        for( ; i < n; i += W ) {
          const lanes::reg  v   = along( x, y, z, i, n, dx, dy, dz );
          const lanes::reg  idx = i + W <= n ? tail_at : lanes::indices( i, n );
          const lanes::mask up  = lanes::gt( v, best[0] );
          best[0]               = lanes::select( up, v, best[0] );
          best_at[0]            = lanes::select( up, idx, best_at[0] );
          tail_at               = lanes::add( tail_at, lanes::set1( fp64( W ) ) );
        }
        // The largest over every lane, then the lowest index among the lanes that reach it.
        lanes::reg top = best[0];
        for( std::size_t c = 1; c < C; ++c ) {
          top = lanes::emax( top, best[c] );
        }
        top                  = lanes::hmax( top );
        const lanes::reg big = lanes::set1( 4294967296.0 );
        lanes::reg       low = lanes::select( lanes::eq( best[0], top ), best_at[0], big );
        for( std::size_t c = 1; c < C; ++c ) {
          low = lanes::emin( low, lanes::select( lanes::eq( best[c], top ), best_at[c], big ) );
        }
        const fp64 index = lanes::first( lanes::hmin( low ) );
        return index < 4294967296.0 ? uint32( index ) : 0; // none equal only with NaN
      }

      // For few points: the largest dot product, then the first block with a lane that equals it,
      // which most often is an early one. Blocks of 4 points at every level (4 / lanes::width
      // registers, as vec4 does), so the largest goes in independent chains and the search tests
      // 4 points per branch. A point past n repeats the block's first point, so it can't be the
      // first to match.
      STYX_FORCE_INLINE uint32 furthest_along_search(
        const fp64 *x, const fp64 *y, const fp64 *z, std::size_t n, const vec3 &d
      ) {
        if( n == 0 ) {
          return 0;
        }
        constexpr std::size_t W = lanes::width, R = 4 / W;
        const lanes::reg dx = lanes::set1( d.x ), dy = lanes::set1( d.y ), dz = lanes::set1( d.z );
        lanes::reg       top[R];
        // Block i's register r: unclamped in a full block, else past n the block's first point.
        const std::size_t full = n - n % 4;
        for( std::size_t r = 0; r < R; ++r ) {
          top[r] = full > 0 ? along_full( x, y, z, r * W, dx, dy, dz ) :
                              along( x, y, z, r * W < n ? r * W : 0, n, dx, dy, dz );
        }
        std::size_t i = 4;
        for( ; i < full; i += 4 ) {
          for( std::size_t r = 0; r < R; ++r ) {
            top[r] = lanes::emax( top[r], along_full( x, y, z, i + r * W, dx, dy, dz ) );
          }
        }
        if( i < n ) {
          for( std::size_t r = 0; r < R; ++r ) {
            const std::size_t j = i + r * W < n ? i + r * W : i;
            top[r]              = lanes::emax( top[r], along( x, y, z, j, n, dx, dy, dz ) );
          }
        }
        lanes::reg t = top[0];
        for( std::size_t r = 1; r < R; ++r ) {
          t = lanes::emax( t, top[r] );
        }
        t = lanes::hmax( t );
        for( i = 0; i < n; i += 4 ) {
          uint32 b = 0;
          for( std::size_t r = 0; r < R; ++r ) {
            if( i < full ) {
              b |= lanes::bits( lanes::eq( along_full( x, y, z, i + r * W, dx, dy, dz ), t ) )
                   << ( r * W );
            } else {
              const std::size_t j = i + r * W < n ? i + r * W : i;
              b |= lanes::bits( lanes::eq( along( x, y, z, j, n, dx, dy, dz ), t ) ) << ( r * W );
            }
          }
          if( b != 0 ) {
            const uint32 lane = ( b & 1 ) != 0 ? 0 : ( b & 2 ) != 0 ? 1 : ( b & 4 ) != 0 ? 2 : 3;
            return uint32( i ) + lane;
          }
        }
        return 0; // only with NaN in d or the points
      }

      // The search for few points, the chains from extremes_level::chains_from on.
      STYX_FORCE_INLINE uint32 furthest_along(
        const fp64 *x, const fp64 *y, const fp64 *z, std::size_t n, const vec3 &d
      ) {
        return n >= extremes_level::chains_from ? furthest_along_chains( x, y, z, n, d ) :
                                                  furthest_along_search( x, y, z, n, d );
      }
    } // namespace helpers
  } // namespace batch
} // namespace styx
