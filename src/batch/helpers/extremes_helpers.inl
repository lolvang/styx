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

      // d in L's lanes, apart from the points (registers next to pointers would pad the struct).
      template <class L> struct along_dir {
        typename L::reg dx, dy, dz;
      };

      template <class L> STYX_FORCE_INLINE along_dir<L> along_dir_of( const vec3 &d ) {
        along_dir<L> r;
        r.dx = L::set1( d.x );
        r.dy = L::set1( d.y );
        r.dz = L::set1( d.z );
        return r;
      }

      // furthest_along's two layouts: the values along d of A::lanes_t::width points, at( i, e, d )
      // repeating point i past e, full( i, d ) with them all there (no clamps).
      struct along_soa {
        using lanes_t = lanes;
        typedef along_dir<lanes> dir;
        const fp64              *x, *y, *z;
        STYX_FORCE_INLINE lanes::reg at( std::size_t i, std::size_t e, const dir &d ) const {
          return lanes::add(
            lanes::add(
              lanes::mul( lanes::load( x, i, e ), d.dx ), lanes::mul( lanes::load( y, i, e ), d.dy )
            ),
            lanes::mul( lanes::load( z, i, e ), d.dz )
          );
        }
        STYX_FORCE_INLINE lanes::reg full( std::size_t i, const dir &d ) const {
          return lanes::add(
            lanes::add(
              lanes::mul( lanes::loadu( x + i ), d.dx ), lanes::mul( lanes::loadu( y + i ), d.dy )
            ),
            lanes::mul( lanes::loadu( z + i ), d.dz )
          );
        }
      };

      // The same on fp32 arrays, each value widened to fp64 as it loads (the lanes' fp32 loads),
      // so the arithmetic is the fp64 layout's on the widened values. A layout of its own rather
      // than a template, so that it can compute its own way later.
      struct along_soa_f {
        using lanes_t = lanes;
        typedef along_dir<lanes> dir;
        const fp32              *x, *y, *z;
        STYX_FORCE_INLINE lanes::reg at( std::size_t i, std::size_t e, const dir &d ) const {
          return lanes::add(
            lanes::add(
              lanes::mul( lanes::load( x, i, e ), d.dx ), lanes::mul( lanes::load( y, i, e ), d.dy )
            ),
            lanes::mul( lanes::load( z, i, e ), d.dz )
          );
        }
        STYX_FORCE_INLINE lanes::reg full( std::size_t i, const dir &d ) const {
          return lanes::add(
            lanes::add(
              lanes::mul( lanes::loadu( x + i ), d.dx ), lanes::mul( lanes::loadu( y + i ), d.dy )
            ),
            lanes::mul( lanes::loadu( z + i ), d.dz )
          );
        }
      };

      // vec3 points transposed into x, y and z by L's load_aos: the level's lanes, or at AVX-512
      // wide_lanes, 8 points a register.
      template <class L> struct along_aos_in {
        using lanes_t = L;
        typedef typename L::reg      reg;
        typedef along_dir<L>         dir;
        const vec3                  *p;
        static STYX_FORCE_INLINE reg of( const reg &x, const reg &y, const reg &z, const dir &d ) {
          return L::add( L::add( L::mul( x, d.dx ), L::mul( y, d.dy ) ), L::mul( z, d.dz ) );
        }
        STYX_FORCE_INLINE reg at( std::size_t i, std::size_t e, const dir &d ) const {
          reg x, y, z;
          L::load_aos( p, i, e, x, y, z );
          return of( x, y, z, d );
        }
        STYX_FORCE_INLINE reg full( std::size_t i, const dir &d ) const {
          reg x, y, z;
          L::load_aos_full( p, i, x, y, z );
          return of( x, y, z, d );
        }
      };
      typedef along_aos_in<lanes> along_aos;
#if defined( VECMATH_HAS_AVX512 )
      typedef along_aos_in<wide_lanes> along_aos_wide;
#endif

      // width points at a time, each lane keeping its largest dot product with d and the index of
      // the first point that reached it (strictly greater replaces); then of all lanes that reach
      // the overall largest, the lowest index. The groups go round C chains (8 lanes in all, at
      // least 2 chains), so that the compare and select feeding the next group overlap instead of
      // forming one long chain; each chain still sees its groups in order. A short last group
      // repeats its first point under that point's own index.
      template <class A>
      STYX_FORCE_INLINE uint32 furthest_along_chains( const A &a, std::size_t n, const vec3 &dv ) {
        typedef typename A::lanes_t L;
        typedef typename L::reg     reg;
        typedef typename L::mask    mask;
        if( n == 0 ) {
          return 0;
        }
        const typename A::dir d = along_dir_of<L>( dv );
        constexpr std::size_t W = L::width, C = W >= 4 ? 2 : 8 / W;
        const reg             iota  = L::indices( 0, W );
        const reg             first = a.at( 0, n, d ), first_at = L::indices( 0, n );
        const reg             step = L::set1( fp64( C * W ) );
        reg                   best[C], best_at[C], at[C];
        for( std::size_t c = 0; c < C; ++c ) {
          best[c]    = first;
          best_at[c] = first_at;
          at[c]      = L::add( L::set1( fp64( ( c + 1 ) * W ) ), iota ); // group c + 1
        }
        std::size_t i = W;
        for( ; i + C * W <= n; i += C * W ) {
          for( std::size_t c = 0; c < C; ++c ) {
            const reg  v  = a.full( i + c * W, d );
            const mask up = L::gt( v, best[c] );
            best[c]       = L::select( up, v, best[c] );
            best_at[c]    = L::select( up, at[c], best_at[c] );
            at[c]         = L::add( at[c], step );
          }
        }
        // The last groups, on chain 0 (their indices follow its own), the index counted on except
        // in a short last group (converting a size_t to a double is slow below AVX-512).
        reg tail_at = L::add( L::set1( fp64( uint32( i ) ) ), iota );
        for( ; i < n; i += W ) {
          const reg  v   = a.at( i, n, d );
          const reg  idx = i + W <= n ? tail_at : L::indices( i, n );
          const mask up  = L::gt( v, best[0] );
          best[0]        = L::select( up, v, best[0] );
          best_at[0]     = L::select( up, idx, best_at[0] );
          tail_at        = L::add( tail_at, L::set1( fp64( W ) ) );
        }
        // The largest over every lane, then the lowest index among the lanes that reach it.
        reg top = best[0];
        for( std::size_t c = 1; c < C; ++c ) {
          top = L::emax( top, best[c] );
        }
        top           = L::hmax( top );
        const reg big = L::set1( 4294967296.0 );
        reg       low = L::select( L::eq( best[0], top ), best_at[0], big );
        for( std::size_t c = 1; c < C; ++c ) {
          low = L::emin( low, L::select( L::eq( best[c], top ), best_at[c], big ) );
        }
        const fp64 index = L::first( L::hmin( low ) );
        return index < 4294967296.0 ? uint32( index ) : 0; // none equal only with NaN
      }

      // For few points: the largest dot product, then the first block with a lane that equals it,
      // which most often is an early one. Blocks of 4 points at every level (4 / width registers,
      // as vec4 does), so the largest goes in independent chains and the search tests 4 points per
      // branch. A point past n repeats the block's first point, so it can't be the first to match.
      template <class A>
      STYX_FORCE_INLINE uint32 furthest_along_search( const A &a, std::size_t n, const vec3 &dv ) {
        typedef typename A::lanes_t L;
        typedef typename L::reg     reg;
        if( n == 0 ) {
          return 0;
        }
        const typename A::dir d = along_dir_of<L>( dv );
        constexpr std::size_t W = L::width, R = 4 / W;
        reg                   top[R];
        // Block i's register r: unclamped in a full block, else past n the block's first point.
        const std::size_t full = n - n % 4;
        for( std::size_t r = 0; r < R; ++r ) {
          top[r] = full > 0 ? a.full( r * W, d ) : a.at( r * W < n ? r * W : 0, n, d );
        }
        std::size_t i = 4;
        for( ; i < full; i += 4 ) {
          for( std::size_t r = 0; r < R; ++r ) {
            top[r] = L::emax( top[r], a.full( i + r * W, d ) );
          }
        }
        if( i < n ) {
          for( std::size_t r = 0; r < R; ++r ) {
            const std::size_t j = i + r * W < n ? i + r * W : i;
            top[r]              = L::emax( top[r], a.at( j, n, d ) );
          }
        }
        reg t = top[0];
        for( std::size_t r = 1; r < R; ++r ) {
          t = L::emax( t, top[r] );
        }
        t = L::hmax( t );
        for( i = 0; i < n; i += 4 ) {
          uint32 b = 0;
          for( std::size_t r = 0; r < R; ++r ) {
            if( i < full ) {
              b |= L::bits( L::eq( a.full( i + r * W, d ), t ) ) << ( r * W );
            } else {
              const std::size_t j = i + r * W < n ? i + r * W : i;
              b |= L::bits( L::eq( a.at( j, n, d ), t ) ) << ( r * W );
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
        const along_soa a = { x, y, z };
        return n >= extremes_level::chains_from ? furthest_along_chains( a, n, d ) :
                                                  furthest_along_search( a, n, d );
      }

      // On fp32 arrays: the same, each value widened to fp64 as it loads, so the answer is the
      // fp64 scan's on the widened values.
      STYX_FORCE_INLINE uint32 furthest_along(
        const fp32 *x, const fp32 *y, const fp32 *z, std::size_t n, const vec3 &d
      ) {
        const along_soa_f a = { x, y, z };
        return n >= extremes_level::chains_from ? furthest_along_chains( a, n, d ) :
                                                  furthest_along_search( a, n, d );
      }

      // ---- furthest_along on fp32 arrays computed in fp32, decided in fp64 ----
      //
      // For coordinates at most bound in size and d rounded to fp32, the fp32 value
      // ( x dx + y dy ) + z dz is within about 4 u bound |d|_1 of the exact one (u = 2^-24: one
      // rounding of d, the products and the two sums), the fp64 value within far less. So the
      // point with the largest fp64 value has an fp32 value within twice their sum of the fp32
      // largest: the scan takes the fp32 largest of each block, then revisits the blocks that
      // reach that threshold and decides the points in it in fp64, with the formula of the fp64
      // scan, the lowest index on a tie. 8 u covers the threshold's own rounding. d is scaled to
      // a largest component of 1 for the fp32 part (the fp64 values keep d), so neither a tiny
      // nor a huge d loses fp32's range. (explorations/mixed_precision)

      // The index of the lowest set bit of b != 0.
      STYX_FORCE_INLINE uint32 lowest_bit( uint32 b ) {
#if defined( __clang__ ) || defined( __GNUC__ )
        return uint32( __builtin_ctz( b ) );
#else
        unsigned long i;
        _BitScanForward( &i, b );
        return uint32( i );
#endif
      }

      struct along_f {
        lanes_f::reg dx, dy, dz;
        const fp32  *x, *y, *z;
        std::size_t  n;
        // Values i to i + width - 1, all there.
        STYX_FORCE_INLINE lanes_f::reg full( std::size_t i ) const {
          return lanes_f::add(
            lanes_f::add(
              lanes_f::mul( lanes_f::loadu( x + i ), dx ),
              lanes_f::mul( lanes_f::loadu( y + i ), dy )
            ),
            lanes_f::mul( lanes_f::loadu( z + i ), dz )
          );
        }
        // Values i to i + width - 1 of n < width points, past n value i again.
        STYX_FORCE_INLINE lanes_f::reg few( std::size_t i ) const {
          return lanes_f::add(
            lanes_f::add(
              lanes_f::mul( lanes_f::load( x, i, n ), dx ),
              lanes_f::mul( lanes_f::load( y, i, n ), dy )
            ),
            lanes_f::mul( lanes_f::load( z, i, n ), dz )
          );
        }
        // Of points i to i + width - 1, those before e (<= n) whose value is at least t, as
        // bits (bit k for point i + k). A register past the end is the last one ending at n.
        STYX_FORCE_INLINE uint32
          at_least( std::size_t i, std::size_t e, const lanes_f::reg &t ) const {
          constexpr std::size_t W = lanes_f::width;
          if( i + W <= e ) {
            return lanes_f::ge_bits( full( i ), t );
          }
          if( n >= W ) {
            return lanes_f::ge_bits( full( n - W ), t ) >> ( i - ( n - W ) );
          }
          return lanes_f::ge_bits( few( i ), t ) & ( ( 1u << ( n - i ) ) - 1 );
        }
      };

      // The largest fp32 value of points s to e - 1 (e <= n), in four independent chains.
      STYX_FORCE_INLINE fp32 block_top( const along_f &a, std::size_t s, std::size_t e ) {
        constexpr std::size_t W = lanes_f::width;
        lanes_f::reg          t[4];
        for( std::size_t r = 0; r < 4; ++r ) {
          t[r] = lanes_f::set1( -HUGE_VALF );
        }
        std::size_t i = s;
        for( ; i + 4 * W <= e; i += 4 * W ) {
          for( std::size_t r = 0; r < 4; ++r ) {
            t[r] = lanes_f::emax( t[r], a.full( i + r * W ) );
          }
        }
        for( ; i + W <= e; i += W ) {
          t[0] = lanes_f::emax( t[0], a.full( i ) );
        }
        if( i < e ) {
          // The register ending at n repeats points before i, harmless for a maximum.
          t[1] = lanes_f::emax( t[1], a.n >= W ? a.full( a.n - W ) : a.few( i ) );
        }
        return lanes_f::hmax(
          lanes_f::emax( lanes_f::emax( t[0], t[1] ), lanes_f::emax( t[2], t[3] ) )
        );
      }

      STYX_FORCE_INLINE uint32 furthest_along_filtered(
        const fp32 *x, const fp32 *y, const fp32 *z, std::size_t n, const vec3 &d, fp32 bound
      ) {
        const fp64 ax = d.x < 0 ? -d.x : d.x, ay = d.y < 0 ? -d.y : d.y, az = d.z < 0 ? -d.z : d.z;
        const fp64 top_d = ax > ay ? ( ax > az ? ax : az ) : ( ay > az ? ay : az );
        // A zero or non-finite d, or a bound too large or too small for fp32's arithmetic:
        // the widened scan (a zero d ties every point).
        if( !( top_d > 0 && top_d < 1e300 && bound > 1e-30f && bound < 1e30f ) ) {
          return furthest_along( x, y, z, n, d );
        }
        const fp64 s = 1.0 / top_d;
        along_f    a;
        a.dx = lanes_f::set1( fp32( d.x * s ) );
        a.dy = lanes_f::set1( fp32( d.y * s ) );
        a.dz = lanes_f::set1( fp32( d.z * s ) );
        a.x  = x;
        a.y  = y;
        a.z  = z;
        a.n  = n;
        // At most 256 blocks of a multiple of 4 registers, at least 2 of them.
        constexpr std::size_t R     = 4 * lanes_f::width;
        std::size_t           k     = ( n + R * 256 - 1 ) / ( R * 256 );
        const std::size_t     size  = R * ( k < 2 ? 2 : k );
        const std::size_t     count = n <= size ? 1 : ( n + size - 1 ) / size;
        fp32                  tops[256];
        fp32                  top = -HUGE_VALF;
        for( std::size_t b = 0; b < count; ++b ) {
          const std::size_t s0 = b * size, e = s0 + size < n ? s0 + size : n;
          tops[b] = block_top( a, s0, e );
          top     = tops[b] > top ? tops[b] : top;
        }
        const fp64         err  = 8.0 / 16777216.0 * fp64( bound ) * ( ax + ay + az ) * s;
        const fp32         thr  = fp32( fp64( top ) - 2.0 * err );
        const lanes_f::reg t    = lanes_f::set1( thr );
        fp64               best = 0;
        uint32             at   = 0;
        bool               any  = false;
        for( std::size_t b = 0; b < count; ++b ) {
          if( tops[b] >= thr ) {
            const std::size_t s0 = b * size, e = s0 + size < n ? s0 + size : n;
            for( std::size_t i = s0; i < e; i += lanes_f::width ) {
              uint32 bits = a.at_least( i, e, t );
              while( bits != 0 ) {
                const std::size_t j = i + lowest_bit( bits );
                bits &= bits - 1;
                // The fp64 scan's formula, each product and sum rounded on its own.
                const fp64 px  = fp64( x[j] ) * d.x;
                const fp64 py  = fp64( y[j] ) * d.y;
                const fp64 pz  = fp64( z[j] ) * d.z;
                const fp64 pxy = px + py;
                const fp64 v   = pxy + pz;
                if( !any || v > best ) {
                  best = v;
                  at   = uint32( j );
                  any  = true;
                }
              }
            }
          }
        }
        return at; // 0 with no candidate: only with NaN in the points
      }

      // EXPERIMENT (explorations/fp32_support): fp32 arrays computed in fp32 only, in one pass as
      // furthest_along_chains: each lane keeps its largest fp32 value and the index of the first
      // point that reached it, then the lowest index among the lanes that reach the largest. No
      // divide: d is rounded to fp32 as it is, and the widened scan takes over where d or the
      // products could leave fp32's normal range. Where values tie to within fp32's rounding it
      // may pick a point up to about 8 u bound |d|_1 short of the furthest.
      STYX_FORCE_INLINE uint32 furthest_along_in_fp32(
        const fp32 *x, const fp32 *y, const fp32 *z, std::size_t n, const vec3 &d, fp32 bound
      ) {
        typedef lanes_f L;
        typedef L::reg  reg;
        typedef L::mask mask;
        // |d|_1 (between the largest component and 3 times it), without branches: MSVC compiles
        // a ?: on doubles as a branch, which mispredicts as directions change.
        const fp64 sum_d = std::fabs( d.x ) + std::fabs( d.y ) + std::fabs( d.z );
        const fp64 reach = sum_d * fp64( bound );
        if( n == 0 || !( sum_d > 1e-30 && sum_d < 1e30 && reach > 1e-30 && reach < 1e30 ) ) {
          return furthest_along( x, y, z, n, d );
        }
        along_f a;
        a.dx                    = L::set1( fp32( d.x ) );
        a.dy                    = L::set1( fp32( d.y ) );
        a.dz                    = L::set1( fp32( d.z ) );
        a.x                     = x;
        a.y                     = y;
        a.z                     = z;
        a.n                     = n;
        constexpr std::size_t W = L::width, C = W >= 4 ? 2 : 8 / W;
        const reg             iota     = L::iota();
        const reg             first    = n >= W ? a.full( 0 ) : a.few( 0 );
        const reg             first_at = n >= W ? iota : L::indices( 0, n );
        const reg             step     = L::set1( fp32( C * W ) );
        reg                   best[C], best_at[C], at[C];
        for( std::size_t c = 0; c < C; ++c ) {
          best[c]    = first;
          best_at[c] = first_at;
          at[c]      = L::add( L::set1( fp32( ( c + 1 ) * W ) ), iota );
        }
        std::size_t i = W;
        for( ; i + C * W <= n; i += C * W ) {
          for( std::size_t c = 0; c < C; ++c ) {
            const reg  v  = a.full( i + c * W );
            const mask up = L::gt( v, best[c] );
            best[c]       = L::select( up, v, best[c] );
            best_at[c]    = L::select( up, at[c], best_at[c] );
            at[c]         = L::add( at[c], step );
          }
        }
        for( ; i < n; i += W ) {
          const reg  v   = i + W <= n ? a.full( i ) : a.few( i );
          const reg  idx = i + W <= n ? L::add( L::set1( fp32( i ) ), iota ) : L::indices( i, n );
          const mask up  = L::gt( v, best[0] );
          best[0]        = L::select( up, v, best[0] );
          best_at[0]     = L::select( up, idx, best_at[0] );
        }
        reg top = best[0];
        for( std::size_t c = 1; c < C; ++c ) {
          top = L::emax( top, best[c] );
        }
        const reg t   = L::set1( L::hmax( top ) );
        const reg big = L::set1( 16777216.0f );
        reg       low = L::select( L::eq( best[0], t ), best_at[0], big );
        for( std::size_t c = 1; c < C; ++c ) {
          low = L::emin( low, L::select( L::eq( best[c], t ), best_at[c], big ) );
        }
        const fp32 index = L::hmin( low );
        return index < 16777216.0f ? uint32( index ) : 0; // none equal only with NaN
      }

      // fp32 arrays with a bound: the filtered scan from extremes_level::filtered_from points, the
      // widened one below.
      STYX_FORCE_INLINE uint32 furthest_along(
        const fp32 *x, const fp32 *y, const fp32 *z, std::size_t n, const vec3 &d, fp32 bound
      ) {
        return n >= extremes_level::filtered_from ?
                 furthest_along_filtered( x, y, z, n, d, bound ) :
                 furthest_along( x, y, z, n, d );
      }

      // On vec3s: the same, with the chains 8 points a register at AVX-512 (wide_lanes).
      STYX_FORCE_INLINE uint32 furthest_along( const vec3 *p, std::size_t n, const vec3 &d ) {
        if( n < extremes_level::chains_aos_from ) {
          const along_aos a = { p };
          return furthest_along_search( a, n, d );
        }
#if defined( VECMATH_HAS_AVX512 )
        const along_aos_wide a = { p };
#else
        const along_aos a = { p };
#endif
        return furthest_along_chains( a, n, d );
      }
    } // namespace helpers
  } // namespace batch
} // namespace styx
