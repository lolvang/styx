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
    } // namespace helpers
  } // namespace batch
} // namespace styx
