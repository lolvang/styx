#pragma once

namespace styx {
  namespace geometric {
    namespace helpers {

      // a scaled by 1 / |a| in the xz-plane (y dropped); 0 when a has no xz part.
      inline vec3 xz_unit( const vec3 &a ) {
        fp64 l = sqrt( a.x * a.x + a.z * a.z );
        if( l == 0 ) {
          return vec3( 0, 0, 0 );
        }
        return vec3( a.x / l, 0, a.z / l );
      }

      // Support point of the ellipsoid with radii r in direction d: ( r^2 * d ) / |r * d|.
      inline vec3 ellipsoid_support( const vec3 &r, const vec3 &d ) {
        vec3 rd = r * d;
        fp64 l  = len( rd );
        if( l == 0 ) {
          return vec3( 0, 0, 0 );
        }
        return ( r * rd ) / l;
      }

      // Volume and first moment along y of a frustum rounded by a sphere of radius r, both
      // without the factor pi: the integrals of R( y )^2 and y R( y )^2 over y, where R( y ) is the
      // radius of the solid's cross-section at height y. The frustum has its caps at y0 < y1 with
      // radii r0 and r1.
      //
      // The solid is the frustum's profile (a trapezoid in the half-plane of distance from the
      // axis and height) grown by r, turned about the axis. Its outer edge has three pieces: an
      // arc of radius r about the bottom rim, the slanted side moved out by r, and an arc about
      // the top rim. The side piece is a straight line, so its integrands are polynomials of
      // degree 3 at most and Simpson's rule with one interval is exact. The arcs use Simpson's
      // rule after a change of variable that removes the square root's infinite slope at the
      // arc's end (t = -r + u^2 below, t = r - u^2 above).
      struct frustum_moments {
        fp64 volume; // integral of R^2 dy
        fp64 moment; // integral of y R^2 dy
      };

      // One arc piece: R = rim_radius + sqrt( r^2 - t^2 ), y = rim_y + t, for t from -r to t_end
      // (lower arc) or from t_end to r (upper arc).
      inline frustum_moments frustum_arc_moments(
        fp64 rim_radius, fp64 rim_y, fp64 r, fp64 t_end, bool upper
      ) {
        const int       n    = 32; // Simpson intervals, even
        frustum_moments res  = { 0, 0 };
        fp64            span = upper ? r - t_end : t_end + r;
        if( r <= 0 || span <= 0 ) {
          return res;
        }
        fp64 u_end = sqrt( span );
        fp64 h     = u_end / n;
        for( int i = 0; i <= n; ++i ) {
          fp64 u      = h * i;
          fp64 t      = upper ? r - u * u : -r + u * u;
          fp64 s      = r * r - t * t;
          s           = s > 0 ? sqrt( s ) : 0;
          fp64 radius = rim_radius + s;
          fp64 w      = radius * radius * 2 * u; // R^2 dt / du
          fp64 c      = ( i == 0 || i == n ) ? 1 : ( i % 2 == 1 ? 4 : 2 );
          res.volume += c * w;
          res.moment += c * ( rim_y + t ) * w;
        }
        res.volume *= h / 3;
        res.moment *= h / 3;
        return res;
      }

      inline frustum_moments frustum_rounded_moments( fp64 y0, fp64 y1, fp64 r0, fp64 r1, fp64 r ) {
        // The side's outward normal in ( distance, height ): ( y1 - y0, -( r1 - r0 ) ) / length.
        fp64 dy = y1 - y0;
        fp64 dr = r1 - r0;
        fp64 l  = sqrt( dy * dy + dr * dr );
        fp64 nr = l > 0 ? dy / l : 1;
        fp64 ny = l > 0 ? -dr / l : 0;

        // The side moved out by r: from ( r0 + r nr, y0 + r ny ) to ( r1 + r nr, y1 + r ny ).
        fp64 a_r = r0 + r * nr, a_y = y0 + r * ny;
        fp64 b_r = r1 + r * nr, b_y = y1 + r * ny;

        frustum_moments res = { 0, 0 };
        if( b_y > a_y ) {
          fp64 m_r = ( a_r + b_r ) / 2, m_y = ( a_y + b_y ) / 2;
          fp64 c     = ( b_y - a_y ) / 6;
          res.volume = c * ( a_r * a_r + 4 * m_r * m_r + b_r * b_r );
          res.moment = c * ( a_y * a_r * a_r + 4 * m_y * m_r * m_r + b_y * b_r * b_r );
        }
        frustum_moments lower = frustum_arc_moments( r0, y0, r, r * ny, false );
        frustum_moments upper = frustum_arc_moments( r1, y1, r, r * ny, true );
        res.volume += lower.volume + upper.volume;
        res.moment += lower.moment + upper.moment;
        return res;
      }

      // Height of the centre of mass of the rounded frustum above its bottom cap, for a frustum of
      // the given height with caps of radius r0 (bottom) and r1 (top), rounded by r. Exact for
      // r = 0; with rounding, within about 1e-7 of the size (checked against a brute-force
      // integration).
      inline fp64 frustum_centroid_height( fp64 height, fp64 r0, fp64 r1, fp64 r ) {
        frustum_moments m = frustum_rounded_moments( 0, height, r0, r1, r );
        if( m.volume <= 0 ) {
          return height / 2;
        }
        return m.moment / m.volume;
      }

      // The hull's vertex furthest in direction d: the dot products 4 at a time, the largest
      // kept per lane, then the first vertex that reaches the largest (the lowest index on a tie,
      // at every CPU level). The padding repeats vertex 0, so it never wins over it.
      inline vec4 hull_dots(
        const hull_data &h, std::size_t i, const vec4 &dx, const vec4 &dy, const vec4 &dz
      ) {
        vec4 x( h.x[i], h.x[i + 1], h.x[i + 2], h.x[i + 3] );
        vec4 y( h.y[i], h.y[i + 1], h.y[i + 2], h.y[i + 3] );
        vec4 z( h.z[i], h.z[i + 1], h.z[i + 2], h.z[i + 3] );
        return x * dx + y * dy + z * dz;
      }

      inline vec3 hull_support( const hull_data &h, const vec3 &d ) {
        vec4        dx( d.x ), dy( d.y ), dz( d.z );
        std::size_t n    = h.padded_count;
        vec4        best = hull_dots( h, 0, dx, dy, dz );
        for( std::size_t i = 4; i < n; i += 4 ) {
          best = emax( best, hull_dots( h, i, dx, dy, dz ) );
        }
        fp64 m = best( 0 );
        for( uint32 k = 1; k < 4; ++k ) {
          m = best( k ) > m ? best( k ) : m;
        }
        for( std::size_t i = 0; i < n; i += 4 ) {
          vec4 v = hull_dots( h, i, dx, dy, dz );
          for( uint32 k = 0; k < 4; ++k ) {
            if( v( k ) == m ) {
              return vec3( h.x[i + k], h.y[i + k], h.z[i + k] );
            }
          }
        }
        return vec3( h.x[0], h.y[0], h.z[0] ); // only with NaN in d or the vertices
      }

    } // namespace helpers
  } // namespace geometric
} // namespace styx
