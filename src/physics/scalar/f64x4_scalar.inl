#pragma once

// The solvers' four lanes at the scalar level: four doubles (helpers/wide.inl).

namespace styx {
  namespace physics {
    namespace helpers {
      struct f64x4 {
        static constexpr uint32 width = 4;
        struct mask {
          bool m[4];
        };
        fp64 v[4];

        f64x4() = default;
        f64x4( fp64 a ) {
          for( int i = 0; i < 4; ++i ) {
            v[i] = a;
          }
        }
      };

      inline f64x4 operator+( const f64x4 &a, const f64x4 &b ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = a.v[i] + b.v[i];
        }
        return r;
      }
      inline f64x4 operator-( const f64x4 &a, const f64x4 &b ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = a.v[i] - b.v[i];
        }
        return r;
      }
      inline f64x4 operator*( const f64x4 &a, const f64x4 &b ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = a.v[i] * b.v[i];
        }
        return r;
      }
      inline f64x4 operator/( const f64x4 &a, const f64x4 &b ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = a.v[i] / b.v[i];
        }
        return r;
      }
      inline f64x4 lower( const f64x4 &a, const f64x4 &b ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = a.v[i] < b.v[i] ? a.v[i] : b.v[i];
        }
        return r;
      }
      inline f64x4 higher( const f64x4 &a, const f64x4 &b ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = a.v[i] > b.v[i] ? a.v[i] : b.v[i];
        }
        return r;
      }
      inline f64x4 root( const f64x4 &a ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = std::sqrt( a.v[i] );
        }
        return r;
      }
      inline f64x4 size_of( const f64x4 &a ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = std::fabs( a.v[i] );
        }
        return r;
      }
      // Fused where the target has it, as vecmath's scalar code.
      inline f64x4 mul_add( const f64x4 &a, const f64x4 &b, const f64x4 &c ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = styx::helpers::fmadd( a.v[i], b.v[i], c.v[i] );
        }
        return r;
      }
      inline f64x4 mul_take( const f64x4 &a, const f64x4 &b, const f64x4 &c ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = styx::helpers::fnmadd( a.v[i], b.v[i], c.v[i] );
        }
        return r;
      }
      inline f64x4 pick( const f64x4::mask &m, const f64x4 &a, const f64x4 &b ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = m.m[i] ? a.v[i] : b.v[i];
        }
        return r;
      }
      inline f64x4 only( const f64x4::mask &m, const f64x4 &a ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = m.m[i] ? a.v[i] : 0;
        }
        return r;
      }
      inline f64x4::mask above( const f64x4 &a, const f64x4 &b ) {
        f64x4::mask r;
        for( int i = 0; i < 4; ++i ) {
          r.m[i] = a.v[i] > b.v[i];
        }
        return r;
      }
      inline f64x4::mask both( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{
          { a.m[0] && b.m[0], a.m[1] && b.m[1], a.m[2] && b.m[2], a.m[3] && b.m[3] }
        };
      }
      inline f64x4::mask either( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{
          { a.m[0] || b.m[0], a.m[1] || b.m[1], a.m[2] || b.m[2], a.m[3] || b.m[3] }
        };
      }
      inline f64x4::mask only_not( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{
          { a.m[0] && !b.m[0], a.m[1] && !b.m[1], a.m[2] && !b.m[2], a.m[3] && !b.m[3] }
        };
      }
      inline uint32 bits_of( const f64x4::mask &a ) {
        return ( a.m[0] ? 1u : 0u ) | ( a.m[1] ? 2u : 0u ) | ( a.m[2] ? 4u : 0u ) |
               ( a.m[3] ? 8u : 0u );
      }
      inline f64x4 take_run( const fp64 *p ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = p[i];
        }
        return r;
      }
      inline fp64 total_of( const f64x4 &a ) { return ( a.v[0] + a.v[2] ) + ( a.v[1] + a.v[3] ); }
      inline void take4( const fp64 *const *p, f64x4 &x, f64x4 &y, f64x4 &z, f64x4 &w ) {
        for( int i = 0; i < 4; ++i ) {
          x.v[i] = p[i][0];
          y.v[i] = p[i][1];
          z.v[i] = p[i][2];
          w.v[i] = p[i][3];
        }
      }
      inline void give4(
        fp64 *const *p, const f64x4 &x, const f64x4 &y, const f64x4 &z, const f64x4 &w
      ) {
        for( int i = 0; i < 4; ++i ) {
          p[i][0] = x.v[i];
          p[i][1] = y.v[i];
          p[i][2] = z.v[i];
          p[i][3] = w.v[i];
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
