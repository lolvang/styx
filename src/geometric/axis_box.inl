#pragma once
#include <cmath>

#include "helpers/axis_box_helpers.inl"

namespace styx {
  namespace geometric {
    inline axis_box box_of( const vec3 &position, const quat &rotation, const shape_core &core ) {
      const quat back      = conj( rotation );
      const fp64 at[3]     = { position.x, position.y, position.z };
      const vec3 axis[3]   = { vec3( 1, 0, 0 ), vec3( 0, 1, 0 ), vec3( 0, 0, 1 ) };
      const bool symmetric = helpers::is_symmetric( core.type );
      axis_box   r;
      for( uint32 k = 0; k < 3; ++k ) {
        const vec3 u    = rotate( axis[k], back ); // the world's axis in the body's frame
        const fp64 up   = dot( support( core, u ), u );
        const fp64 down = symmetric ? up : -dot( support( core, -u ), u );
        r.upper[k]      = at[k] + up;
        r.lower[k]      = at[k] - down;
      }
      return r;
    }

    inline axis_box box_of( const shape &s ) { return box_of( s.position, s.rotation, s.core ); }

    inline axis_box grown( axis_box b, fp64 by ) {
      for( uint32 k = 0; k < 3; ++k ) {
        b.lower[k] -= by;
        b.upper[k] += by;
      }
      return b;
    }

    inline axis_box swept( axis_box b, const vec3 &d ) {
      const fp64 by[3] = { d.x, d.y, d.z };
      for( uint32 k = 0; k < 3; ++k ) {
        b.lower[k] += by[k] < 0 ? by[k] : 0;
        b.upper[k] += by[k] > 0 ? by[k] : 0;
      }
      return b;
    }

    inline void shift_box( axis_box &b, const vec3 &by ) {
      const fp64 d[3] = { by.x, by.y, by.z };
      for( uint32 k = 0; k < 3; ++k ) {
        b.lower[k] += d[k];
        b.upper[k] += d[k];
      }
    }

    inline void shift_box( axis_boxf &b, const vec3 &by ) {
      const fp64 d[3] = { by.x, by.y, by.z };
      for( uint32 k = 0; k < 3; ++k ) {
        b.lower[k] = helpers::rounded_down( b.lower[k] + d[k] );
        b.upper[k] = helpers::rounded_up( b.upper[k] + d[k] );
      }
    }

    inline bool boxes_meet( const axis_box &a, const axis_box &b ) {
      bool meet = true;
      for( uint32 k = 0; k < 3; ++k ) {
        meet = meet & ( a.lower[k] <= b.upper[k] ) & ( b.lower[k] <= a.upper[k] );
      }
      return meet;
    }

    inline bool in_box( const vec3 &p, const axis_box &b, fp64 gap ) {
      const fp64 at[3] = { p.x, p.y, p.z };
      bool       in    = true;
      for( uint32 k = 0; k < 3; ++k ) {
        in = in & ( at[k] >= b.lower[k] - gap ) & ( at[k] <= b.upper[k] + gap );
      }
      return in;
    }

    inline bool holds( const axis_boxf &a, const axis_box &b ) {
      bool in = true;
      for( uint32 k = 0; k < 3; ++k ) {
        in = in & ( fp64( a.lower[k] ) <= b.lower[k] ) & ( b.upper[k] <= fp64( a.upper[k] ) );
      }
      return in;
    }

    inline axis_boxf rounded_out( const axis_box &b ) {
      axis_boxf r = { { 0, 0, 0 }, { 0, 0, 0 } };
      for( uint32 k = 0; k < 3; ++k ) {
        if( !( b.lower[k] <= b.upper[k] ) ) {
          return axis_boxf{ { 0, 0, 0 }, { 0, 0, 0 } };
        }
        r.lower[k] = helpers::rounded_down( b.lower[k] );
        r.upper[k] = helpers::rounded_up( b.upper[k] );
      }
      return r;
    }

    inline axis_boxf empty_box() {
      return axis_boxf{
        { helpers::beyond_all, helpers::beyond_all, helpers::beyond_all },
        { -helpers::beyond_all, -helpers::beyond_all, -helpers::beyond_all }
      };
    }

    inline axis_box joined( const axis_box &a, const axis_box &b ) {
      axis_box r;
      for( uint32 k = 0; k < 3; ++k ) {
        r.lower[k] = a.lower[k] < b.lower[k] ? a.lower[k] : b.lower[k];
        r.upper[k] = a.upper[k] > b.upper[k] ? a.upper[k] : b.upper[k];
      }
      return r;
    }

    inline axis_boxf joined( const axis_boxf &a, const axis_boxf &b ) {
      axis_boxf r;
      for( uint32 k = 0; k < 3; ++k ) {
        r.lower[k] = a.lower[k] < b.lower[k] ? a.lower[k] : b.lower[k];
        r.upper[k] = a.upper[k] > b.upper[k] ? a.upper[k] : b.upper[k];
      }
      return r;
    }

    inline fp32 area_of( const axis_boxf &b ) {
      const fp32 x = b.upper[0] - b.lower[0], y = b.upper[1] - b.lower[1];
      const fp32 z = b.upper[2] - b.lower[2];
      return x < 0 ? 0 : x * y + y * z + z * x;
    }
  } // namespace geometric
} // namespace styx
