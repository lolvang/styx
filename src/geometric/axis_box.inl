#pragma once
#include <cmath>

#include "helpers/axis_box_helpers.inl"

namespace styx {
  namespace geometric {
    namespace helpers {
      // combined_helpers.inl
      axis_box combined_box( const vec3 &position, const quat &rotation, const shape_core &core );
    } // namespace helpers

    inline axis_box box_of( const vec3 &position, const quat &rotation, const shape_core &core ) {
      if( is_combined( core ) ) {
        return helpers::combined_box( position, rotation, core );
      }
      const batch::extents_res e = helpers::extents_of( rotation, core );
      return axis_box{
        position + e.least - vec3( core.radius ), position + e.most + vec3( core.radius )
      };
    }

    inline axis_box box_of( const shape &s ) { return box_of( s.position, s.rotation, s.core ); }

    inline axis_box grown( axis_box b, fp64 by ) {
      return axis_box{ b.lower - vec3( by ), b.upper + vec3( by ) };
    }

    inline axis_box swept( axis_box b, const vec3 &d ) {
      const vec3 none( 0, 0, 0 );
      return axis_box{ b.lower + emin( d, none ), b.upper + emax( d, none ) };
    }

    inline void shift_box( axis_box &b, const vec3 &by ) {
      b.lower += by;
      b.upper += by;
    }

    inline void shift_box( axis_boxf &b, const vec3 &by ) {
      b.lower = helpers::rounded_down( vec3( b.lower ) + by );
      b.upper = helpers::rounded_up( vec3( b.upper ) + by );
    }

    // These compare both corners always, without a branch in between; as numbers, since compilers
    // warn of & between bools.
    inline bool boxes_meet( const axis_box &a, const axis_box &b ) {
      const int below = all_at_most( a.lower, b.upper );
      const int above = all_at_most( b.lower, a.upper );
      return ( below & above ) != 0;
    }

    inline bool in_box( const vec3 &p, const axis_box &b, fp64 gap ) {
      const int above = all_at_most( b.lower - vec3( gap ), p );
      const int below = all_at_most( p, b.upper + vec3( gap ) );
      return ( above & below ) != 0;
    }

    inline bool holds( const axis_boxf &a, const axis_box &b ) {
      const int lower = all_at_most( vec3( a.lower ), b.lower );
      const int upper = all_at_most( b.upper, vec3( a.upper ) );
      return ( lower & upper ) != 0;
    }

    inline axis_boxf rounded_out( const axis_box &b ) {
      if( !all_at_most( b.lower, b.upper ) ) {
        return axis_boxf{ vec3f( 0, 0, 0 ), vec3f( 0, 0, 0 ) };
      }
      return axis_boxf{ helpers::rounded_down( b.lower ), helpers::rounded_up( b.upper ) };
    }

    inline axis_boxf empty_box() {
      return axis_boxf{ vec3f( helpers::beyond_all ), vec3f( -helpers::beyond_all ) };
    }

    inline axis_box joined( const axis_box &a, const axis_box &b ) {
      return axis_box{ emin( a.lower, b.lower ), emax( a.upper, b.upper ) };
    }

    inline axis_boxf joined( const axis_boxf &a, const axis_boxf &b ) {
      return axis_boxf{ emin( a.lower, b.lower ), emax( a.upper, b.upper ) };
    }

    inline fp32 area_of( const axis_boxf &b ) {
      const vec3f d = b.upper - b.lower;
      return d.x < 0 ? 0 : d.x * d.y + d.y * d.z + d.z * d.x;
    }
  } // namespace geometric
} // namespace styx
