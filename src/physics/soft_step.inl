#pragma once

#include "helpers/soft_step_helpers.inl"

namespace styx {
  namespace physics {
    inline void soft_step( world &w, fp64 dt, const soft_options &o, mem::arena_ref scratch ) {
#if defined( VECMATH_HAS_AVX512 )
      if( o.lanes >= 8 ) {
        helpers::soft_step_in_lanes<helpers::f64x8>( w, dt, o, scratch );
        return;
      }
#endif
      helpers::soft_step_in_lanes<helpers::f64x4>( w, dt, o, scratch );
    }
  } // namespace physics
} // namespace styx
