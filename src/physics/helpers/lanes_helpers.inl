#pragma once

#include "../../batch/batch.h"

// One field of a struct per lane: take_field<F>( bodies, &body::velocity ).

namespace styx {
  namespace physics {
    namespace helpers {
      using namespace batch::wide;

      template <class F, class T>
      STYX_FORCE_INLINE F take_field( const T *const *p, fp64 T::*field ) {
        F r;
        for( uint32 i = 0; i < F::width; ++i ) {
          set_lane( r, i, p[i]->*field );
        }
        return r;
      }
      template <class F, class T>
      STYX_FORCE_INLINE vec3x<F> take_field( const T *const *p, vec3 T::*field ) {
        const vec3 *at[F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          at[i] = &( p[i]->*field );
        }
        return take_vec3<F>( at );
      }
      template <class F, class T>
      STYX_FORCE_INLINE sym3x<F> take_field( const T *const *p, mat3 T::*field ) {
        const mat3 *at[F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          at[i] = &( p[i]->*field );
        }
        return take_sym3<F>( at );
      }
      template <class F, class T>
      STYX_FORCE_INLINE void give_field( T *const *p, vec3 T::*field, const vec3x<F> &a ) {
        vec3 *at[F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          at[i] = &( p[i]->*field );
        }
        give_vec3( at, a );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
