#pragma once

// Explicit conversions shared by every SIMD path:
// - from the float storage (vec_union_f) to every vector/quat type. They use only the registers
//   of the level (the elements in the scalar build; cvt_vec_union picks AVX, SSE or the elements
//   itself, and copying a whole vec_union stays SSE-only on MSVC). Lanes the target type does not
//   have are zeroed: vec2 keeps x and y, vec3 keeps x, y and z, vec4 and quat keep all four.
// - between the precisions of each matrix size, row by row through the vector conversions;
// - from quaternions to rotation matrices (mat3, mat4) and to rotation-and-translation matrices
//   (mat4).
// The conversions from the double storage (vec_union) live in each path's own files.
// There are no operators that mix precisions: convert one operand first, e.g. vec2( v2f ).

namespace styx {

  // ---- float -> float (change of length) ----------------------------------------------------
#if defined( VECMATH_SCALAR )
  // Element by element: the scalar code reads the elements one by one, and the masked forms below
  // made MSVC's scalar build slower (benchmarks/chains, skinning, orthonormal: 13.8 -> 28 ns).
  inline vec2f::vec2f( const vec_union_f &d ) {
    x = d.x;
    y = d.y;
    z = 0;
    w = 0;
  }
  inline vec3f::vec3f( const vec_union_f &d ) {
    x = d.x;
    y = d.y;
    z = d.z;
    w = 0;
  }
  inline vec4f::vec4f( const vec_union_f &d ) { vec_union_f::operator=( d ); }
  inline quatf::quatf( const vec_union_f &d ) { vec_union_f::operator=( d ); }
#elif defined( VECMATH_HAS_NEON )
  inline vec2f::vec2f( const vec_union_f &d ) { s = neon::keep_xy_f32( d.s ); }
  inline vec3f::vec3f( const vec_union_f &d ) { s = neon::keep_xyz_f32( d.s ); }
  inline vec4f::vec4f( const vec_union_f &d ) { s = d.s; }
  inline quatf::quatf( const vec_union_f &d ) { s = d.s; }
#else
  // The unused lanes are zeroed in the register (and with a mask), never by element stores after
  // the whole-register write: the next load of the vector would wait for both stores (store
  // forwarding fails), as it did on MSVC.
  inline vec2f::vec2f( const vec_union_f &d ) { s = helpers::keep_xy_ps( d.s ); }
  inline vec3f::vec3f( const vec_union_f &d ) { s = helpers::keep_xyz_ps( d.s ); }
  inline vec4f::vec4f( const vec_union_f &d ) { s = d.s; }
  inline quatf::quatf( const vec_union_f &d ) { s = d.s; }
#endif

  // ---- float -> double ----------------------------------------------------------------------
#if defined( VECMATH_SCALAR )
  inline vec2::vec2( const vec_union_f &d ) {
    x = d.x;
    y = d.y;
    z = 0;
    w = 0;
  }
  inline vec3::vec3( const vec_union_f &d ) {
    x = d.x;
    y = d.y;
    z = d.z;
    w = 0;
  }
#elif defined( VECMATH_HAS_NEON )
  inline vec2::vec2( const vec_union_f &d ) {
    h[0] = vcvt_f64_f32( vget_low_f32( d.s ) );
    h[1] = vdupq_n_f64( 0.0 );
  }
  inline vec3::vec3( const vec_union_f &d ) {
    h[0] = vcvt_f64_f32( vget_low_f32( d.s ) );
    h[1] = neon::zero_hi_f64( vcvt_high_f64_f32( d.s ) );
  }
#else
  // Zeroed before the conversion: +0 float converts to +0 double.
  inline vec2::vec2( const vec_union_f &d ) {
    vec_union::operator=( helpers::cvt_vec_union( helpers::keep_xy_ps( d.s ) ) );
  }
  inline vec3::vec3( const vec_union_f &d ) {
    vec_union::operator=( helpers::cvt_vec_union( helpers::keep_xyz_ps( d.s ) ) );
  }
#endif
  inline vec4::vec4( const vec_union_f &d ) { vec_union::operator=( helpers::cvt_vec_union( d ) ); }
  inline quat::quat( const vec_union_f &d ) { vec_union::operator=( helpers::cvt_vec_union( d ) ); }

  // ---- matrices: change of precision ----------------------------------------------------------
  inline mat2::mat2( const mat2f &m ) : mat2( vec2( m( 0 ) ), vec2( m( 1 ) ) ) {}
  inline mat2f::mat2f( const mat2 &m ) : mat2f( vec2f( m( 0 ) ), vec2f( m( 1 ) ) ) {}
  inline mat3::mat3( const mat3f &m ) : mat3( vec3( m._r[0] ), vec3( m._r[1] ), vec3( m._r[2] ) ) {}
  inline mat3f::mat3f( const mat3 &m )
  : mat3f( vec3f( m._r[0] ), vec3f( m._r[1] ), vec3f( m._r[2] ) ) {}
  inline mat4::mat4( const mat4f &m )
  : mat4( vec4( m._r[0] ), vec4( m._r[1] ), vec4( m._r[2] ), vec4( m._r[3] ) ) {}
  inline mat4f::mat4f( const mat4 &m )
  : mat4f( vec4f( m._r[0] ), vec4f( m._r[1] ), vec4f( m._r[2] ), vec4f( m._r[3] ) ) {}

  // ---- matrices from quaternions --------------------------------------------------------------
  namespace helpers {
    // The matrix types from a rotation's elements, row by row, and a translation (mat4 only).
    inline mat3 quat_matrix_of(
      const mat3 *, fp64 a, fp64 b, fp64 c, fp64 d, fp64 e, fp64 f, fp64 g, fp64 h, fp64 k, fp64,
      fp64, fp64
    ) {
      return mat3( a, b, c, d, e, f, g, h, k );
    }
    inline mat3f quat_matrix_of(
      const mat3f *, fp32 a, fp32 b, fp32 c, fp32 d, fp32 e, fp32 f, fp32 g, fp32 h, fp32 k, fp32,
      fp32, fp32
    ) {
      return mat3f( a, b, c, d, e, f, g, h, k );
    }
    inline mat4 quat_matrix_of(
      const mat4 *, fp64 a, fp64 b, fp64 c, fp64 d, fp64 e, fp64 f, fp64 g, fp64 h, fp64 k, fp64 tx,
      fp64 ty, fp64 tz
    ) {
      return mat4( a, b, c, tx, d, e, f, ty, g, h, k, tz, 0, 0, 0, 1 );
    }
    inline mat4f quat_matrix_of(
      const mat4f *, fp32 a, fp32 b, fp32 c, fp32 d, fp32 e, fp32 f, fp32 g, fp32 h, fp32 k,
      fp32 tx, fp32 ty, fp32 tz
    ) {
      return mat4f( a, b, c, tx, d, e, f, ty, g, h, k, tz, 0, 0, 0, 1 );
    }

    // The rotation matrix of q = ( i, j, k, r ), with translation t in a mat4:
    //   [ rr + ii - jj - kk   2 ( ij - rk )       2 ( ik + rj )     ]
    //   [ 2 ( ij + rk )       rr - ii + jj - kk   2 ( jk - ri )     ]
    //   [ 2 ( ik - rj )       2 ( jk + ri )       rr - ii - jj + kk ]
    // Every element is quadratic in q, so for |q| != 1 the matrix is the rotation scaled by |q|^2,
    // as rotate's sandwich product. Each sum of two products is fmadd / fmsub (fused with
    // VECMATH_HAS_FMA), the doubling is exact. Shared by every level: one formula, the same bits.
    // The matrix is returned by value, never through an array of elements: MSVC at v3 doesn't
    // always inline this, and reading such an array back a row at a time (8 or 16 bytes from
    // separate 4- or 8-byte stores) defeats store forwarding: 12.4 against 5.6 ns per mat4f( q, t )
    // and its use (benchmarks/simulation, MSVC v3, 2026-12-08).
    template <class M, class F> inline M quat_matrix( F i, F j, F k, F r, F tx, F ty, F tz ) {
      F d0 = fmadd( r, r, i * i ), d1 = fmadd( j, j, k * k );
      F d2 = fmadd( r, r, j * j ), d3 = fmadd( i, i, k * k );
      F d4 = fmadd( r, r, k * k ), d5 = fmadd( i, i, j * j );
      F ij = fmsub( i, j, r * k ), ji = fmadd( i, j, r * k );
      F ik = fmadd( i, k, r * j ), ki = fmsub( i, k, r * j );
      F jk = fmsub( j, k, r * i ), kj = fmadd( j, k, r * i );
      return quat_matrix_of(
        static_cast<const M *>( nullptr ), d0 - d1, ij + ij, ik + ik, ji + ji, d2 - d3, jk + jk,
        ki + ki, kj + kj, d4 - d5, tx, ty, tz
      );
    }
  } // namespace helpers

  inline mat3::mat3( const quat &q )
  : mat3( helpers::quat_matrix<mat3, fp64>( q.i, q.j, q.k, q.r, 0, 0, 0 ) ) {}
  inline mat3f::mat3f( const quatf &q )
  : mat3f( helpers::quat_matrix<mat3f, fp32>( q.i, q.j, q.k, q.r, 0, 0, 0 ) ) {}
  inline mat4::mat4( const quat &q )
  : mat4( helpers::quat_matrix<mat4, fp64>( q.i, q.j, q.k, q.r, 0, 0, 0 ) ) {}
  inline mat4f::mat4f( const quatf &q )
  : mat4f( helpers::quat_matrix<mat4f, fp32>( q.i, q.j, q.k, q.r, 0, 0, 0 ) ) {}
  inline mat4::mat4( const quat &q, const vec3 &t )
  : mat4( helpers::quat_matrix<mat4, fp64>( q.i, q.j, q.k, q.r, t.x, t.y, t.z ) ) {}
  inline mat4f::mat4f( const quatf &q, const vec3f &t )
  : mat4f( helpers::quat_matrix<mat4f, fp32>( q.i, q.j, q.k, q.r, t.x, t.y, t.z ) ) {}

} // namespace styx
