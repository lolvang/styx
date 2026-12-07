#pragma once

// Explicit conversions shared by every SIMD path:
// - from the float storage (vec_union_f) to every vector/quat type. They only use portable code
//   (.s of vec_union_f is a plain SSE register, cvt_vec_union picks AVX or SSE itself, and copying
//   a whole vec_union stays SSE-only on MSVC). Lanes the target type does not have are zeroed:
//   vec2 keeps x and y, vec3 keeps x, y and z, vec4 and quat keep all four.
// - between the precisions of each matrix size, row by row through the vector conversions.
// The conversions from the double storage (vec_union) live in each path's own files.
// There are no operators that mix precisions: convert one operand first, e.g. vec2( v2f ).

namespace styx {

  // ---- float -> float (change of length) ----------------------------------------------------
#if defined( VECMATH_SCALAR )
  // Element by element: the scalar code reads the elements one by one, and the masked forms below
  // made MSVC's scalar build slower (benchmarks/chains, skinning, orthonormal: 13.8 -> 28 ns).
  inline vec2f::vec2f( const vec_union_f &d ) {
    s = d.s;
    z = 0;
    w = 0;
  }
  inline vec3f::vec3f( const vec_union_f &d ) {
    s = d.s;
    w = 0;
  }
#else
  // The unused lanes are zeroed in the register (and with a mask), never by element stores after
  // the whole-register write: the next load of the vector would wait for both stores (store
  // forwarding fails), as it did on MSVC.
  inline vec2f::vec2f( const vec_union_f &d ) { s = helpers::keep_xy_ps( d.s ); }
  inline vec3f::vec3f( const vec_union_f &d ) { s = helpers::keep_xyz_ps( d.s ); }
#endif
  inline vec4f::vec4f( const vec_union_f &d ) { s = d.s; }
  inline quatf::quatf( const vec_union_f &d ) { s = d.s; }

  // ---- float -> double ----------------------------------------------------------------------
#if defined( VECMATH_SCALAR )
  inline vec2::vec2( const vec_union_f &d ) {
    vec_union::operator=( helpers::cvt_vec_union( d.s ) );
    z = 0;
    w = 0;
  }
  inline vec3::vec3( const vec_union_f &d ) {
    vec_union::operator=( helpers::cvt_vec_union( d.s ) );
    w = 0;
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
  inline vec4::vec4( const vec_union_f &d ) {
    vec_union::operator=( helpers::cvt_vec_union( d.s ) );
  }
  inline quat::quat( const vec_union_f &d ) {
    vec_union::operator=( helpers::cvt_vec_union( d.s ) );
  }

  // ---- matrices: change of precision ----------------------------------------------------------
  inline mat2::mat2( const mat2f &m ) : mat2( vec2( m._r[0] ), vec2( m._r[1] ) ) {}
  inline mat2f::mat2f( const mat2 &m ) : mat2f( vec2f( m._r[0] ), vec2f( m._r[1] ) ) {}
  inline mat3::mat3( const mat3f &m ) : mat3( vec3( m._r[0] ), vec3( m._r[1] ), vec3( m._r[2] ) ) {}
  inline mat3f::mat3f( const mat3 &m )
  : mat3f( vec3f( m._r[0] ), vec3f( m._r[1] ), vec3f( m._r[2] ) ) {}
  inline mat4::mat4( const mat4f &m )
  : mat4( vec4( m._r[0] ), vec4( m._r[1] ), vec4( m._r[2] ), vec4( m._r[3] ) ) {}
  inline mat4f::mat4f( const mat4 &m )
  : mat4f( vec4f( m._r[0] ), vec4f( m._r[1] ), vec4f( m._r[2] ), vec4f( m._r[3] ) ) {}

} // namespace styx
