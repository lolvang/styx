#pragma once

// Explicit conversions from the float storage (vec_union_f) to every vector/quat type. They only
// use portable code (.s of vec_union_f is a plain SSE register, cvt_vec_union picks AVX or SSE
// itself, and copying a whole vec_union stays SSE-only on MSVC), so one definition serves every
// SIMD path. Lanes the target type does
// not have are zeroed: vec2 keeps x and y, vec3 keeps x, y and z, vec4 and quat keep all four.
// The conversions from the double storage (vec_union) live in each path's own files.

namespace styx {

  // ---- float -> float (change of length) ----------------------------------------------------
  inline vec2f::vec2f( const vec_union_f &d ) {
    s = d.s;
    z = 0;
    w = 0;
  }
  inline vec3f::vec3f( const vec_union_f &d ) {
    s = d.s;
    w = 0;
  }
  inline vec4f::vec4f( const vec_union_f &d ) { s = d.s; }
  inline quatf::quatf( const vec_union_f &d ) { s = d.s; }

  // ---- float -> double ----------------------------------------------------------------------
  inline vec2::vec2( const vec_union_f &d ) {
    vec_union::operator=( cvt_vec_union( d.s ) );
    z = 0;
    w = 0;
  }
  inline vec3::vec3( const vec_union_f &d ) {
    vec_union::operator=( cvt_vec_union( d.s ) );
    w = 0;
  }
  inline vec4::vec4( const vec_union_f &d ) { vec_union::operator=( cvt_vec_union( d.s ) ); }
  inline quat::quat( const vec_union_f &d ) { vec_union::operator=( cvt_vec_union( d.s ) ); }

} // namespace styx
