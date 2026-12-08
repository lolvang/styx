// The kernels of the chains benchmark: small computations as they appear in real code (graphics,
// animation, physics, geometry, filtering), each written once as a template over the value types
// of a precision (chains.cpp's Float and Double, and count.h's counting types). Each takes its
// inputs from the pools in In for input index i and stores its results through o. README.md says
// where each kernel comes from.
//
// Written as the code would be: results flow from operation to operation, so a kernel is a small
// graph of dependent operations with branches, not one operation repeated. Element reads (get_x),
// building vectors and matrices from parts (make_v4, make_m3) and scalar arithmetic count as
// operations too. No data-dependent branches: where real code would branch, it takes a min / max
// or a sign (sign_of), so every input runs the same operations.
#pragma once

#define KTYPES( T )          \
  typedef typename T::S  S;  \
  typedef typename T::V2 V2; \
  typedef typename T::V3 V3; \
  typedef typename T::V4 V4; \
  typedef typename T::Q  Q;  \
  typedef typename T::M2 M2; \
  typedef typename T::M3 M3; \
  typedef typename T::M4 M4;

// The input pools: [slot][input index].
template <class T> struct In {
  KTYPES( T )
  S  s[4][NI];   // in [0.5, 2]
  S  dt[NI];     // time steps in [0.005, 0.02]
  V2 v2[4][NI];  // elements in [-1, 1]
  V3 v3[6][NI];  // elements in [-1, 1]
  V3 n3[2][NI];  // unit vectors
  V4 v4[8][NI];  // elements in [-1, 1]
  Q  q[4][NI];   // unit quaternions
  M2 m2[4][NI];  // near the identity
  M3 m3[4][NI];  // near the identity
  M4 m4[8][NI];  // near the identity
  V2 tri[3][NI]; // a triangle near (0, 0), (1, 0), (0, 1)
  V3 tet[4][NI]; // a tetrahedron near the origin and the three unit points
};

// --- graphics -------------------------------------------------------------------------------

// Vertex transform: position to clip space, normal by the normal matrix.
template <class T> inline void k_vertex_transform( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V4 clip = ld( in.m4[0][i] ) * make_v4( ld( in.v3[0][i] ), S( 1 ) );
  V3 n    = norm( ld( in.m3[0][i] ) * ld( in.v3[1][i] ) );
  st( o, clip );
  st( o, n );
}

// The same with the transform as rotation quaternion, uniform scale and translation.
template <class T> inline void k_vertex_transform_q( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  Q q = ld( in.q[0][i] );
  st( o, rotate( ld( in.v3[0][i] ) * ld( in.s[0][i] ), q ) + ld( in.v3[2][i] ) );
  st( o, rotate( ld( in.n3[0][i] ), q ) );
}

// The same with rotate_fast.
template <class T> inline void k_vertex_transform_qf( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  Q q = ld( in.q[0][i] );
  st( o, rotate_fast( ld( in.v3[0][i] ) * ld( in.s[0][i] ), q ) + ld( in.v3[2][i] ) );
  st( o, rotate_fast( ld( in.n3[0][i] ), q ) );
}

// Linear blend skinning with four bones: the blended matrix, then position and normal.
template <class T> inline void k_skinning( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  M4 m = ld( in.m4[0][i] ) * ld( in.s[0][i] ) + ld( in.m4[1][i] ) * ld( in.s[1][i] ) +
         ld( in.m4[2][i] ) * ld( in.s[2][i] ) + ld( in.m4[3][i] ) * ld( in.s[3][i] );
  V4 p = m * make_v4( ld( in.v3[0][i] ), S( 1 ) );
  V4 n = m * make_v4( ld( in.n3[0][i] ), S( 0 ) );
  st( o, p );
  st( o, norm( xyz( n ) ) );
}

// Skinning pairs. The two kernels above and below are what each form costs as usually written:
// the blended matrix is used as it is (it is no rotation: the candy-wrapper artefact), the blended
// quaternion is sign-aligned and normalised (a true rotation). Two fair pairs besides:
//  - the same cost and result: k_skinning (matrices as they are) against k_skinning_q_scaled
//    (rotations blended without normalising, the hemisphere alignment done beforehand per bone,
//    as engines do; rotate( v, q ) is q v q*, so it scales by |q|^2, and dividing by dot( q, q )
//    gives exactly the normalised result without a square root);
//  - the same quality, a rigid rotation either way: k_skinning_ortho (blended 3x3 rotation
//    orthonormalised by Gram-Schmidt, translations blended) against k_skinning_q.

template <class T> inline void k_skinning_q_scaled( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  Q  q = ld( in.q[0][i] ) * ld( in.s[0][i] );
  V3 t = ld( in.v3[2][i] ) * ld( in.s[0][i] );
  for( int b = 1; b < 4; ++b ) {
    q = q + ld( in.q[b][i] ) * ld( in.s[b][i] );
    t = t + ld( in.v3[b + 2 > 5 ? 5 : b + 2][i] ) * ld( in.s[b][i] );
  }
  S inv = S( 1 ) / dot( q, q );
  st( o, rotate( ld( in.v3[0][i] ), q ) * inv + t );
  st( o, rotate( ld( in.n3[0][i] ), q ) * inv );
}

template <class T> inline void k_skinning_ortho( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  M3 r = ld( in.m3[0][i] ) * ld( in.s[0][i] );
  V3 t = ld( in.v3[2][i] ) * ld( in.s[0][i] );
  for( int b = 1; b < 4; ++b ) {
    r = r + ld( in.m3[b][i] ) * ld( in.s[b][i] );
    t = t + ld( in.v3[b + 2 > 5 ? 5 : b + 2][i] ) * ld( in.s[b][i] );
  }
  V3 r0 = norm( get_row( r, 0 ) );
  V3 r1 = get_row( r, 1 );
  r1    = norm( r1 - r0 * dot( r0, r1 ) );
  M3 ro = make_m3( r0, r1, cross( r0, r1 ) );
  st( o, ro * ld( in.v3[0][i] ) + t );
  st( o, ro * ld( in.n3[0][i] ) );
}

// The same with quaternion bones (rotation and translation): the rotations blended along the
// shorter arc and normalised, the translations blended, then position and normal.
template <class T> inline void k_skinning_q( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  Q  q0 = ld( in.q[0][i] );
  Q  q  = q0 * ld( in.s[0][i] );
  V3 t  = ld( in.v3[2][i] ) * ld( in.s[0][i] );
  for( int b = 1; b < 4; ++b ) {
    Q qb = ld( in.q[b][i] );
    q    = q + qb * ( ld( in.s[b][i] ) * sign_of( dot( q0, qb ) ) );
    t    = t + ld( in.v3[b + 2 > 5 ? 5 : b + 2][i] ) * ld( in.s[b][i] );
  }
  q = norm( q );
  st( o, rotate( ld( in.v3[0][i] ), q ) + t );
  st( o, rotate( ld( in.n3[0][i] ), q ) );
}

// The normal matrix of an object (inverse transpose of its linear part) and one normal.
template <class T> inline void k_normal_matrix( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  M3 nm = transpose( inverse( ld( in.m3[0][i] ) ) );
  st( o, nm );
  st( o, norm( nm * ld( in.n3[0][i] ) ) );
}

// The normal by the inverse from the left (row vector): n M^-1 is ( M^-T ) n, so the transpose of
// the normal matrix is never formed.
template <class T> inline void k_normal_inverse( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  st( o, norm( ld( in.n3[0][i] ) * inverse( ld( in.m3[0][i] ) ) ) );
}

// A tangent to world space for normal mapping, with the handedness flipped where the transform
// mirrors (negative determinant), as engines pass it to shaders.
template <class T> inline void k_tangent_world( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  M4 m = ld( in.m4[0][i] );
  V4 t = ld( in.v4[0][i] );
  V3 w = norm( xyz( m * make_v4( xyz( t ), S( 0 ) ) ) );
  st( o, make_v4( w, get_w( t ) * sign_of( determinant( m ) ) ) );
}

// Frustum culling of a bounding sphere against one plane given in the object's local space: the
// plane to world space as a row vector times the inverse transform, normalised by the length of
// its normal, then the signed distance of the sphere's centre.
template <class T> inline void k_plane_sphere( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V4 pw = ld( in.v4[0][i] ) * inverse( ld( in.m4[0][i] ) );
  V4 pl = pw * ( S( 1 ) / len( xyz( pw ) ) );
  S  d  = dot( pl, make_v4( ld( in.v3[0][i] ), S( 1 ) ) );
  st( o, pl );
  st( o, sign_of( d + ld( in.s[0][i] ) ) );
}

// Levels on an RGBA colour (black and white points), clamped to [0, 1], then premultiplied alpha.
template <class T> inline void k_levels( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V4 black = ld( in.v4[1][i] ) * S( 0.1 );
  V4 white = make_v4( ld( in.s[0][i] ), ld( in.s[1][i] ), ld( in.s[2][i] ), ld( in.s[3][i] ) );
  V4 c     = clamp( ( ld( in.v4[0][i] ) - black ) / ( white - black ), V4( S( 0 ) ), V4( S( 1 ) ) );
  S  a     = get_w( c );
  st( o, make_v4( xyz( c ) * a, a ) );
}

// Reinhard tone mapping on the luminance (Reinhard et al. 2002), the colour clamped to [0, 1].
template <class T> inline void k_tone_map( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V3 c = emax( ld( in.v3[0][i] ), V3( S( 0 ) ) ) * ld( in.s[0][i] );
  S  l = dot( c, make_v3( S( 0.2126 ), S( 0.7152 ), S( 0.0722 ) ) );
  st( o, clamp( c * ( S( 1 ) / ( S( 1 ) + l ) ), V3( S( 0 ) ), V3( S( 1 ) ) ) );
}

// A pixel to texture coordinates (divided by the resolution, clamped to the texture) and a
// vignette from its distance to the centre, applied to a colour.
template <class T> inline void k_vignette( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V2 res = make_v2( ld( in.s[0][i] ), ld( in.s[1][i] ) );
  V2 uv  = clamp( ld( in.v2[0][i] ) / res, V2( S( 0 ) ), V2( S( 1 ) ) );
  S  r   = len( uv - V2( S( 0.5 ) ) );
  st( o, uv );
  st( o, ld( in.v3[0][i] ) * max_( S( 1 ) - r * r * S( 1.5 ), S( 0 ) ) );
}

// A triangle's unit normal and area.
template <class T> inline void k_face_normal( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V3 a = ld( in.v3[0][i] );
  V3 c = cross( ld( in.v3[1][i] ) - a, ld( in.v3[2][i] ) - a );
  st( o, norm( c ) );
  st( o, len( c ) * S( 0.5 ) );
}

// Ray against triangle (Moller-Trumbore), without the early outs: t, u and v.
template <class T> inline void k_ray_triangle( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V3 v0  = ld( in.v3[0][i] );
  V3 e1  = ld( in.v3[1][i] ) - v0;
  V3 e2  = ld( in.v3[2][i] ) - v0;
  V3 d   = ld( in.n3[0][i] );
  V3 p   = cross( d, e2 );
  S  inv = S( 1 ) / dot( e1, p );
  V3 t   = ld( in.v3[3][i] ) - v0;
  V3 q   = cross( t, e1 );
  st( o, make_v3( dot( e2, q ) * inv, dot( t, p ) * inv, dot( d, q ) * inv ) );
}

// Ray against box (slab test): entry and exit distance.
template <class T> inline void k_ray_box( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V3 org  = ld( in.v3[0][i] );
  V3 inv  = S( 1 ) / ld( in.n3[0][i] );
  V3 t0   = ( ld( in.v3[1][i] ) - org ) * inv;
  V3 t1   = ( ld( in.v3[2][i] ) - org ) * inv;
  V3 tmin = emin( t0, t1 );
  V3 tmax = emax( t0, t1 );
  st( o, max_( max_( get_x( tmin ), get_y( tmin ) ), get_z( tmin ) ) );
  st( o, min_( min_( get_x( tmax ), get_y( tmax ) ), get_z( tmax ) ) );
}

// Ray against sphere: the nearer hit distance (the root clamped at a miss).
template <class T> inline void k_ray_sphere( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V3 oc   = ld( in.v3[0][i] ) - ld( in.v3[1][i] );
  S  b    = dot( oc, ld( in.n3[0][i] ) );
  S  r    = ld( in.s[0][i] );
  S  c    = dot( oc, oc ) - r * r;
  S  disc = b * b - c;
  st( o, -b - sqrt_( max_( disc, S( 0 ) ) ) );
}

// Blinn-Phong shading at one point and light, the specular power 8 by squaring.
template <class T> inline void k_blinn_phong( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V3 p  = ld( in.v3[0][i] );
  V3 n  = ld( in.n3[0][i] );
  V3 l  = norm( ld( in.v3[1][i] ) - p );
  V3 v  = norm( ld( in.v3[2][i] ) - p );
  V3 h  = norm( l + v );
  S  df = max_( dot( n, l ), S( 0 ) );
  S  sp = max_( dot( n, h ), S( 0 ) );
  S  s2 = sp * sp;
  S  s4 = s2 * s2;
  st( o, ld( in.v3[3][i] ) * df + ld( in.v3[4][i] ) * ( s4 * s4 ) );
}

// Look-at view matrix from eye, target and up.
template <class T> inline void k_look_at( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V3 eye = ld( in.v3[0][i] );
  V3 f   = norm( ld( in.v3[1][i] ) - eye );
  V3 r   = norm( cross( f, ld( in.n3[0][i] ) ) );
  V3 u   = cross( r, f );
  st(
    o, make_m4(
         make_v4( r, -dot( r, eye ) ), make_v4( u, -dot( u, eye ) ), make_v4( -f, dot( f, eye ) ),
         make_v4( S( 0 ), S( 0 ), S( 0 ), S( 1 ) )
       )
  );
}

// An orbiting camera, as third-person and editor cameras do: the yaw advances with time, the
// orientation is built from yaw and pitch angles, and the eye sits at the end of the camera's arm
// turned by it. The only kernel with trigonometry: each angle takes a sin_cos.
template <class T> inline void k_orbit_camera( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  S yaw   = ld( in.s[0][i] ) * S( 3 ) + ld( in.s[1][i] ) * ld( in.dt[i] );
  S pitch = ld( in.s[2][i] ) * S( 0.5 ) - S( 0.5 );
  Q q     = rot_y( yaw ) * rot_x( pitch );
  st( o, ld( in.v3[0][i] ) + rotate( ld( in.v3[1][i] ), q ) );
  st( o, q );
}

// An object's model-view-projection matrix: the view as the inverse of the camera's matrix.
template <class T> inline void k_mvp( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  M4 view = inverse( ld( in.m4[0][i] ) );
  st( o, ld( in.m4[1][i] ) * view * ld( in.m4[2][i] ) );
}

// A point to screen coordinates: clip space, perspective divide, viewport.
template <class T> inline void k_project( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V4 clip = ld( in.m4[0][i] ) * make_v4( ld( in.v3[0][i] ), S( 1 ) );
  V4 ndc  = clip * ( S( 1 ) / get_w( clip ) );
  st( o, make_v2( get_x( ndc ), get_y( ndc ) ) * ld( in.s[0][i] ) + ld( in.v2[0][i] ) );
  st( o, get_z( ndc ) );
}

// A camera ray through a pixel: the view direction turned by the camera's orientation.
template <class T> inline void k_camera_ray( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V2 px = ld( in.v2[0][i] );
  st( o, norm( rotate( make_v3( get_x( px ), get_y( px ), S( -1 ) ), ld( in.q[0][i] ) ) ) );
}

// --- animation -------------------------------------------------------------------------------

// Local to model space along a chain of four bones (rotation, translation, uniform scale).
template <class T> inline void k_bone_chain_quat( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  Q  q = ld( in.q[0][i] );
  V3 p = ld( in.v3[0][i] );
  S  s = ld( in.s[0][i] );
  for( int b = 1; b < 4; ++b ) {
    p = p + rotate( ld( in.v3[b][i] ) * s, q );
    q = q * ld( in.q[b][i] );
    s = s * ld( in.s[b][i] );
    st( o, p );
    st( o, q );
  }
}

// The same chain as matrices, then each bone's skinning matrix (times its inverse bind matrix).
template <class T> inline void k_bone_chain_mat4( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  M4 w = ld( in.m4[0][i] );
  for( int b = 1; b < 4; ++b ) {
    w = w * ld( in.m4[b][i] );
    st( o, w * ld( in.m4[b + 3][i] ) );
  }
}

// Blending two poses of a joint: normalised lerp along the shorter arc.
template <class T> inline void k_nlerp( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  Q a = ld( in.q[0][i] );
  Q b = ld( in.q[1][i] );
  S t = ld( in.s[0][i] ) * S( 0.5 );
  st( o, norm( a * ( S( 1 ) - t ) + b * ( t * sign_of( dot( a, b ) ) ) ) );
}

// The same with the rotations as vec4, as shaders and GPU-side code store them.
template <class T> inline void k_nlerp_v4( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V4 a = ld( in.v4[0][i] );
  V4 b = ld( in.v4[1][i] );
  S  t = ld( in.s[0][i] ) * S( 0.5 );
  st( o, norm( a * ( S( 1 ) - t ) + b * ( t * sign_of( dot( a, b ) ) ) ) );
}

// Dual quaternion skinning with four bones (Kavan et al. 2008), in the vec4 form of GPU skinning
// shaders: each bone's real and dual parts blended, signs aligned with the first bone, both divided
// by the length of the real part, then position and normal.
template <class T> inline void k_dq_skinning( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V4 r0 = ld( in.v4[0][i] );
  V4 r  = r0 * ld( in.s[0][i] );
  V4 d  = ld( in.v4[4][i] ) * ld( in.s[0][i] );
  for( int b = 1; b < 4; ++b ) {
    V4 rb = ld( in.v4[b][i] );
    S  w  = ld( in.s[b][i] ) * sign_of( dot( r0, rb ) );
    r     = r + rb * w;
    d     = d + ld( in.v4[b + 4][i] ) * w;
  }
  S inv = S( 1 ) / len( r );
  r     = r * inv;
  d     = d * inv;
  V3 rv = xyz( r );
  S  rw = get_w( r );
  V3 dv = xyz( d );
  V3 p  = ld( in.v3[0][i] );
  V3 n  = ld( in.n3[0][i] );
  V3 t  = ( dv * rw - rv * get_w( d ) + cross( rv, dv ) ) * S( 2 );
  st( o, p + cross( rv, cross( rv, p ) + p * rw ) * S( 2 ) + t );
  st( o, n + cross( rv, cross( rv, n ) + n * rw ) * S( 2 ) );
}

// --- physics ---------------------------------------------------------------------------------

// One step of a rigid body (semi-implicit Euler, orientation by the quaternion derivative).
template <class T> inline void k_rigid_body( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  S  dt = ld( in.dt[i] );
  V3 v  = ld( in.v3[0][i] ) + ld( in.v3[1][i] ) * dt;
  V3 w  = ld( in.v3[2][i] ) + ld( in.v3[3][i] ) * dt;
  Q  q  = ld( in.q[0][i] );
  st( o, ld( in.v3[4][i] ) + v * dt );
  st( o, v );
  st( o, w );
  st( o, norm( q + make_q( w, S( 0 ) ) * q * ( dt * S( 0.5 ) ) ) );
}

// A rigid body's world inverse inertia and angular velocity from its angular momentum.
template <class T> inline void k_world_inertia( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  M3 r   = ld( in.m3[0][i] );
  M3 inv = r * ld( in.m3[1][i] ) * transpose( r );
  st( o, inv );
  st( o, inv * ld( in.v3[0][i] ) );
}

// The same with the orientation as a quaternion: the momentum into the body frame, times the body
// inverse inertia, back to the world.
template <class T> inline void k_world_inertia_q( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  Q q = ld( in.q[0][i] );
  st( o, rotate( ld( in.m3[1][i] ) * rotate( ld( in.v3[0][i] ), conj( q ) ), q ) );
}

// Re-orthonormalising a drifting rotation (Gram-Schmidt on its rows).
template <class T> inline void k_gram_schmidt( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V3 r0 = norm( ld( in.v3[0][i] ) );
  V3 b  = ld( in.v3[1][i] );
  V3 r1 = norm( b - r0 * dot( r0, b ) );
  st( o, make_m3( r0, r1, cross( r0, r1 ) ) );
}

// The softened gravity pull between bodies at pj and pk, without the masses:
// d / ( |d|^2 + 0.01 )^1.5 for d = pk - pj, so it falls off with the square of the distance.
template <class S, class V3> inline V3 nbody_pull( const V3 &pj, const V3 &pk ) {
  V3 d   = pk - pj;
  S  inv = S( 1 ) / sqrt_( dot( d, d ) + S( 0.01 ) );
  return d * ( inv * inv * inv );
}

// Three bodies under softened gravity (n-body), one velocity Verlet step: the three pair pulls
// give the accelerations, the positions move with them, and the pulls at the new positions finish
// the velocities. The second force evaluation needs the first, so the two form a chain; the pairs
// within one are independent. (The midpoint method would not chain them: its midpoint positions
// only need the starting velocities.)
template <class T> inline void k_nbody( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  S  dt = ld( in.dt[i] );
  S  h  = dt * S( 0.5 );
  S  m0 = ld( in.s[0][i] );
  S  m1 = ld( in.s[1][i] );
  S  m2 = ld( in.s[2][i] );
  V3 p0 = ld( in.v3[0][i] );
  V3 p1 = ld( in.v3[1][i] );
  V3 p2 = ld( in.v3[2][i] );
  V3 v0 = ld( in.v3[3][i] );
  V3 v1 = ld( in.v3[4][i] );
  V3 v2 = ld( in.v3[5][i] );

  // The accelerations at the start, and the velocities half a step on.
  V3 f01 = nbody_pull<S>( p0, p1 );
  V3 f02 = nbody_pull<S>( p0, p2 );
  V3 f12 = nbody_pull<S>( p1, p2 );
  v0     = v0 + ( f01 * m1 + f02 * m2 ) * h;
  v1     = v1 + ( f12 * m2 - f01 * m0 ) * h;
  v2     = v2 - ( f02 * m0 + f12 * m1 ) * h;

  // The new positions, p + v dt + a dt^2 / 2, then the second half of the velocity step with the
  // accelerations there.
  p0  = p0 + v0 * dt;
  p1  = p1 + v1 * dt;
  p2  = p2 + v2 * dt;
  f01 = nbody_pull<S>( p0, p1 );
  f02 = nbody_pull<S>( p0, p2 );
  f12 = nbody_pull<S>( p1, p2 );
  st( o, p0 );
  st( o, p1 );
  st( o, p2 );
  st( o, v0 + ( f01 * m1 + f02 * m2 ) * h );
  st( o, v1 + ( f12 * m2 - f01 * m0 ) * h );
  st( o, v2 - ( f02 * m0 + f12 * m1 ) * h );
}

// A damped spring between two particles (cloth, mass-spring systems).
template <class T> inline void k_spring( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V3 d   = ld( in.v3[1][i] ) - ld( in.v3[0][i] );
  S  l   = len( d );
  V3 dir = d * ( S( 1 ) / l );
  V3 vr  = ld( in.v3[3][i] ) - ld( in.v3[2][i] );
  S  f   = ld( in.s[0][i] ) * ( l - ld( in.s[1][i] ) ) + ld( in.s[2][i] ) * dot( vr, dir );
  st( o, dir * f );
}

// Stable neo-Hookean force on a linear triangle (2D FEM): deformation gradient, its determinant and
// inverse, first Piola-Kirchhoff stress, nodal forces.
template <class T> inline void k_fem_triangle( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V2 x0  = ld( in.tri[0][i] );
  M2 dmi = ld( in.m2[0][i] );
  M2 f   = transpose( make_m2( ld( in.tri[1][i] ) - x0, ld( in.tri[2][i] ) - x0 ) ) * dmi;
  S  j   = determinant( f );
  S  mu  = ld( in.s[0][i] );
  S  la  = ld( in.s[1][i] );
  M2 p   = f * mu + transpose( inverse( f ) ) * ( la * ( j - S( 1 ) - mu / la ) * j );
  st( o, p * transpose( dmi ) * -ld( in.s[2][i] ) );
}

// The same on a linear tetrahedron (3D FEM).
template <class T> inline void k_fem_tet( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V3 x0  = ld( in.tet[0][i] );
  M3 dmi = ld( in.m3[0][i] );
  M3 f   = transpose(
             make_m3( ld( in.tet[1][i] ) - x0, ld( in.tet[2][i] ) - x0, ld( in.tet[3][i] ) - x0 )
           ) *
           dmi;
  S  j   = determinant( f );
  S  mu  = ld( in.s[0][i] );
  S  la  = ld( in.s[1][i] );
  M3 p   = f * mu + transpose( inverse( f ) ) * ( la * ( j - S( 1 ) - mu / la ) * j );
  st( o, p * transpose( dmi ) * -ld( in.s[2][i] ) );
}

// Polar decomposition by three Newton iterations, R = (R + R^-T) / 2 (shape matching,
// corotational FEM).
template <class T> inline void k_polar3( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  M3 r = ld( in.m3[0][i] );
  for( int k = 0; k < 3; ++k ) {
    r = ( r + transpose( inverse( r ) ) ) * S( 0.5 );
  }
  st( o, r );
}

template <class T> inline void k_polar2( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  M2 r = ld( in.m2[0][i] );
  for( int k = 0; k < 3; ++k ) {
    r = ( r + transpose( inverse( r ) ) ) * S( 0.5 );
  }
  st( o, r );
}

// 2D collision response: an edge's normal, the penetration of a point, the point pushed out.
template <class T> inline void k_collide_2d( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V2 a     = ld( in.v2[0][i] );
  V2 n     = norm( rot_90( ld( in.v2[1][i] ) - a ) );
  V2 p     = ld( in.v2[2][i] );
  S  depth = dot( p - a, n );
  st( o, p - n * depth );
}

// --- filtering -------------------------------------------------------------------------------

// Kalman filter, constant velocity in 2D (state px py vx vy) with a measurement of the whole
// state: predict, then update.
template <class T> inline void k_kalman4( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  M4 f = ld( in.m4[0][i] );
  V4 x = f * ld( in.v4[0][i] );
  M4 p = f * ld( in.m4[1][i] ) * transpose( f ) + ld( in.m4[2][i] );
  M4 k = p * inverse( p + ld( in.m4[3][i] ) );
  st( o, x + k * ( ld( in.v4[1][i] ) - x ) );
  st( o, p - k * p );
}

// The same for one axis (position, velocity).
template <class T> inline void k_kalman2( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  M2 f = ld( in.m2[0][i] );
  V2 x = f * ld( in.v2[0][i] );
  M2 p = f * ld( in.m2[1][i] ) * transpose( f ) + ld( in.m2[2][i] );
  M2 k = p * inverse( p + ld( in.m2[3][i] ) );
  st( o, x + k * ( ld( in.v2[1][i] ) - x ) );
  st( o, p - k * p );
}

// --- geometry --------------------------------------------------------------------------------

// An edge's outward normal through a 2D body's transform (rotation, scale and shear): the normal
// by the inverse from the left, as for 3D normals, and the edge's start point.
template <class T> inline void k_normal_inverse_2d( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  M2 m = ld( in.m2[0][i] );
  V2 a = ld( in.tri[0][i] );
  V2 n = rot_90( ld( in.tri[1][i] ) - a );
  st( o, norm( n * inverse( m ) ) );
  st( o, m * a + ld( in.v2[0][i] ) );
}

// Barycentric coordinates of a point in a triangle (Ericson, Real-Time Collision Detection 3.4).
template <class T> inline void k_barycentric( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V3 a   = ld( in.v3[0][i] );
  V3 v0  = ld( in.v3[1][i] ) - a;
  V3 v1  = ld( in.v3[2][i] ) - a;
  V3 v2  = ld( in.v3[3][i] ) - a;
  S  d00 = dot( v0, v0 );
  S  d01 = dot( v0, v1 );
  S  d11 = dot( v1, v1 );
  S  d20 = dot( v2, v0 );
  S  d21 = dot( v2, v1 );
  S  inv = S( 1 ) / ( d00 * d11 - d01 * d01 );
  S  v   = ( d11 * d20 - d01 * d21 ) * inv;
  S  w   = ( d00 * d21 - d01 * d20 ) * inv;
  st( o, make_v3( S( 1 ) - v - w, v, w ) );
}

// Closest point on a segment and the distance to it.
template <class T> inline void k_closest_segment( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V3 a  = ld( in.v3[0][i] );
  V3 ab = ld( in.v3[1][i] ) - a;
  V3 p  = ld( in.v3[2][i] );
  S  t  = max_( min_( dot( p - a, ab ) / dot( ab, ab ), S( 1 ) ), S( 0 ) );
  V3 c  = a + ab * t;
  st( o, c );
  st( o, len( p - c ) );
}

// A plane through three points, and a point projected onto it.
template <class T> inline void k_plane_project( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V3 a = ld( in.v3[0][i] );
  V3 n = norm( cross( ld( in.v3[1][i] ) - a, ld( in.v3[2][i] ) - a ) );
  V3 p = ld( in.v3[3][i] );
  S  d = dot( n, p - a );
  st( o, p - n * d );
  st( o, d );
}

// Tangent frame of a triangle from its texture coordinates (normal mapping): the tangent made
// orthogonal to the normal, and the handedness.
template <class T> inline void k_tangent_frame( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V3 p0 = ld( in.v3[0][i] );
  V3 e1 = ld( in.v3[1][i] ) - p0;
  V3 e2 = ld( in.v3[2][i] ) - p0;
  V2 t0 = ld( in.tri[0][i] );
  V2 d1 = ld( in.tri[1][i] ) - t0;
  V2 d2 = ld( in.tri[2][i] ) - t0;
  S  r  = S( 1 ) / determinant( make_m2( d1, d2 ) );
  V3 t  = ( e1 * get_y( d2 ) - e2 * get_y( d1 ) ) * r;
  V3 b  = ( e2 * get_x( d1 ) - e1 * get_x( d2 ) ) * r;
  V3 n  = ld( in.n3[0][i] );
  V3 tn = norm( t - n * dot( n, t ) );
  st( o, tn );
  st( o, dot( cross( n, tn ), b ) );
}

// 2D scene graph with 3x3 homogeneous matrices: a node's world matrix and a point in it.
template <class T> inline void k_affine_2d( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  M3 w = ld( in.m3[0][i] ) * ld( in.m3[1][i] );
  V2 p = ld( in.v2[0][i] );
  st( o, w );
  st( o, w * make_v3( get_x( p ), get_y( p ), S( 1 ) ) );
}

// The same with each transform as a rotation-scale c (a complex number: x' = c x - c_y y, i.e.
// c * x + rot_90( c ) * y) and a translation.
template <class T> inline void k_affine_2d_v( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V2 cp = ld( in.v2[0][i] );
  V2 cl = ld( in.v2[1][i] );
  V2 c  = cp * get_x( cl ) + rot_90( cp ) * get_y( cl );
  V2 tl = ld( in.v2[3][i] );
  V2 t  = ld( in.v2[2][i] ) + cp * get_x( tl ) + rot_90( cp ) * get_y( tl );
  V2 p  = ld( in.tri[0][i] );
  st( o, c );
  st( o, t );
  st( o, t + c * get_x( p ) + rot_90( c ) * get_y( p ) );
}

// A sprite's four corners: rotation and scale as a 2x2 matrix, then the position.
template <class T> inline void k_sprite_2d( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  M2 m = ld( in.m2[0][i] );
  V2 t = ld( in.v2[0][i] );
  for( int c = 0; c < 4; ++c ) {
    st( o, m * ld( in.v2[c][i] ) + t );
  }
}

// The same with the rotation and scale as c (see k_affine_2d_v).
template <class T> inline void k_sprite_2d_v( const In<T> &in, int i, Out &o ) {
  KTYPES( T )
  V2 c  = ld( in.tri[1][i] );
  V2 cr = rot_90( c );
  V2 t  = ld( in.v2[0][i] );
  for( int k = 0; k < 4; ++k ) {
    V2 corner = ld( in.v2[k][i] );
    st( o, t + c * get_x( corner ) + cr * get_y( corner ) );
  }
}

// Every kernel: X( function, name ).
// clang-format off
#define CHAINS_KERNELS( X )                            \
  X( k_vertex_transform, "vertex transform" )          \
  X( k_vertex_transform_q, "vertex transform (quat)" ) \
  X( k_vertex_transform_qf, "vertex transform (quat, rotate_fast)" ) \
  X( k_skinning, "skinning, 4 bones" )                 \
  X( k_skinning_q_scaled, "skinning (quat, no sqrt)" )  \
  X( k_skinning_ortho, "skinning, orthonormal" )      \
  X( k_skinning_q, "skinning, 4 bones (quat)" )        \
  X( k_normal_matrix, "normal matrix" )                \
  X( k_normal_inverse, "normal by inverse (row vector)" ) \
  X( k_tangent_world, "tangent to world (mirroring)" ) \
  X( k_plane_sphere, "plane-sphere cull" ) \
  X( k_levels, "levels (RGBA)" ) \
  X( k_tone_map, "tone map (Reinhard)" ) \
  X( k_vignette, "texture coordinates and vignette" ) \
  X( k_face_normal, "face normal and area" )           \
  X( k_ray_triangle, "ray-triangle" )                  \
  X( k_ray_box, "ray-box" )                            \
  X( k_ray_sphere, "ray-sphere" )                      \
  X( k_blinn_phong, "Blinn-Phong" )                    \
  X( k_look_at, "look-at" )                            \
  X( k_orbit_camera, "orbit camera" )                  \
  X( k_mvp, "model-view-projection" )                  \
  X( k_project, "project to screen" )                  \
  X( k_camera_ray, "camera ray" )                      \
  X( k_bone_chain_quat, "bone chain, quat" )           \
  X( k_bone_chain_mat4, "bone chain, mat4" )           \
  X( k_nlerp, "pose blend (nlerp)" )                   \
  X( k_nlerp_v4, "pose blend (nlerp, vec4)" ) \
  X( k_dq_skinning, "dual quaternion skinning (vec4)" ) \
  X( k_rigid_body, "rigid body step" )                 \
  X( k_world_inertia, "world inertia" )                \
  X( k_world_inertia_q, "world inertia (quat)" )       \
  X( k_gram_schmidt, "re-orthonormalise" )             \
  X( k_nbody, "n-body, 3 bodies" )                     \
  X( k_spring, "damped spring" )                       \
  X( k_fem_triangle, "FEM triangle" )                  \
  X( k_fem_tet, "FEM tetrahedron" )                    \
  X( k_polar3, "polar decomposition 3x3" )             \
  X( k_polar2, "polar decomposition 2x2" )             \
  X( k_collide_2d, "2D collision" )                    \
  X( k_normal_inverse_2d, "2D normal by inverse" ) \
  X( k_kalman4, "Kalman filter, 4 states" )            \
  X( k_kalman2, "Kalman filter, 2 states" )            \
  X( k_barycentric, "barycentric" )                    \
  X( k_closest_segment, "closest point on segment" )   \
  X( k_plane_project, "project onto plane" )           \
  X( k_tangent_frame, "tangent frame" )                \
  X( k_affine_2d, "2D scene graph (mat3)" )            \
  X( k_affine_2d_v, "2D scene graph (vec2)" )          \
  X( k_sprite_2d, "sprite corners (mat2)" )            \
  X( k_sprite_2d_v, "sprite corners (vec2)" )
// clang-format on
