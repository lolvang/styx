#pragma once
// How a figure's joints have to stand for its hips, head, hands and feet to be at given points.
#include "dance.h"

namespace scenes {
  // Rotations in the frame of the body they hang on, all of them identity and all angles 0 as the
  // figure is built: upright, its arms and legs straight down.
  struct limb_pose {
    quat chest, head;
    quat upper[2], thigh[2];
    fp64 elbow[2], knee[2];
  };

  // The rotation that takes the unit vector a to b the shortest way.
  inline quat shortest( const vec3 &a, const vec3 &b ) {
    const vec3 n = cross( a, b );
    const fp64 s = len( n );
    if( s > 1e-9 ) {
      return quat::rotation( n / s, std::atan2( s, dot( a, b ) ) );
    }
    // the same way, or opposite, where any axis across them does
    const vec3 across = std::fabs( a.x ) < 0.7 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 );
    return dot( a, b ) > 0 ? quat::identity() :
                             quat::rotation( norm( cross( a, across ) ), circle / 2 );
  }

  // The rotation whose x, y and z axes these are, x and z at right angles.
  inline quat frame_of( const vec3 &x, const vec3 &z ) {
    const quat first = shortest( vec3( 1, 0, 0 ), x );
    const vec3 now   = rotate( vec3( 0, 0, 1 ), first );
    const fp64 turn  = std::atan2( dot( cross( now, z ), x ), dot( now, z ) );
    return quat::rotation( x, turn ) * first;
  }

  struct two_bones {
    quat first; // of the bone nearest the body
    fp64 bend;  // of the hinge between them, about z
  };

  // Two bones of lengths a and b that hang down along -y, to reach from 0 to p. The hinge between
  // them bends forwards (1) as an elbow does or backwards (-1) as a knee, about an axis as near to
  // `axis` as it goes.
  inline two_bones reach( const vec3 &p, fp64 a, fp64 b, fp64 way, const vec3 &axis ) {
    const fp64 far_off = std::fmax( len( p ), 1e-6 );
    const vec3 to      = p / far_off;
    const fp64 d       = std::fmin( far_off, 0.9995 * ( a + b ) );
    const fp64 c       = ( d * d - a * a - b * b ) / ( 2 * a * b );
    two_bones  out;
    out.bend = way * std::acos( std::fmax( -1.0, std::fmin( c, 1.0 ) ) );
    const vec3 end( b * std::sin( out.bend ), -a - b * std::cos( out.bend ), 0 );
    const vec3 z = norm( axis - to * dot( axis, to ) );
    out.first    = frame_of( to, z ) * conj( frame_of( end / len( end ), vec3( 0, 0, 1 ) ) );
    return out;
  }

  // The hips' own frame: x forwards, y up and z to the right.
  inline quat hips_of( const dance_targets &t ) {
    const vec3 across = norm( t.p[point_hip + 1] - t.p[point_hip] );
    return frame_of( norm( cross( vec3( 0, 1, 0 ), across ) ), across );
  }

  inline limb_pose limbs_of( const dance_targets &t ) {
    const quat back   = conj( hips_of( t ) );
    const vec3 middle = ( t.p[point_hip] + t.p[point_hip + 1] ) * 0.5, y( 0, 1, 0 ), z( 0, 0, 1 );
    const vec3 waist( 0, 0.14, 0 );
    limb_pose  out;
    out.chest = shortest( y, norm( rotate( t.p[point_head] - middle, back ) - waist ) );
    out.head  = conj( out.chest );
    for( uint32 i = 0; i < 2; ++i ) {
      const fp64 side = i == 0 ? -1 : 1;
      const vec3 hand = rotate( t.p[point_hand + i] - middle, back ) - waist;
      const vec3 arm  = rotate( hand, conj( out.chest ) ) - vec3( 0, 0.41, 0.22 * side );
      // the arm's twist stays 0, as its joint counts it: from the middle of the shoulder's cone
      const vec3      rest  = norm( vec3( 0.6, -0.5, 0.8 * side ) );
      const quat      swung = shortest( rest, norm( arm ) ) * shortest( y * -1, rest );
      const two_bones bent  = reach( arm, 0.28, 0.24, 1, rotate( z, swung ) );
      const vec3 leg = rotate( t.p[point_foot + i] - middle, back ) - vec3( 0, -0.08, 0.11 * side );
      const two_bones kneels = reach( leg, 0.4, 0.36, -1, z );
      out.upper[i]           = bent.first;
      out.elbow[i]           = bent.bend;
      out.thigh[i]           = kneels.first;
      out.knee[i]            = kneels.bend;
    }
    return out;
  }
} // namespace scenes
