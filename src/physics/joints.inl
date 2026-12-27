#pragma once

namespace styx {
  namespace physics {
    inline joint_id add_ball( world &w, body_id a, body_id b, const vec3 &point ) {
      body *ba = find_body( w, a ), *bb = find_body( w, b );
      if( ba == nullptr || bb == nullptr || ba == bb ) {
        return joint_id{ 0, 0 };
      }
      uint32 slot, generation = 1;
      if( w.free_joint_count > 0 ) {
        slot       = w.free_joints[--w.free_joint_count];
        generation = w.joints[slot].generation;
      } else if( w.joint_count < w.joint_capacity ) {
        slot = w.joint_count++;
      } else {
        helpers::world_full( "joints", w.joint_capacity );
      }
      const vec3 none( 0, 0, 0 );
      joint     &j = w.joints[slot];
      j.a          = a.slot;
      j.b          = b.slot;
      j.local_a    = rotate( point - ba->position, conj( ba->rotation ) );
      j.local_b    = rotate( point - bb->position, conj( bb->rotation ) );
      j.hinge      = false;
      j.axis_a = j.axis_b = j.perp_a[0] = j.perp_a[1] = j.ref_a = j.ref_b = none;
      j.limit                                                             = false;
      j.lower = j.upper = 0;
      j.tilt_limit      = false;
      j.most_tilt       = 0;
      j.hertz = j.damping_ratio = j.friction = j.motor_speed = 0;
      j.target_time = j.target_angle = 0;
      j.target_pose                  = conj( ba->rotation ) * bb->rotation;
      j.impulse                      = joint_impulse{ none, { 0, 0 }, 0, 0, none };
      j.generation                   = generation;
      j.used                         = true;
      helpers::wake_body( w, a.slot );
      helpers::wake_body( w, b.slot );
      ++w.joined[helpers::pair_key( a.slot, b.slot )];
      return joint_id{ slot, generation };
    }

    inline joint_id add_ball(
      world &w, body_id a, body_id b, const vec3 &point, const vec3 &axis, const vec3 &middle
    ) {
      const joint_id id = add_ball( w, a, b, point );
      joint         *j  = find_joint( w, id );
      if( j != nullptr ) {
        const quat qa = conj( w.bodies[j->a].rotation ), qb = conj( w.bodies[j->b].rotation );
        const vec3 to = norm( axis ), from = norm( middle );
        const vec3 p = helpers::any_perpendicular( from );
        j->axis_a    = rotate( from, qa );
        j->axis_b    = rotate( to, qb );
        j->ref_a     = rotate( p, qa );
        j->ref_b     = rotate( helpers::carried( p, from, to ), qb );
      }
      return id;
    }

    inline joint_id add_spring(
      world &w, body_id a, body_id b, const vec3 &point, fp64 hertz, fp64 damping_ratio
    ) {
      const joint_id id = add_ball( w, a, b, point );
      joint         *j  = find_joint( w, id );
      if( j != nullptr ) {
        j->hertz         = hertz;
        j->damping_ratio = damping_ratio;
      }
      return id;
    }

    inline joint_id add_hinge(
      world &w, body_id a, body_id b, const vec3 &point, const vec3 &axis
    ) {
      const joint_id id = add_ball( w, a, b, point );
      joint         *j  = find_joint( w, id );
      if( j != nullptr ) {
        const quat qa = conj( w.bodies[j->a].rotation ), qb = conj( w.bodies[j->b].rotation );
        const vec3 n  = norm( axis );
        const vec3 p1 = helpers::any_perpendicular( n );
        const vec3 p2 = cross( n, p1 );
        j->hinge      = true;
        j->axis_a     = rotate( n, qa );
        j->axis_b     = rotate( n, qb );
        j->perp_a[0]  = rotate( p1, qa );
        j->perp_a[1]  = rotate( p2, qa );
        j->ref_a      = rotate( p1, qa );
        j->ref_b      = rotate( p1, qb );
      }
      return id;
    }

    inline bool remove_joint( world &w, joint_id id ) {
      if( find_joint( w, id ) == nullptr ) {
        return false;
      }
      helpers::free_joint( w, id.slot );
      return true;
    }

    inline const joint *find_joint( const world &w, joint_id id ) {
      if( id.slot >= w.joint_count ) {
        return nullptr;
      }
      const joint &j = w.joints[id.slot];
      return j.used && j.generation == id.generation ? &j : nullptr;
    }

    inline joint *find_joint( world &w, joint_id id ) {
      const world &same = w;
      return const_cast<joint *>( find_joint( same, id ) );
    }

    inline fp64 hinge_angle( const world &w, const joint &j ) {
      const quat qa = w.bodies[j.a].rotation, qb = w.bodies[j.b].rotation;
      const vec3 n  = rotate( j.axis_a, qa );
      const vec3 ra = rotate( j.ref_a, qa ), rb = rotate( j.ref_b, qb );
      return std::atan2( dot( cross( ra, rb ), n ), dot( ra, rb ) );
    }

    inline fp64 tilt_angle( const world &w, const joint &j ) {
      return helpers::ball_turn_of( w, j ).tilt;
    }

    inline fp64 twist_angle( const world &w, const joint &j ) {
      return helpers::ball_turn_of( w, j ).twist;
    }
  } // namespace physics
} // namespace styx
