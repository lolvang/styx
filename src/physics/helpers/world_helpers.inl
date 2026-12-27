#pragma once
#include <cmath>
#include <cstdio>

// Internals of world.inl and joints.inl (namespace styx::physics::helpers, not part of the API).

namespace styx {
  namespace physics {
    namespace helpers {
      // Whether a turn about its y axis leaves the shape as it is.
      inline bool is_round( geometric::shape_type type ) {
        return type == geometric::shape_segment || type == geometric::shape_disc ||
               type == geometric::shape_cylinder || type == geometric::shape_frustum;
      }

      // One body or joint too many: reported through STYX_MEM_FAIL, then abort.
      [[noreturn]] inline void world_full( const char *what, uint32 capacity ) {
        char msg[160];
        std::snprintf(
          msg, sizeof msg, "styx: world full: capacity %u %s", unsigned( capacity ), what
        );
        mem::helpers::fail( msg );
      }

      // A freed slot's next generation: 0 is left out, since zeroed ids have it.
      inline uint32 next_generation( uint32 g ) { return g + 1 == 0 ? 1 : g + 1; }

      // m: how far from the contact's middle rolling resistance counts a point at most (body).
      constexpr fp64 rolling_reach = 0.05;

      // The furthest of a hull's vertices from its origin.
      template <class T>
      inline fp64 furthest_vertex( const T *x, const T *y, const T *z, uint32 count ) {
        fp64 most = 0;
        for( uint32 i = 0; i < count; ++i ) {
          const fp64 px = x[i], py = y[i], pz = z[i];
          most = std::fmax( most, px * px + py * py + pz * pz );
        }
        return std::sqrt( most );
      }

      // The distance from the core's origin to its furthest point, without its rounding.
      inline fp64 core_reach( const geometric::shape_core &core ) {
        const geometric::shape_params &p = core.params;
        switch( core.type ) {
          case geometric::shape_point: {
            return 0;
          } break;
          case geometric::shape_segment: {
            return p.segment.half_length;
          } break;
          case geometric::shape_rectangle: {
            return len( vec3( p.rectangle.half_x, 0, p.rectangle.half_z ) );
          } break;
          case geometric::shape_disc: {
            return p.disc.radius;
          } break;
          case geometric::shape_ellipse: {
            return std::fmax( p.ellipse.radius_x, p.ellipse.radius_z );
          } break;
          case geometric::shape_box: {
            return len( vec3( p.box.half_x, p.box.half_y, p.box.half_z ) );
          } break;
          case geometric::shape_ellipsoid: {
            return std::fmax(
              p.ellipsoid.radius_x, std::fmax( p.ellipsoid.radius_y, p.ellipsoid.radius_z )
            );
          } break;
          case geometric::shape_cylinder: {
            return len( vec3( p.cylinder.radius, p.cylinder.half_height, 0 ) );
          } break;
          case geometric::shape_frustum: {
            return std::fmax(
              len( vec3( p.frustum.bottom_radius, p.frustum.bottom_y, 0 ) ),
              len( vec3( p.frustum.top_radius, p.frustum.top_y, 0 ) )
            );
          } break;
          case geometric::shape_hull: {
            const geometric::hull_data &h = *p.hull.data;
            return furthest_vertex( h.x, h.y, h.z, h.vertex_count );
          } break;
          case geometric::shape_polygon_hull: {
            const geometric::polygon_hull &h = *p.polygon_hull.data;
            return furthest_vertex( h.x, h.y, h.z, h.vertex_count );
          } break;
          case geometric::shape_hullf: {
            const geometric::hull_dataf &h = *p.hullf.data;
            return furthest_vertex( h.x, h.y, h.z, h.vertex_count );
          } break;
          case geometric::shape_polygon_hullf: {
            const geometric::polygon_hullf &h = *p.polygon_hullf.data;
            return furthest_vertex( h.x, h.y, h.z, h.vertex_count );
          } break;
        }
        return 0;
      }

      // A radius about the core's origin that holds the whole shape, with a little to spare for
      // rounding, here and in the supports it is compared with.
      inline fp64 bound_of( const geometric::shape_core &core ) {
        return ( core_reach( core ) + core.radius ) * ( 1 + 1e-12 );
      }

      // Box3D's test for the gyroscopic step: whether the inertia's diagonal strays more than 0.2
      // of its mean from it.
      inline bool uneven_inertia( const mat3 &inertia ) {
        const fp64 d[3] = { inertia( 0, 0 ), inertia( 1, 1 ), inertia( 2, 2 ) };
        const fp64 mean = ( d[0] + d[1] + d[2] ) / 3;
        for( uint32 i = 0; i < 3; ++i ) {
          if( std::fabs( d[i] - mean ) > 0.2 * mean ) {
            return true;
          }
        }
        return false;
      }

      // The body's inverse inertia in the world, from its rotation R: R I^-1 R^T.
      inline mat3 world_inverse_inertia( const body &b ) {
        const mat3 r = mat3( b.rotation );
        return r * b.inverse_inertia_local * transpose( r );
      }

      // What a slot holds while it is free: a static point, so a loop over all slots does nothing
      // with it.
      inline body free_body( uint32 generation ) {
        body b;
        b.position                    = vec3( 0, 0, 0 );
        b.rotation                    = quat::identity();
        b.velocity                    = vec3( 0, 0, 0 );
        b.angular_velocity            = vec3( 0, 0, 0 );
        b.inverse_mass                = 0;
        b.lasting_id                  = 0;
        b.inertia_local               = mat3( 0.0 );
        b.inverse_inertia_local       = mat3( 0.0 );
        b.inverse_inertia             = mat3( 0.0 );
        b.core                        = geometric::make_point( b.position ).core;
        b.friction                    = 0;
        b.restitution                 = 0;
        b.rolling                     = 0;
        b.bound                       = 0;
        b.group                       = 0;
        b.generation                  = generation;
        b.used                        = false;
        b.gyroscopic                  = false;
        b.asleep                      = false;
        b.next_asleep                 = no_island;
        b.slept_at                    = 0;
        b.sleep_time                  = 0;
        b.awake_inverse_mass          = 0;
        b.awake_inverse_inertia_local = mat3( 0.0 );
        b.frozen                      = false;
        b.frozen_velocity             = vec3( 0, 0, 0 );
        b.frozen_angular              = vec3( 0, 0, 0 );
        return b;
      }

      // A free slot and its generation: the one that was freed last, or a new one.
      inline body_id take_body_slot( world &w ) {
        if( w.free_body_count > 0 ) {
          const uint32 slot = w.free_bodies[--w.free_body_count];
          return body_id{ slot, w.bodies[slot].generation };
        }
        if( w.body_count == w.body_capacity ) {
          world_full( "bodies", w.body_capacity );
        }
        return body_id{ w.body_count++, 1 };
      }

      inline joint_id take_joint_slot( world &w ) {
        if( w.free_joint_count > 0 ) {
          const uint32 slot = w.free_joints[--w.free_joint_count];
          return joint_id{ slot, w.joints[slot].generation };
        }
        if( w.joint_count == w.joint_capacity ) {
          world_full( "joints", w.joint_capacity );
        }
        return joint_id{ w.joint_count++, 1 };
      }

      // Has the next step look at the slot.
      inline void note_active( world &w, uint32 slot ) {
        if( !w.active.listed[slot] ) {
          w.active.listed[slot]            = 1;
          w.active.slots[w.active.count++] = slot;
        }
      }

      // Gives a sleeping body its mass back; one that is awake starts over the time it has been
      // slow.
      inline void wake_body( world &w, uint32 slot ) {
        body &b = w.bodies[slot];
        note_active( w, slot );
        b.sleep_time = 0;
        if( b.asleep && !b.frozen ) {
          b.asleep                = false;
          b.inverse_mass          = b.awake_inverse_mass;
          b.inverse_inertia_local = b.awake_inverse_inertia_local;
          b.inverse_inertia       = world_inverse_inertia( b );
        }
      }

      // Wakes the body in the slot, unless another one has it by now.
      inline void wake_touched( world &w, uint32 slot, uint32 generation ) {
        const body &b = w.bodies[slot];
        if( b.used && b.generation == generation ) {
          wake_body( w, slot );
        }
      }

      // Static to the solvers until it wakes, its mass kept aside.
      inline void sleep_body( body &b ) {
        b.asleep                      = true;
        b.awake_inverse_mass          = b.inverse_mass;
        b.awake_inverse_inertia_local = b.inverse_inertia_local;
        b.inverse_mass                = 0;
        b.inverse_inertia_local       = mat3( 0.0 );
        b.inverse_inertia             = mat3( 0.0 );
        b.velocity                    = vec3( 0, 0, 0 );
        b.angular_velocity            = vec3( 0, 0, 0 );
      }

      // An unordered pair of slots as a key of world::joined.
      inline uint64 pair_key( uint32 a, uint32 b ) {
        return a < b ? uint64( a ) << 32 | b : uint64( b ) << 32 | a;
      }

      // v, across the direction `from`, turned along with it to the direction `to` the shortest
      // way.
      inline vec3 carried( const vec3 &v, const vec3 &from, const vec3 &to ) {
        const vec3 both = from + to;
        const fp64 d    = 1 + dot( from, to );
        return d > 1e-9 ? v - both * ( dot( v, to ) / d ) : v;
      }

      // How a ball joint's axis on B stands to the middle of its cone on A, and the axes that B
      // turns about against A as the two angles grow, whose rates are B's spin less A's along them.
      struct ball_turn {
        fp64 tilt, twist;
        vec3 tilt_axis, twist_axis; // the latter of no unit length
      };

      inline ball_turn ball_turn_of( const world &w, const joint &j ) {
        const quat qa = w.bodies[j.a].rotation, qb = w.bodies[j.b].rotation;
        const vec3 a = rotate( j.axis_a, qa ), b = rotate( j.axis_b, qb );
        const vec3 side = cross( a, b );
        const fp64 l = len( side ), along = dot( a, b );
        const vec3 ra = carried( rotate( j.ref_a, qa ), a, b ), rb = rotate( j.ref_b, qb );
        ball_turn  t;
        t.tilt       = std::atan2( l, along );
        t.twist      = std::atan2( dot( cross( ra, rb ), b ), dot( ra, rb ) );
        t.tilt_axis  = l > 1e-9 ? side / l : rotate( j.ref_a, qa );
        t.twist_axis = 1 + along > 1e-9 ? ( a + b ) / ( 1 + along ) : vec3( 0, 0, 0 );
        return t;
      }

      // Whether a joint has rows that hold turns, besides friction.
      inline bool holds_turns( const joint &j ) { return j.hinge || j.limit || j.tilt_limit; }

      // Whether the joint's friction turns it instead of holding it still.
      inline bool is_motor( const joint &j ) {
        return j.friction > 0 && ( j.target_time > 0 || ( j.hinge && j.motor_speed != 0 ) );
      }

      // Takes the joint out of its slot, which must be in use.
      inline void free_joint( world &w, uint32 slot ) {
        joint &j = w.joints[slot];
        wake_body( w, j.a );
        wake_body( w, j.b );
        const uint64 pair = pair_key( j.a, j.b );
        uint32      *held = w.joined.find( pair );
        if( --*held == 0 ) {
          w.joined.erase( pair );
        }
        j.used                              = false;
        j.generation                        = next_generation( j.generation );
        w.free_joints[w.free_joint_count++] = slot;
      }

      // A unit vector across the unit vector n.
      inline vec3 any_perpendicular( const vec3 &n ) {
        const vec3 t = std::fabs( n.x ) < 0.6 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 );
        const vec3 u = cross( n, t );
        return u / len( u );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
