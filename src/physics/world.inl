#pragma once

#include "helpers/active_helpers.inl"
#include "helpers/broad_phase_helpers.inl"
#include "helpers/resting_helpers.inl"
#include "helpers/world_helpers.inl"

namespace styx {
  namespace physics {
    inline world make_world(
      uint32 bodies, uint32 joints, mem::arena_ref memory, mem::arena_ref contacts_a,
      mem::arena_ref contacts_b, mem::arena_ref resting, const broad_phase_options &o
    ) {
      uint32 *first_resting = memory.push_array<uint32>( bodies );
      for( uint32 i = 0; i < bodies; ++i ) {
        first_resting[i] = no_contact;
      }
      active_slots active{
        memory.push_array<uint32>( bodies ), 0, 0, memory.push_array_zeroed<uint8>( bodies )
      };
      body   *body_slots  = memory.push_array<body>( bodies );
      joint  *joint_slots = memory.push_array<joint>( joints );
      uint32 *free_bodies = memory.push_array<uint32>( bodies );
      uint32 *free_joints = memory.push_array<uint32>( joints );
      uint32 *frozen      = memory.push_array<uint32>( bodies );
      return world{
        body_slots,
        0,
        bodies,
        joint_slots,
        0,
        joints,
        vec3( 0, -10, 0 ),
        1,
        free_bodies,
        0,
        free_joints,
        0,
        contact_set{ nullptr, 0, 0, contacts_a },
        contact_set{ nullptr, 0, 0, contacts_b },
        resting_set{ nullptr, 0, 0, no_contact, no_contact, first_resting, resting },
        active,
        0,
        col::fixed_unstable_map<uint64, uint32>( memory, joints ),
        0,
        helpers::make_broad_phase( bodies, o, memory ),
        axis_box{ { -unbounded, -unbounded, -unbounded }, { unbounded, unbounded, unbounded } },
        frozen_slots{ frozen, 0 }
      };
    }

    inline body_id add_body(
      world &w, const geometric::shape &s, fp64 density, mem::arena_ref scratch
    ) {
      uint32 slot, generation = 1;
      if( w.free_body_count > 0 ) {
        slot       = w.free_bodies[--w.free_body_count];
        generation = w.bodies[slot].generation;
      } else if( w.body_count < w.body_capacity ) {
        slot = w.body_count++;
      } else {
        helpers::world_full( "bodies", w.body_capacity );
      }
      body b     = helpers::free_body( generation );
      b.used     = true;
      b.position = s.position;
      b.rotation = s.rotation;
      b.core     = s.core;
      b.friction = 0.6;
      b.bound    = helpers::bound_of( s.core );
      if( density > 0 ) {
        const geometric::mass_properties m = shape_mass_properties( s.core, scratch );
        if( m.volume > 0 ) {
          b.inverse_mass          = 1 / ( density * m.volume );
          b.inertia_local         = m.inertia * density;
          b.inverse_inertia_local = inverse( b.inertia_local );
          b.inverse_inertia       = helpers::world_inverse_inertia( b );
          b.gyroscopic            = helpers::uneven_inertia( b.inertia_local );
        }
      }
      b.awake_inverse_mass          = b.inverse_mass;
      b.awake_inverse_inertia_local = b.inverse_inertia_local;
      w.bodies[slot]                = b;
      helpers::note_active( w, slot );
      helpers::note_added( w, slot, scratch );
      return body_id{ slot, generation };
    }

    inline bool remove_body( world &w, body_id id ) {
      if( find_body( w, id ) == nullptr ) {
        return false;
      }
      for( uint32 i = 0; i < w.joint_count; ++i ) {
        const joint &j = w.joints[i];
        if( j.used && ( j.a == id.slot || j.b == id.slot ) ) {
          helpers::free_joint( w, i );
        }
      }
      for( uint32 i = 0; i < w.contacts.count; ++i ) {
        const contact_pair &c = w.contacts.items[i];
        if( c.a == id.slot && c.generation_a == id.generation ) {
          helpers::wake_touched( w, c.b, c.generation_b );
        }
        if( c.b == id.slot && c.generation_b == id.generation ) {
          helpers::wake_touched( w, c.a, c.generation_a );
        }
      }
      helpers::wake_resting_neighbours( w, id );
      helpers::leave_island( w, id.slot );
      helpers::free_slot( w, id.slot );
      return true;
    }

    inline uint32 remove_bodies(
      world &w, const body_id *ids, uint32 count, mem::arena_ref scratch
    ) {
      const usize mark    = scratch.pos();
      uint8      *leaving = scratch.push_array_zeroed<uint8>( w.body_count );
      for( uint32 i = 0; i < count; ++i ) {
        if( find_body( w, ids[i] ) != nullptr ) {
          leaving[ids[i].slot] = 1;
        }
      }
      for( uint32 i = 0; i < w.joint_count; ++i ) {
        const joint &j = w.joints[i];
        if( j.used && ( leaving[j.a] || leaving[j.b] ) ) {
          helpers::free_joint( w, i );
        }
      }
      for( uint32 i = 0; i < w.contacts.count; ++i ) {
        helpers::wake_left( w, w.contacts.items[i], leaving );
      }
      for( uint32 i = 0; i < w.resting.count; ++i ) {
        if( w.resting.items[i].held ) {
          helpers::wake_left( w, w.resting.items[i].contact, leaving );
        }
      }
      uint32 removed = 0;
      for( uint32 i = 0; i < count; ++i ) {
        if( find_body( w, ids[i] ) != nullptr ) {
          helpers::leave_island( w, ids[i].slot, leaving );
          helpers::free_slot( w, ids[i].slot );
          ++removed;
        }
      }
      scratch.pop( scratch.pos() - mark );
      return removed;
    }

    inline const body *find_body( const world &w, body_id id ) {
      if( id.slot >= w.body_count ) {
        return nullptr;
      }
      const body &b = w.bodies[id.slot];
      return b.used && b.generation == id.generation ? &b : nullptr;
    }

    inline body *find_body( world &w, body_id id ) {
      const world &same = w;
      return const_cast<body *>( find_body( same, id ) );
    }

    inline bool wake( world &w, body_id id ) {
      if( find_body( w, id ) == nullptr ) {
        return false;
      }
      helpers::wake_body( w, id.slot );
      return true;
    }

    inline uint32 find_unreported( const world &w ) {
      for( uint32 i = 0; i < w.body_count; ++i ) {
        const body &b = w.bodies[i];
        if( !b.used || w.active.listed[i] ) {
          continue;
        }
        const bool moved = w.broad.options.enabled && !helpers::lies_still( w.broad.bodies[i], b );
        if( moved || b.inverse_mass != 0 ) {
          return i;
        }
      }
      return no_body;
    }

    inline body_id id_of_body( const world &w, uint32 slot ) {
      return body_id{ slot, w.bodies[slot].generation };
    }

    inline void update_boxes( world &w, mem::arena_ref scratch ) {
      if( w.broad.options.enabled ) {
        helpers::update_trees( w, w.broad.reach, 0, scratch );
      } else {
        helpers::drop_idle( w );
      }
    }

    inline geometric::shape shape_of( const body &b ) {
      return geometric::shape{ b.position, b.rotation, b.core };
    }

    inline bool is_static( const body &b ) { return b.inverse_mass == 0 && !b.asleep; }
  } // namespace physics
} // namespace styx
