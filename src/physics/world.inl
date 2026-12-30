#pragma once

#include "helpers/active_helpers.inl"
#include "helpers/adding_helpers.inl"
#include "helpers/broad_phase_helpers.inl"
#include "helpers/removal_helpers.inl"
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
        helpers::no_contacts( contacts_a ),
        helpers::no_contacts( contacts_b ),
        resting_set{ nullptr, 0, 0, no_contact, no_contact, first_resting, resting },
        active,
        0,
        col::fixed_unstable_map<uint64, uint32>( memory, joints ),
        0,
        helpers::make_broad_phase( bodies, o, memory ),
        geometric::axis_box{
          { -unbounded, -unbounded, -unbounded }, { unbounded, unbounded, unbounded }
        },
        frozen_slots{ frozen, 0 },
        vec3( 0, 0, 0 )
      };
    }

    inline body_id add_body(
      world &w, const geometric::shape &s, fp64 density, mem::arena_ref scratch
    ) {
      return add_body( w, new_body{ s, density }, scratch );
    }

    inline body_id add_body(
      world &w, const geometric::shape &s, const geometric::mass_properties &m, fp64 density,
      mem::arena_ref scratch
    ) {
      return add_body( w, new_body{ s, density, &m }, scratch );
    }

    inline body_id add_body(
      world &w, const geometric::combined_placed &c, fp64 density, mem::arena_ref scratch
    ) {
      new_body n{ geometric::make_point( c.position ), density };
      n.shape.rotation = c.rotation;
      n.combined       = c.combined;
      return add_body( w, n, scratch );
    }

    inline body_id add_body( world &w, const new_body &n, mem::arena_ref scratch ) {
      const body_id id = helpers::take_body_slot( w );
      helpers::fill_body( w, id, n, scratch );
      helpers::note_active( w, id.slot );
      helpers::note_added( w, id.slot, scratch );
      return id;
    }

    inline void add_bodies(
      world &w, const new_body *bodies, uint32 count, body_id *ids, mem::arena_ref scratch,
      thr::worker *threads
    ) {
      helpers::add_listed( w, bodies, count, ids, scratch, threads );
    }

    inline contact_pair contact_at( const contact_set &s, uint32 i ) {
      return contact_pair{ s.keys[i],     s.manifolds[i], s.histories[i], s.anchors[i],
                           s.impulses[i], s.blows[i],     s.sleeps[i] };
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
        const contact_key &c = w.contacts.keys[i];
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
      return helpers::remove_listed( w, ids, count, true, scratch );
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

    inline void move_origin( world &w, const vec3 &by ) {
      for( uint32 i = 0; i < w.body_count; ++i ) {
        w.bodies[i].position += by;
      }
      w.shifted += by;
      geometric::shift_box( w.loaded, by );
      if( w.broad.options.enabled ) {
        helpers::shift_boxes( w.broad, w.body_count, by );
      }
      for( uint32 i = 0; i < w.contacts.count; ++i ) {
        helpers::shift_points( w.contacts.manifolds[i], w.contacts.keys[i].count, by );
      }
      for( uint32 i = 0; i < w.resting.count; ++i ) {
        if( w.resting.items[i].held ) {
          contact_pair &c = w.resting.items[i].contact;
          helpers::shift_points( c.m, c.key.count, by );
        }
      }
    }

    inline void update_boxes( world &w, mem::arena_ref scratch, thr::worker *threads ) {
      if( w.broad.options.enabled ) {
        helpers::update_trees( w, w.broad.reach, 0, scratch, threads );
      } else {
        helpers::drop_idle( w );
      }
    }

    inline uint32 part_count( const body &b ) {
      return b.combined != nullptr ? b.combined->count : 1;
    }

    inline geometric::shape shape_of( const body &b, uint32 part ) {
      if( b.combined != nullptr ) {
        return part_of( helpers::placed_parts( b ), part );
      }
      return geometric::shape{ b.position, b.rotation, b.core };
    }

    inline bool is_static( const body &b ) { return b.inverse_mass == 0 && !b.asleep; }
  } // namespace physics
} // namespace styx
