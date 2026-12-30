#pragma once

#include "broad_phase_helpers.inl"
#include "threads_helpers.inl"
#include "world_helpers.inl"

// Putting new bodies in a world (namespace styx::physics::helpers, not part of the API).

namespace styx {
  namespace physics {
    namespace helpers {
      // Writes a new body in the slot, which must be taken.
      inline void fill_body( world &w, body_id id, const new_body &n, mem::arena_ref scratch ) {
        body b             = free_body( id.generation );
        b.used             = true;
        b.position         = n.shape.position;
        b.rotation         = n.shape.rotation;
        b.velocity         = n.velocity;
        b.angular_velocity = n.angular_velocity;
        b.friction         = n.friction;
        b.restitution      = n.restitution;
        b.rolling          = n.rolling;
        set_shape( b, n.shape.core, n.combined );
        if( n.density > 0 ) {
          const geometric::mass_properties m =
            n.mass != nullptr     ? *n.mass :
            n.combined != nullptr ? n.combined->mass :
                                    shape_mass_estimate( n.shape.core, scratch );
          if( m.volume > 0 ) {
            b.inverse_mass          = 1 / ( n.density * m.volume );
            b.inertia_local         = m.inertia * n.density;
            b.inverse_inertia_local = inverse( b.inertia_local );
            b.inverse_inertia       = world_inverse_inertia( b );
            b.gyroscopic            = uneven_inertia( b.inertia_local );
          }
        }
        b.awake_inverse_mass          = b.inverse_mass;
        b.awake_inverse_inertia_local = b.inverse_inertia_local;
        w.bodies[id.slot]             = b;
      }

      // Many at once. What only one body has is done on the threads: the body and its box. The
      // lists that all share follow after, in the order given.
      struct bulk_add {
        world          *w;
        const new_body *bodies;
        const body_id  *ids; // the slots taken for them
      };

      inline void fill_bodies( const bulk_add &s, uint32 from, uint32 to, mem::arena_ref scratch ) {
        for( uint32 i = from; i < to; ++i ) {
          fill_body( *s.w, s.ids[i], s.bodies[i], scratch );
          if( s.w->broad.options.enabled ) {
            box_added( *s.w, s.ids[i].slot );
          }
        }
      }

      inline void fill_part( void *data, uint32 from, uint32 to, thr::worker &me ) {
        fill_bodies( **static_cast<const bulk_add **>( data ), from, to, me.scratch );
      }

      inline void add_listed(
        world &w, const new_body *bodies, uint32 count, body_id *ids, mem::arena_ref scratch,
        thr::worker *threads
      ) {
        const usize mark  = scratch.pos();
        body_id    *taken = ids != nullptr ? ids : scratch.push_array<body_id>( count );
        for( uint32 i = 0; i < count; ++i ) {
          taken[i] = take_body_slot( w );
        }
        const bulk_add  s    = { &w, bodies, taken };
        const bulk_add *data = &s;
        const uint32    most = threads_for( threads, count, least_added );
        if( most > 1 ) {
          thr::run_pieces( *threads, fill_part, data, count, piece_for( count, most ), most );
        } else {
          fill_bodies( s, 0, count, scratch );
        }
        for( uint32 i = 0; i < count; ++i ) {
          note_active( w, taken[i].slot );
        }
        if( w.broad.options.enabled ) {
          uint32 *slots = scratch.push_array<uint32>( count );
          for( uint32 tree = 0; tree < 2; ++tree ) {
            uint32 held = 0;
            for( uint32 i = 0; i < count; ++i ) {
              const uint32 slot = taken[i].slot;
              if( tree_of( w.bodies[slot] ) == tree ) {
                mark_changed( w.broad, slot );
                slots[held++] = slot;
              }
            }
            add_boxes( w.broad.trees, tree, slots, held, scratch, threads );
          }
        }
        scratch.pop( scratch.pos() - mark );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
