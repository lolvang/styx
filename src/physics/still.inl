#pragma once
#include <cstring>

namespace styx {
  namespace physics {
    inline still_world make_still_world( uint32 bodies, mem::arena_ref memory ) {
      still_world s;
      s.poses     = make_poses( bodies, memory );
      s.shapes    = memory.push_array<still_shape>( bodies );
      s.trees     = geometric::make_box_trees( 0, 1, 1, memory );
      s.has_trees = true;
      // there are never more nodes than items
      s.trees.nodes = memory.push_array<geometric::box_node>( bodies );
      return s;
    }

    inline void copy_world( const world &w, still_world &to ) {
      copy_poses( w, to.poses );
      for( uint32 i = 0; i < w.body_count; ++i ) {
        const body &b = w.bodies[i];
        if( b.used ) {
          to.shapes[i] = still_shape{ b.core, b.bound, b.group };
        }
      }
      to.has_trees = w.broad.options.enabled;
      if( to.has_trees ) {
        const geometric::box_trees &from = w.broad.trees;
        to.trees.tree[0]                 = from.tree[0];
        to.trees.tree[1]                 = from.tree[1];
        to.trees.node_count              = from.node_count;
        if( from.node_count > 0 ) {
          std::memcpy(
            to.trees.nodes, from.nodes, from.node_count * sizeof( geometric::box_node )
          );
        }
      }
    }

    inline const body_pose *find_body( const still_world &s, body_id id ) {
      if( id.slot >= s.poses.count || id.generation == 0 ) {
        return nullptr;
      }
      const body_pose &p = s.poses.bodies[id.slot];
      return p.generation == id.generation ? &p : nullptr;
    }

    inline body_id id_of_body( const still_world &s, uint32 slot ) {
      return body_id{ slot, s.poses.bodies[slot].generation };
    }

    inline geometric::shape shape_of( const still_world &s, uint32 slot, uint32 part ) {
      const pose &at = s.poses.bodies[slot].at;
      return part_of( geometric::shape{ at.position, at.rotation, s.shapes[slot].core }, part );
    }
  } // namespace physics
} // namespace styx
