#pragma once

#include "queries.h"

#include "helpers/storing_helpers.inl"

namespace styx {
  namespace physics {
    inline saved_bodies save_bodies(
      const world &w, const body_id *ids, uint32 count,
      col::slice<const geometric::named_hull> hulls, mem::arena_ref memory, mem::arena_ref scratch,
      const stored_origin &from_here
    ) {
      const usize                    mark  = scratch.pos();
      const geometric::hulls_by_data table = geometric::sort_by_data( hulls, scratch );
      helpers::save_plan             p     = helpers::plan_save( w, ids, count, scratch );
      saved_bodies                   r{ storing_ok, body_id{ 0, 0 }, { nullptr, 0 } };
      if( p.split.generation != 0 ) {
        scratch.pop( scratch.pos() - mark );
        r.status = storing_joint_split;
        r.at     = p.split;
        return r;
      }
      const uint32 *ring = helpers::find_rings( w, p, scratch );
      uint8        *data = static_cast<uint8 *>( memory.push_bytes( helpers::header_size, 1 ) );
      const usize   from = memory.pos();
      for( uint32 place = 0; place < p.count && r.status == storing_ok; ++place ) {
        r.status = helpers::write_body( w, p, place, ring, from_here.at, table, memory );
        r.at     = r.status == storing_ok ? r.at : id_of_body( w, p.slots[place] );
      }
      const usize size = helpers::header_size + memory.pos() - from;
      if( r.status == storing_ok ) {
        helpers::stored_header h{
          helpers::stored_mark,
          size,
          0,
          helpers::stored_version,
          p.count,
          p.joints,
          p.contacts,
          { from_here.cell[0], from_here.cell[1], from_here.cell[2] }
        };
        mem::byte_stream s = mem::write_stream( data, helpers::header_size );
        helpers::pass_header( s, h );
        h.sum = helpers::sum_of_stored( data, size ); // of all but itself, which is last
        s.at -= sizeof( h.sum );
        mem::pass( s, h.sum );
        r.bytes = col::slice<const uint8>{ data, size };
      } else {
        memory.pop( size );
      }
      scratch.pop( scratch.pos() - mark );
      return r;
    }

    inline body_load start_load(
      col::slice<const uint8> bytes, col::slice<const geometric::named_hull> hulls,
      mem::arena_ref memory
    ) {
      body_load l{
        storing_damaged,
        0,
        0,
        0,
        nullptr,
        bytes,
        helpers::header_size,
        { { nullptr, 0 } },
        { vec3( 0, 0, 0 ), { 0, 0, 0 } }
      };
      if( bytes.count < helpers::header_size ) {
        return l;
      }
      helpers::stored_header h;
      mem::byte_stream       s = mem::read_stream( bytes.data, bytes.count );
      helpers::pass_header( s, h );
      if(
        h.mark != helpers::stored_mark || h.version != helpers::stored_version ||
        h.size != bytes.count || h.sum != helpers::sum_of_stored( bytes.data, bytes.count )
      ) {
        return l;
      }
      const usize mark = memory.pos();
      l.status = helpers::check_stored( bytes, h, geometric::sort_by_name( hulls, memory ) );
      memory.pop( memory.pos() - mark );
      return l.status == storing_ok ? helpers::begin_load( bytes, hulls, memory ) : l;
    }

    inline bool load_some(
      world &w, body_load &l, uint32 most, const contact_options &o, mem::arena_ref scratch
    ) {
      if( l.status != storing_ok ) {
        return false;
      }
      helpers::drop_released( w ); // so that there is room for each slot once
      mem::byte_stream s = mem::read_stream( l.bytes.data, l.bytes.count );
      s.at               = l.at;
      for( uint32 n = 0; n < most && l.loaded < l.bodies; ++n ) {
        const usize                    mark = scratch.pos();
        helpers::stored_body           r    = helpers::read_body( s, l.loaded );
        const geometric::read_core_res of   = geometric::read_core( s, l.hulls );
        r.b.core                            = of.core;
        r.b.combined                        = of.combined;
        r.b.position += l.origin.at;
        const body_id id = helpers::put_body( w, r, scratch );
        l.ids[l.loaded]  = id;
        if( r.kind == helpers::stored_asleep ) {
          helpers::join_ring( w, id, l.ids[r.ring] );
        }
        for( uint32 k = 0; k < r.joints; ++k ) {
          joint  j;
          uint32 ends[2];
          helpers::pass_joint( s, j, ends );
          helpers::put_joint( w, j, l.ids[ends[0]], l.ids[ends[1]] );
        }
        helpers::stored_contact *theirs = scratch.push_array<helpers::stored_contact>( r.contacts );
        for( uint32 k = 0; k < r.contacts; ++k ) {
          helpers::pass_contact( s, theirs[k] );
        }
        helpers::put_contacts( w, id, theirs, r.contacts, l.ids, o, scratch );
        ++l.loaded;
        scratch.pop( scratch.pos() - mark );
      }
      l.at = s.at;
      return l.loaded < l.bodies;
    }

    inline body_load load_bodies(
      world &w, col::slice<const uint8> bytes, col::slice<const geometric::named_hull> hulls,
      const contact_options &o, mem::arena_ref memory, mem::arena_ref scratch
    ) {
      body_load l = start_load( bytes, hulls, memory );
      load_some( w, l, l.bodies, o, scratch );
      return l;
    }
  } // namespace physics
} // namespace styx
