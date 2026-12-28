#pragma once

#include "helpers/hits_helpers.inl"

namespace styx {
  namespace physics {
    namespace helpers {
      inline bool is_hit( const blow_sum &b, const hit_options &o ) {
        return b.impulse > 0 && b.impulse >= o.impulse && b.speed >= o.speed &&
               b.speed < o.speed_below;
      }

      // The options' limits as contact_hit has the values, which are rounded: a little further out,
      // so that a search finds all that may be a hit.
      inline fp32 rounded_down( fp64 x ) { return fp32( std::fmax( x, 0.0 ) * ( 1 - 1e-6 ) ); }
      inline fp32 rounded_up( fp64 x ) { return fp32( std::fmax( x, 0.0 ) * ( 1 + 1e-6 ) ); }
    } // namespace helpers

    inline col::slice<hit> find_hits( const world &w, const hit_options &o, mem::arena_ref arena ) {
      col::slice<hit>               out{ nullptr, 0 };
      const fp32                    impulse = helpers::rounded_down( o.impulse );
      col::scan_search<contact_hit> found   = w.contacts.hits.search(
        helpers::rounded_down( o.speed ), helpers::rounded_up( o.speed_below )
      );
      while( const contact_hit *at = found.next() ) {
        if( at->impulse < impulse ) {
          continue;
        }
        const uint32              i = uint32( found.index );
        const helpers::whole_blow b = helpers::whole_blow_of( w, i );
        if( !helpers::is_hit( b.all, o ) ) {
          continue;
        }
        const contact_key     &c       = w.contacts.keys[i];
        const contact_anchors &anchors = w.contacts.anchors[i];
        const body            &ba = w.bodies[c.a], &bb = w.bodies[c.b];
        vec3                   on_a( 0, 0, 0 ), on_b( 0, 0, 0 ); // in each body's frame
        for( uint32 k = 0; k < c.count; ++k ) {
          const fp64 part = std::fmax( w.contacts.blows[i].given[k], 0.0 ) / b.impulse;
          on_a            = on_a + anchors.local_a[k] * part;
          on_b            = on_b + anchors.local_b[k] * part;
        }
        const vec3 at_a = ba.position + rotate( on_a, ba.rotation );
        const vec3 at_b = bb.position + rotate( on_b, bb.rotation );
        hit       *h    = arena.push_array<hit>( 1 );
        if( out.count == 0 ) {
          out.data = h;
        }
        ++out.count;
        h->contact = i;
        h->a       = body_id{ c.a, c.generation_a };
        h->b       = body_id{ c.b, c.generation_b };
        h->point   = ( at_a + at_b ) * 0.5;
        h->normal  = rotate( anchors.normal_b, bb.rotation );
        h->speed   = b.all.speed;
        h->impulse = b.all.impulse;
        h->again   = helpers::is_hit( b.last, o );
      }
      return out;
    }
  } // namespace physics
} // namespace styx
