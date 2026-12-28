#pragma once

namespace styx {
  namespace physics {
    namespace helpers {
      // What a contact's points that pushed came to in its step.
      struct blow {
        fp64 speed, impulse;
      };
      inline blow blow_of( const contact_set &s, uint32 i ) {
        const contact_blow &c = s.blows[i];
        blow                r{ 0, 0 };
        for( uint32 k = 0; k < s.keys[i].count; ++k ) {
          if( c.given[k] > 0 ) {
            r.speed = std::fmax( r.speed, c.closing[k] );
            r.impulse += c.given[k];
          }
        }
        return r;
      }

      inline bool is_hit( const blow &b, const hit_options &o ) {
        return b.impulse > 0 && b.impulse >= o.impulse && b.speed >= o.speed;
      }

      // m/s: bodies that still close faster than this after a step that pushed them weren't stopped
      // in it. What rests or settles is slower.
      constexpr fp64 unstopped_speed = 0.5;
    } // namespace helpers

    inline col::slice<hit> find_hits( const world &w, const hit_options &o, mem::arena_ref arena ) {
      col::slice<hit> out{ nullptr, 0 };
      for( uint32 i = 0; i < w.contacts.count; ++i ) {
        const contact_key  &c     = w.contacts.keys[i];
        const helpers::blow now   = helpers::blow_of( w.contacts, i );
        helpers::blow       all   = now;
        bool                again = false;
        if( now.speed > helpers::unstopped_speed && c.from != no_contact && !c.from_resting ) {
          const helpers::blow last = helpers::blow_of( w.last_contacts, c.from );
          if( last.speed > helpers::unstopped_speed ) {
            all.speed   = std::fmax( now.speed, last.speed );
            all.impulse = now.impulse + last.impulse;
            again       = helpers::is_hit( last, o );
          }
        }
        if( !helpers::is_hit( all, o ) ) {
          continue;
        }
        const contact_anchors &anchors = w.contacts.anchors[i];
        const body            &ba = w.bodies[c.a], &bb = w.bodies[c.b];
        vec3                   on_a( 0, 0, 0 ), on_b( 0, 0, 0 ); // in each body's frame
        for( uint32 k = 0; k < c.count; ++k ) {
          const fp64 part = std::fmax( w.contacts.blows[i].given[k], 0.0 ) / now.impulse;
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
        h->speed   = all.speed;
        h->impulse = all.impulse;
        h->again   = again;
      }
      return out;
    }
  } // namespace physics
} // namespace styx
