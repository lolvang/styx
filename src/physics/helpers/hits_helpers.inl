#pragma once

#include "threads_helpers.inl"

// What the contacts gave in a step, kept by speed for find_hits (hits.h).

namespace styx {
  namespace physics {
    namespace helpers {
      // What a contact's points that pushed came to in its step.
      struct blow_sum {
        fp64 speed, impulse;
      };
      inline blow_sum blow_of( const contact_set &s, uint32 i ) {
        const contact_blow &c = s.blows[i];
        blow_sum            r{ 0, 0 };
        for( uint32 k = 0; k < s.keys[i].count; ++k ) {
          if( c.given[k] > 0 ) {
            r.speed = std::fmax( r.speed, c.closing[k] );
            r.impulse += c.given[k];
          }
        }
        return r;
      }

      // m/s: bodies that still close faster than this after a step that pushed them weren't stopped
      // in it. What rests or settles is slower.
      constexpr fp64 unstopped_speed = 0.5;

      // A contact's blow in the latest step, and with the start of it in the step before, if there
      // was one: `last`, else without an impulse.
      struct whole_blow {
        blow_sum all, last;
        fp64     impulse; // the latest step's part
      };
      inline whole_blow whole_blow_of( const world &w, uint32 i ) {
        const contact_key &c   = w.contacts.keys[i];
        const blow_sum     now = blow_of( w.contacts, i );
        whole_blow         r{ now, blow_sum{ 0, 0 }, now.impulse };
        if( now.speed > unstopped_speed && c.from != no_contact && !c.from_resting ) {
          const blow_sum last = blow_of( w.last_contacts, c.from );
          if( last.speed > unstopped_speed ) {
            r.all  = blow_sum{ std::fmax( now.speed, last.speed ), now.impulse + last.impulse };
            r.last = last;
          }
        }
        return r;
      }

      constexpr fp32 no_speed = -1; // of a contact that didn't push: below any that is asked for

      inline contact_hit contact_hit_of( const world &w, uint32 i ) {
        // as blow_of, but without branches, which would go wrong as often as not: the points that a
        // contact doesn't have gave nothing
        const contact_blow &c     = w.contacts.blows[i];
        fp64                speed = 0, impulse = 0;
        for( uint32 k = 0; k < geometric::manifold_point_room; ++k ) {
          const fp64 given   = c.given[k] > 0 ? c.given[k] : 0;
          const fp64 closing = c.given[k] > 0 ? c.closing[k] : 0;
          impulse += given;
          speed = closing > speed ? closing : speed;
        }
        if( speed > unstopped_speed ) { // few: the step before may have some of it
          const blow_sum all = whole_blow_of( w, i ).all;
          speed              = all.speed;
          impulse            = all.impulse;
        }
        return contact_hit{ impulse > 0 ? fp32( speed ) : no_speed, fp32( impulse ) };
      }

      struct hits_work {
        world       *w;
        thr::worker *threads;
      };
      enum hits_pass : uint8 {
        hits_fill // blocks of contact_set::hits
      };
      inline void do_pass( const hits_work &s, hits_pass, uint32 from, uint32 to ) {
        col::scan_array<contact_hit> &hits = s.w->contacts.hits;
        for( uint32 k = from; k < to; ++k ) {
          const col::slice<contact_hit> block = hits.block( k );
          for( usize i = 0; i < block.count; ++i ) {
            block.data[i] = contact_hit_of( *s.w, uint32( k * hits.per_block + i ) );
          }
          hits.update_block( k );
        }
      }

      // How many blocks a thread should have at least: some tenths of a microsecond of work.
      constexpr uint32 least_hit_blocks = 2;

      // For a solver to call once the contacts have all that they gave. By itself, after the
      // solver's own passes: compilers make those slower with this among them.
      inline void fill_hits( world &w, thr::worker *threads ) {
        w.contacts.hits.resize( w.contacts.count );
        run_pass(
          hits_work{ &w, threads }, hits_fill, 0, uint32( w.contacts.hits.blocks ), least_hit_blocks
        );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
