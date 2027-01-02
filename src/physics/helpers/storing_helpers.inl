#pragma once
#include <cmath>

#include "active_helpers.inl"
#include "borders_helpers.inl"
#include "contacts_helpers.inl"
#include "resting_helpers.inl"

// The bytes of storing.h: a header, then the bodies one after another. Behind each body are its
// joints and contacts with bodies before it, so they can be put in as they come.

namespace styx {
  namespace physics {
    namespace helpers {
      constexpr uint64 stored_mark    = 0x59444f4258595453ull; // "STYXBODY"
      constexpr uint32 stored_version = 4;                     // raise it with any change here
      constexpr usize  header_size    = 64;
      constexpr usize  record_room    = 1024; // more than any one record takes

      struct stored_header {
        uint64 mark, size, sum;
        uint32 version, bodies, joints, contacts;
        int64  cell[3]; // stored_origin::cell
      };

      inline void pass_header( mem::byte_stream &s, stored_header &h ) {
        mem::pass( s, h.mark );
        mem::pass( s, h.version );
        mem::pass( s, h.bodies );
        mem::pass( s, h.joints );
        mem::pass( s, h.contacts );
        for( int64 &c : h.cell ) {
          mem::pass( s, c );
        }
        mem::pass( s, h.size );
        mem::pass( s, h.sum ); // last: of all the others and what follows
      }

      inline uint64 sum_of_stored( const uint8 *data, usize size ) {
        const uint64 h = mem::checksum( data, header_size - 8, stored_mark );
        return mem::checksum( data + header_size, size - header_size, h );
      }

      enum stored_kind : uint8 {
        stored_static = 0,
        stored_asleep = 1,
        stored_moving = 2, // or frozen
      };

      // What is stored of a body besides its shape's core.
      struct stored_body {
        body   b; // its mass and speed as when it is awake
        uint8  kind;
        uint32 ring; // the first body of those it sleeps with, or itself
        uint32 joints, contacts;
      };

      inline void pass_body( mem::byte_stream &s, stored_body &r ) {
        body &b = r.b;
        mem::pass( s, r.kind );
        mem::pass( s, r.joints );
        mem::pass( s, r.contacts );
        mem::pass( s, b.lasting_id );
        geometric::pass( s, b.position );
        geometric::pass( s, b.rotation );
        mem::pass( s, b.friction );
        mem::pass( s, b.restitution );
        mem::pass( s, b.rolling );
        mem::pass( s, b.group );
        if( r.kind == stored_asleep ) {
          mem::pass( s, b.sleep_time );
          mem::pass( s, r.ring );
        }
        // static ones have neither mass nor speed, as a rule
        const vec3 none( 0, 0, 0 );
        bool       moves = !( b.velocity == none ) || !( b.angular_velocity == none );
        bool       heavy = b.inverse_mass != 0 || !( b.inertia_local == mat3( 0.0 ) );
        mem::pass_flag( s, moves );
        mem::pass_flag( s, heavy );
        if( moves ) {
          geometric::pass( s, b.velocity );
          geometric::pass( s, b.angular_velocity );
        }
        if( heavy ) {
          mem::pass( s, b.inverse_mass );
          geometric::pass( s, b.inertia_local );
          geometric::pass( s, b.inverse_inertia_local );
          mem::pass_flag( s, b.gyroscopic );
        }
      }

      // `ends` are the places of the joint's bodies among the bytes.
      inline void pass_joint( mem::byte_stream &s, joint &j, uint32 ends[2] ) {
        mem::pass( s, ends[0] );
        mem::pass( s, ends[1] );
        geometric::pass( s, j.local_a );
        geometric::pass( s, j.local_b );
        mem::pass_flag( s, j.hinge );
        geometric::pass( s, j.axis_a );
        geometric::pass( s, j.axis_b );
        geometric::pass( s, j.perp_a[0] );
        geometric::pass( s, j.perp_a[1] );
        geometric::pass( s, j.ref_a );
        geometric::pass( s, j.ref_b );
        mem::pass_flag( s, j.limit );
        mem::pass( s, j.lower );
        mem::pass( s, j.upper );
        mem::pass_flag( s, j.tilt_limit );
        mem::pass( s, j.most_tilt );
        mem::pass( s, j.hertz );
        mem::pass( s, j.damping_ratio );
        mem::pass( s, j.friction );
        mem::pass( s, j.motor_speed );
        mem::pass( s, j.target_time );
        mem::pass( s, j.target_angle );
        geometric::pass( s, j.target_pose );
        geometric::pass( s, j.impulse.force );
        mem::pass( s, j.impulse.align[0] );
        mem::pass( s, j.impulse.align[1] );
        mem::pass( s, j.impulse.limit );
        mem::pass( s, j.impulse.tilt );
        geometric::pass( s, j.impulse.friction );
      }

      // What a contact gave the body that it is stored with, and where. The shapes are asked anew
      // for the rest, so a fp32 is enough.
      struct stored_contact {
        bool   among;            // the other body is among the bytes too
        uint64 other;            // its place there, else its lasting id
        uint32 part, other_part; // of the body, and of the other one
        fp64   force;            // contact_sleep::force
        fp64   twist;            // about the normal: the same for both bodies
        vec3   friction, rolling;
        uint8  count;
        fp64   normal[geometric::manifold_point_room];
        vec3   point[geometric::manifold_point_room]; // in the body's frame
      };

      inline void pass_rounded( mem::byte_stream &s, vec3 &v ) {
        fp64 at[3] = { v.x, v.y, v.z };
        for( fp64 &x : at ) {
          mem::pass_rounded( s, x );
        }
        v = vec3( at[0], at[1], at[2] );
      }

      inline void pass_contact( mem::byte_stream &s, stored_contact &c ) {
        mem::pass_flag( s, c.among );
        mem::pass( s, c.other );
        mem::pass( s, c.part );
        mem::pass( s, c.other_part );
        mem::pass_rounded( s, c.force );
        mem::pass_rounded( s, c.twist );
        pass_rounded( s, c.friction );
        pass_rounded( s, c.rolling );
        mem::pass( s, c.count );
        s.ended = s.ended || c.count > geometric::manifold_point_room;
        for( uint32 k = 0; k < c.count && !s.ended; ++k ) {
          mem::pass_rounded( s, c.normal[k] );
          pass_rounded( s, c.point[k] );
        }
      }

      // Whether the one at `place` can be put in a world: a body with a position that is no number
      // can't, for one.
      inline bool is_sound( const stored_body &r, uint32 place ) {
        const body &b = r.b;
        const fp64  l = b.rotation.x * b.rotation.x + b.rotation.y * b.rotation.y +
                        b.rotation.z * b.rotation.z + b.rotation.w * b.rotation.w;
        return r.kind <= stored_moving && r.ring <= place && is_finite( b.position ) &&
               std::fabs( l - 1 ) < 1e-3 && is_finite( b.velocity ) &&
               is_finite( b.angular_velocity ) && std::isfinite( b.inverse_mass ) &&
               ( b.inverse_mass != 0 ) == ( r.kind != stored_static ) && b.inverse_mass >= 0;
      }

      // ---- Saving ----

      // The bodies to save and, per body, lists of the joints and the latest contacts that go
      // behind it.
      struct save_plan {
        uint32 *slots; // in the order of the bytes
        uint32  count;
        uint32 *place;                        // per slot, where it comes there, or no_body
        uint32 *first_joint, *next_joint;     // per place, and per joint
        uint32 *first_contact, *next_contact; // per place, and per contact of world::contacts
        uint32  joints, contacts;             // written so far
        body_id split;                        // a body with a joint that is split, or 0
      };

      inline save_plan plan_save(
        const world &w, const body_id *ids, uint32 count, mem::arena_ref scratch
      ) {
        save_plan p;
        p.place = scratch.push_array<uint32>( w.body_count );
        p.slots = scratch.push_array<uint32>( count );
        p.count = p.joints = p.contacts = 0;
        p.split                         = body_id{ 0, 0 };
        for( uint32 i = 0; i < w.body_count; ++i ) {
          p.place[i] = no_body;
        }
        // static ones first: a contact is held in the list of the other body, which so comes later
        for( uint32 pass = 0; pass < 2; ++pass ) {
          for( uint32 i = 0; i < count; ++i ) {
            const body  *b    = find_body( w, ids[i] );
            const uint32 slot = ids[i].slot;
            if( b != nullptr && p.place[slot] == no_body && is_static( *b ) == ( pass == 0 ) ) {
              p.place[slot]      = p.count;
              p.slots[p.count++] = slot;
            }
          }
        }
        p.first_joint   = scratch.push_array<uint32>( p.count );
        p.first_contact = scratch.push_array<uint32>( p.count );
        p.next_joint    = scratch.push_array<uint32>( w.joint_count );
        p.next_contact  = scratch.push_array<uint32>( w.contacts.count );
        for( uint32 i = 0; i < p.count; ++i ) {
          p.first_joint[i] = p.first_contact[i] = no_contact;
        }
        for( uint32 i = w.joint_count; i-- > 0; ) { // backwards, so that the lists rise
          const joint &j = w.joints[i];
          if( !j.used || ( p.place[j.a] == no_body && p.place[j.b] == no_body ) ) {
            continue;
          }
          const uint32 a = p.place[j.a], b = p.place[j.b];
          if( a == no_body || b == no_body ) {
            p.split = id_of_body( w, a == no_body ? j.b : j.a );
            continue;
          }
          const uint32 later   = a > b ? a : b;
          p.next_joint[i]      = p.first_joint[later];
          p.first_joint[later] = i;
        }
        for( uint32 i = w.contacts.count; i-- > 0; ) {
          const contact_key &c = w.contacts.keys[i];
          const uint32       a = p.place[c.a], b = p.place[c.b];
          if( a == no_body && b == no_body ) {
            continue;
          }
          uint32 later = a; // of those that are there
          if( a == no_body || ( b != no_body && b > a ) ) {
            later = b;
          }
          p.next_contact[i]      = p.first_contact[later];
          p.first_contact[later] = i;
        }
        return p;
      }

      inline void write_record( mem::arena_ref memory, const uint8 *data, usize size ) {
        std::memcpy( memory.push_bytes( size, 1 ), data, size );
      }

      // Writes a contact behind the body at `place`, if it belongs there. How many it wrote.
      inline uint32 write_contact(
        const world &w, const save_plan &p, uint32 place, const contact_parts &from,
        mem::arena_ref memory
      ) {
        const contact_key &c    = *from.key;
        const uint32       slot = p.slots[place], other = other_of( c, slot );
        const body        &o = w.bodies[other];
        const bool         here =
          c.generation_a == w.bodies[c.a].generation && c.generation_b == w.bodies[c.b].generation;
        const bool among = p.place[other] != no_body;
        if( !here || ( among ? p.place[other] > place : o.lasting_id == 0 ) ) {
          return 0;
        }
        const fp64     side = c.a == slot ? 1 : -1;
        const vec3    *at   = c.a == slot ? from.anchors->local_a : from.anchors->local_b;
        stored_contact r;
        r.among      = among;
        r.other      = among ? p.place[other] : o.lasting_id;
        r.part       = c.a == slot ? c.part_a : c.part_b;
        r.other_part = c.a == slot ? c.part_b : c.part_a;
        r.force      = from.sleep->force;
        r.twist      = from.impulse->twist;
        r.friction   = from.impulse->friction * side;
        r.rolling    = from.impulse->rolling * side;
        r.count      = c.count;
        for( uint32 k = 0; k < c.count; ++k ) {
          r.normal[k] = from.impulse->normal[k];
          r.point[k]  = at[k];
        }
        uint8            room[record_room];
        mem::byte_stream s = mem::write_stream( room, sizeof room );
        pass_contact( s, r );
        write_record( memory, room, s.at );
        return 1;
      }

      // Writes the body at `place` with its joints and contacts. Not ok when it couldn't be loaded.
      // `ring` holds per place the first body of the same ring.
      inline storing_status write_body(
        const world &w, save_plan &p, uint32 place, const uint32 *ring, const vec3 &origin,
        const geometric::hulls_by_data &hulls, mem::arena_ref memory
      ) {
        const uint32 slot = p.slots[place];
        stored_body  r;
        r.b = w.bodies[slot];
        r.b.position -= origin;
        r.kind = stored_moving;
        if( is_static( r.b ) ) {
          r.kind = stored_static;
        } else if( r.b.asleep && !r.b.frozen ) {
          r.kind = stored_asleep;
        }
        r.ring     = ring[place];
        r.joints   = 0;
        r.contacts = 0;
        if( r.b.asleep ) {
          r.b.inverse_mass          = r.b.awake_inverse_mass;
          r.b.inverse_inertia_local = r.b.awake_inverse_inertia_local;
        }
        if( r.b.frozen ) {
          r.b.velocity         = r.b.frozen_velocity;
          r.b.angular_velocity = r.b.frozen_angular;
        }
        uint8            room[record_room];
        mem::byte_stream s = mem::write_stream( room, sizeof room );
        pass_body( s, r );
        const bool  named = write_core( s, r.b.core, hulls );
        uint8      *start = static_cast<uint8 *>( memory.push_bytes( s.at, 1 ) );
        const usize size  = s.at;
        std::memcpy( start, room, size );
        for( uint32 i = p.first_joint[place]; i != no_contact; i = p.next_joint[i] ) {
          joint  j       = w.joints[i];
          uint32 ends[2] = { p.place[j.a], p.place[j.b] };
          s              = mem::write_stream( room, sizeof room );
          pass_joint( s, j, ends );
          write_record( memory, room, s.at );
          ++r.joints;
        }
        for( uint32 i = p.first_contact[place]; i != no_contact; i = p.next_contact[i] ) {
          r.contacts += write_contact( w, p, place, parts_at( w.contacts, i ), memory );
        }
        for( uint32 at            = r.kind == stored_static ? no_contact : w.resting.first[slot];
             at != no_contact; at = next_resting( w, at, slot ) ) {
          r.contacts +=
            write_contact( w, p, place, parts_of( w.resting.items[at].contact ), memory );
        }
        p.joints += r.joints;
        p.contacts += r.contacts;
        s = mem::write_stream( room, sizeof room ); // once more, now that the numbers are known
        pass_body( s, r );
        std::memcpy( start, room, s.at );
        if( !named ) {
          return storing_unnamed_hull;
        }
        return is_sound( r, place ) ? storing_ok : storing_unsound;
      }

      // Per place, the first body of the ring it sleeps in; itself when it has none.
      inline const uint32 *find_rings(
        const world &w, const save_plan &p, mem::arena_ref scratch
      ) {
        uint32 *ring = scratch.push_array<uint32>( p.count );
        for( uint32 i = 0; i < p.count; ++i ) {
          ring[i] = no_body;
        }
        for( uint32 i = 0; i < p.count; ++i ) {
          if( ring[i] != no_body ) {
            continue;
          }
          ring[i] = i;
          for( uint32 at = w.bodies[p.slots[i]].next_asleep; at != no_island && at != p.slots[i];
               at        = w.bodies[at].next_asleep ) {
            if( p.place[at] != no_body ) {
              ring[p.place[at]] = i;
            }
          }
        }
        return ring;
      }

      // ---- Loading ----

      inline stored_body read_body( mem::byte_stream &s, uint32 place ) {
        stored_body r;
        r.b    = free_body( 1 );
        r.kind = stored_static;
        r.ring = place;
        pass_body( s, r );
        return r;
      }

      // Goes through all of the bytes behind the header as a load will, and says whether it can.
      inline storing_status check_stored(
        col::slice<const uint8> bytes, const stored_header &h, const geometric::hulls_by_name &hulls
      ) {
        mem::byte_stream s      = mem::read_stream( bytes.data, bytes.count );
        storing_status   status = storing_ok;
        uint64           joints = 0, contacts = 0;
        s.at = header_size;
        for( uint32 place = 0; place < h.bodies; ++place ) {
          const stored_body              r    = read_body( s, place );
          const geometric::read_core_res core = geometric::read_core( s, hulls );
          if( s.ended || !is_sound( r, place ) || core.status == geometric::read_core_damaged ) {
            return storing_damaged;
          }
          status = core.status == geometric::read_core_unknown ? storing_unnamed_hull : status;
          for( uint32 k = 0; k < r.joints; ++k ) {
            joint  j;
            uint32 ends[2];
            pass_joint( s, j, ends );
            const uint32 later = ends[0] > ends[1] ? ends[0] : ends[1];
            if( s.ended || later != place || ends[0] == ends[1] ) {
              return storing_damaged;
            }
          }
          for( uint32 k = 0; k < r.contacts; ++k ) {
            stored_contact c;
            pass_contact( s, c );
            if( s.ended || ( c.among && c.other >= place ) ) {
              return storing_damaged;
            }
          }
          joints += r.joints;
          contacts += r.contacts;
        }
        const bool whole = s.at == bytes.count && joints == h.joints && contacts == h.contacts;
        return whole ? status : storing_damaged;
      }

      // What stored bytes hold, after looking through all of them. The header counts only when they
      // are ok.
      struct bytes_seen {
        storing_status status;
        stored_header  h;
      };
      inline bytes_seen look_through(
        col::slice<const uint8> bytes, const geometric::hulls_by_name &hulls
      ) {
        bytes_seen seen{ storing_damaged, {} };
        if( bytes.count < header_size ) {
          return seen;
        }
        mem::byte_stream s = mem::read_stream( bytes.data, bytes.count );
        pass_header( s, seen.h );
        if(
          seen.h.mark == stored_mark && seen.h.version == stored_version &&
          seen.h.size == bytes.count && seen.h.sum == sum_of_stored( bytes.data, bytes.count )
        ) {
          seen.status = check_stored( bytes, seen.h, hulls );
        }
        return seen;
      }

      // The load of bytes that were looked through before. The hulls stay in use until it is done.
      inline body_load begin_load(
        col::slice<const uint8> bytes, const geometric::hulls_by_name &hulls, mem::arena_ref memory
      ) {
        stored_header    h;
        mem::byte_stream s = mem::read_stream( bytes.data, bytes.count );
        pass_header( s, h );
        body_load l;
        l.status = storing_ok;
        l.bodies = h.bodies;
        l.joints = h.joints;
        l.loaded = 0;
        l.bytes  = bytes;
        l.at     = header_size;
        l.hulls  = hulls;
        l.origin = stored_origin{ vec3( 0, 0, 0 ), { h.cell[0], h.cell[1], h.cell[2] } };
        l.ids    = memory.push_array<body_id>( h.bodies );
        return l;
      }

      // Puts a body in the world that is asleep, frozen or static.
      inline body_id put_body( world &w, const stored_body &r, mem::arena_ref scratch ) {
        const body_id id = take_body_slot( w );
        body          b  = r.b;
        b.generation     = id.generation;
        b.used           = true;
        set_shape( b, r.b.core );
        b.inverse_inertia             = world_inverse_inertia( b );
        b.awake_inverse_mass          = b.inverse_mass;
        b.awake_inverse_inertia_local = b.inverse_inertia_local;
        if( r.kind != stored_static ) {
          const vec3 v = b.velocity, turn = b.angular_velocity;
          sleep_body( b );
          b.frozen = r.kind == stored_moving;
          if( b.frozen ) {
            b.frozen_velocity                = v;
            b.frozen_angular                 = turn;
            w.frozen.slots[w.frozen.count++] = id.slot;
          }
        }
        drop_contacts_of( w, id.slot );
        w.bodies[id.slot] = b;
        note_active( w, id.slot );
        note_added( w, id.slot, scratch );
        return id;
      }

      // Puts a body in the ring of one that still sleeps.
      inline void join_ring( world &w, body_id id, body_id first ) {
        body *b = find_body( w, first );
        if( b == nullptr || !b->asleep || b->frozen || first.slot == id.slot ) {
          return;
        }
        w.bodies[id.slot].next_asleep = b->next_asleep == no_island ? first.slot : b->next_asleep;
        b->next_asleep                = id.slot;
      }

      inline void put_joint( world &w, joint j, body_id a, body_id b ) {
        if( find_body( w, a ) == nullptr || find_body( w, b ) == nullptr ) {
          return; // it was removed since the first part of the load
        }
        const joint_id id = take_joint_slot( w );
        j.a               = a.slot;
        j.b               = b.slot;
        j.generation      = id.generation;
        j.used            = true;
        w.joints[id.slot] = j;
        note_joint( w, a.slot, b.slot );
      }

      // Gives a contact that was found now what the body in `slot` got from it when it was stored,
      // each point from the closest one then.
      inline void give_stored( contact_pair &c, uint32 slot, const stored_contact &r ) {
        const fp64  side = c.key.a == slot ? 1 : -1;
        const vec3 *at   = c.key.a == slot ? c.anchors.local_a : c.anchors.local_b;
        bool        taken[geometric::manifold_point_room] = {};
        c.sleep.force                                     = r.force;
        c.impulse.twist                                   = r.twist;
        c.impulse.friction                                = r.friction * side;
        c.impulse.rolling                                 = r.rolling * side;
        for( uint32 i = 0; i < c.key.count; ++i ) {
          uint32 best   = r.count;
          fp64   best_d = contact_margin * contact_margin;
          for( uint32 k = 0; k < r.count; ++k ) {
            const vec3 d = at[i] - r.point[k];
            if( !taken[k] && dot( d, d ) < best_d ) {
              best_d = dot( d, d );
              best   = k;
            }
          }
          if( best < r.count ) {
            taken[best]         = true;
            c.impulse.normal[i] = r.normal[best];
          }
        }
      }

      // Finds the contacts of a body that was just put in with what rests around it, and holds
      // them. `theirs` are what the bytes know of them.
      inline void put_contacts(
        world &w, body_id id, const stored_contact *theirs, uint32 count, const body_id *ids,
        const contact_options &o, mem::arena_ref scratch
      ) {
        const usize                 mark  = scratch.pos();
        const col::slice<body_pair> pairs = find_pairs_of( w, id, o.reach, scratch );
        for( usize i = 0; i < pairs.count; ++i ) {
          const body_pair &p     = pairs.data[i];
          const uint32     other = other_of( p, id.slot );
          const body      &b     = w.bodies[other];
          if( b.inverse_mass != 0 || !( b.asleep || w.bodies[id.slot].asleep ) ) {
            continue;
          }
          const usize                    before = scratch.pos();
          const col::slice<contact_pair> found  = contacts_between( w, p, o, scratch );
          for( usize j = 0; j < found.count; ++j ) {
            contact_pair &c          = found.data[j];
            const uint32  part       = p.a == id.slot ? c.key.part_a : c.key.part_b;
            const uint32  other_part = p.a == id.slot ? c.key.part_b : c.key.part_a;
            c.sleep.middle = c.sleep.under = vec3f( 0, 0, 0 );
            for( uint32 k = 0; k < count; ++k ) {
              const stored_contact &r = theirs[k];
              const bool            same =
                r.among ? ids[r.other].slot == other && ids[r.other].generation == b.generation :
                          r.other == b.lasting_id;
              if( same && r.part == part && r.other_part == other_part ) {
                give_stored( c, id.slot, r );
                break;
              }
            }
            hold_contact( w, c );
          }
          scratch.pop( scratch.pos() - before );
        }
        scratch.pop( scratch.pos() - mark );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
