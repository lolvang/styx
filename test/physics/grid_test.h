#pragma once
#include <cmath>
#include <cstring>

namespace styx {
  namespace physics_test {
    // What a caller has on disk: the bytes of each place, one block after another.
    struct place_store {
      struct entry {
        place_id place;
        uint8   *data;
        usize    size;
        bool     used, lent; // lent: the grid has its bytes
      };
      mem::growing_arena memory;
      entry              items[4000];
      uint32             count;

      place_store() : memory( 1 << 20, 1 << 20, 1 << 28 ), count( 0 ) {}
      entry *find( place_id p ) {
        for( uint32 i = 0; i < count; ++i ) {
          if( items[i].used && items[i].place == p ) {
            return &items[i];
          }
        }
        return nullptr;
      }
      void add( const stored_place &s ) {
        entry      *e    = find( s.place );
        const usize had  = e != nullptr ? e->size : 0;
        uint8      *data = memory.push_array<uint8>( had + s.bytes.count );
        if( had > 0 ) {
          std::memcpy( data, e->data, had );
        }
        std::memcpy( data + had, s.bytes.data, s.bytes.count );
        if( e == nullptr ) {
          REQUIRE( count < 4000 );
          e = &items[count++];
        }
        CHECK( ( had == 0 || !e->lent ) );
        *e = entry{ s.place, data, had + s.bytes.count, true, false };
      }
    };

    // A scene with a grid round a focus, whose places take some steps to read.
    struct grid_scene : storing_scene {
      place_store        store;
      mem::growing_arena grid_memory, out;
      cell_grid          g;
      split_mix::Rng64   rng;
      place_id           reading[4000];
      uint32             reading_count, most_handled, dropped, bad;
      uint32             shifts;
      uint32             late; // most steps that a place takes to read
      grid_work          last;

      grid_scene( uint32 bodies, uint32 solver, const grid_options &options )
      : storing_scene( bodies, solver ), grid_memory( 1 << 20, 1 << 20, 1 << 28 ),
        out( 1 << 20, 1 << 20, 1 << 28 ), g( make_grid( options, grid_memory ) ), rng( 5 ),
        reading_count( 0 ), most_handled( 0 ), dropped( 0 ), bad( 0 ), shifts( 0 ), late( 5 ) {}

      uint32 bodies_in() const { return w.body_count - w.free_body_count; }

      static uint32 bodies_of( col::slice<const uint8> bytes ) {
        ph::stored_header h;
        mem::byte_stream  s = mem::read_stream( bytes.data, bytes.count );
        ph::pass_header( s, h );
        return h.bodies;
      }

      // One step with the focus relative to the middle cell, which it stays.
      void step_at( vec3 &focus ) {
        move_to( focus );
        focus += last.shift;
        run( 1 );
      }
      void move( const vec3 &focus ) { move_to( focus - middle() ); }
      void move_to( const vec3 &focus ) {
        out.reset();
        const uint32    before = bodies_in();
        const grid_cell was    = g.middle;
        last                   = move_grid( w, g, focus, hulls(), o.contacts, out, scratch );
        shifts += was.at[0] != g.middle.at[0] || was.at[2] != g.middle.at[2] ? 1 : 0;
        uint32 handled = bodies_in() > before ? bodies_in() - before : before - bodies_in();
        for( usize i = 0; i < last.stored.count; ++i ) {
          store.add( last.stored.data[i] );
          handled += bodies_of( last.stored.data[i].bytes );
        }
        most_handled = handled > most_handled ? handled : most_handled;
        for( usize i = 0; i < last.done.count; ++i ) {
          const done_place    d = last.done.data[i];
          place_store::entry *e = store.find( d.place );
          dropped += d.result == place_dropped ? 1 : 0;
          bad += d.result == place_damaged || d.result == place_unnamed_hull ? 1 : 0;
          if( e != nullptr ) {
            e->lent = false;
            e->used = d.result != place_came;
          }
        }
        for( usize i = 0; i < last.wanted.count; ++i ) {
          REQUIRE( reading_count < 4000 );
          reading[reading_count++] = last.wanted.data[i];
        }
        uint32 still = 0;
        for( uint32 i = 0; i < reading_count; ++i ) {
          const place_id p = reading[i];
          if( late > 0 && rng.next() % late != 0 ) {
            reading[still++] = p;
            continue;
          }
          place_store::entry     *e = store.find( p );
          col::slice<const uint8> data{ nullptr, 0 };
          if( e != nullptr ) {
            data = col::slice<const uint8>{ e->data, e->size };
          }
          const bool taken = give_place( g, p, data );
          if( e != nullptr ) {
            e->lent = taken || e->lent;
          }
        }
        reading_count = still;
      }

      // Where the middle cell is in the world as it was built.
      vec3 middle() const {
        return vec3( fp64( g.middle.at[0] ), fp64( g.middle.at[1] ), fp64( g.middle.at[2] ) ) *
               g.options.side;
      }

      // Everything that is stored, into another world where cell 0 is at 0.
      void load_all( storing_scene &to ) {
        to.names[0].core = names[0].core;
        for( uint32 i = 0; i < store.count; ++i ) {
          const place_store::entry &e = store.items[i];
          for( usize at = 0; e.used && at < e.size; ) {
            const col::slice<const uint8> b = ph::block_at( { e.data, e.size }, at );
            REQUIRE( b.count > 0 );
            body_load l = start_load( b, to.hulls(), to.bytes );
            REQUIRE( l.status == storing_ok );
            const int64 *c = l.origin.cell;
            l.origin.at =
              vec3( fp64( c[0] ), fp64( c[1] ), fp64( c[2] ) ) * ( 0.5 * g.options.side );
            load_some( to.w, l, l.bodies, to.o.contacts, to.scratch );
            at += b.count;
          }
        }
      }

      void settle( const vec3 &focus ) {
        uint32 n = 0;
        do {
          move( focus );
          run( 1 );
        } while( !last.settled && ++n < 5000 );
        CHECK( last.settled );
      }

      // How often each lasting id from 1 on is in the world or in the store.
      void count_ids( uint32 *times, uint32 ids, uint32 room ) {
        for( uint32 i = 0; i <= ids; ++i ) {
          times[i] = 0;
        }
        for( uint32 i = 0; i < w.body_count; ++i ) {
          if( w.bodies[i].used ) {
            ++times[w.bodies[i].lasting_id];
          }
        }
        storing_scene all( room, 0 );
        load_all( all );
        for( uint32 i = 0; i < all.w.body_count; ++i ) {
          ++times[all.w.bodies[i].lasting_id];
        }
      }
      uint32 wrong_ids( uint32 ids, uint32 room ) {
        uint32 times[2000], wrong = 0;
        count_ids( times, ids, room );
        for( uint32 i = 1; i <= ids; ++i ) {
          wrong += times[i] != 1 ? 1 : 0;
        }
        return wrong + times[0];
      }

      // Ground in tiles that cross the cells' borders, with a pile on each, a chain across some
      // borders, and one body under it all.
      uint32 build_land( int32 tiles ) {
        split_mix::Rng64 r( 8 );
        for( int32 x = -tiles; x <= tiles; ++x ) {
          for( int32 z = -tiles; z <= tiles; ++z ) {
            const vec3 at( x * 7.0, 0, z * 7.0 );
            add(
              geo::make_box( at - vec3( 0, 0.5, 0 ), quat::identity(), vec3( 3.5, 0.5, 3.5 ) ), 0
            );
            for( uint32 h = 0; h < 3; ++h ) {
              const vec3 p = at + vec3( r.drand( -0.05, 0.05 ), 0.5 + h, r.drand( -0.05, 0.05 ) );
              add( geo::make_box( p, quat::identity(), vec3( 0.5 ) ), 1000 );
            }
            add( stone( at + vec3( 2.5, 0.5, 2 ) ), 800 );
            if( ( x + z ) % 2 == 0 ) {
              const vec3 p = at + vec3( -2.5, 0.25, -2.2 );
              body_id    l = id_of_body( w, w.body_count );
              add( geo::make_box( p, quat::identity(), vec3( 0.6, 0.25, 0.25 ) ), 1000 );
              body_id m = body_id{ w.body_count, 1 };
              add(
                geo::make_box( p + vec3( 1.3, 0, 0 ), quat::identity(), vec3( 0.6, 0.25, 0.25 ) ),
                1000
              );
              l = id_of_body( w, m.slot - 1 );
              add_ball( w, l, m, p + vec3( 0.65, 0, 0 ) );
            }
          }
        }
        add( geo::make_box( vec3( 0, -4, 0 ), quat::identity(), vec3( 99, 1, 99 ) ), 0 );
        for( uint32 i = 0; i < w.body_count; ++i ) {
          w.bodies[i].lasting_id = i + 1;
        }
        return w.body_count;
      }
    };

    // A focus that wanders far and back over a land that sleeps: at any time all bodies are there
    // once, none moves while the grid does, and what is under them holds.
    inline void focus_wanders( uint32 k, int32 tiles, uint32 steps ) {
      const fp64 far_out = 6 * tiles;
      {
        CAPTURE( k );
        grid_options options;
        options.side            = k == 0 ? 9 : k == 1 ? 6 : k == 2 ? 4.5 : 6;
        options.around          = k == 0 ? 1 : k == 1 ? 2 : k == 2 ? 3 : 1;
        options.cubes           = k == 3;
        options.bodies_per_step = 20;
        grid_scene   s( 900, k % 2, options );
        const uint32 ids = s.build_land( tiles );
        for( uint32 i = 0; i < 700 && s.w.active.count > 0; ++i ) {
          s.run( 1 );
        }
        vec3 at[900];
        for( uint32 i = 0; i < ids; ++i ) {
          at[i] = s.w.bodies[i].position;
          REQUIRE( ( s.w.bodies[i].asleep || is_static( s.w.bodies[i] ) ) );
        }
        const uint32 joints = joints_in( s.w );
        s.settle( vec3( 0, 1, 0 ) );
        CHECK( s.bodies_in() < ids * 3 / 4 );
        CHECK( s.last.to_edge > options.around * options.side );
        vec3   focus( 0, 1, 0 ), way( 0.4, 0, 0.1 );
        uint32 wrong = 0, faults = 0, empty = 0;
        for( uint32 i = 0; i < steps; ++i ) {
          if( i % 60 == 0 ) {
            const vec3 to( s.rng.drand( -far_out, far_out ), 1, s.rng.drand( -far_out, far_out ) );
            way = ( to - focus ) / 60.0;
          }
          focus += way;
          if( i == steps / 2 ) {            // and at once
            const fp64 there = 5.6 * tiles; // on the other side
            focus = vec3( focus.x > 0 ? -there : there, 1, focus.z > 0 ? -there : there );
            way   = vec3( 0, 0, 0 );
          }
          s.move( focus );
          s.run( 1 );
          empty += s.last.to_edge < 0 ? 1 : 0;
          faults += i % 50 == 0 ? faults_of_resting( s.w ) + faults_of_trees( s.w ) : 0;
          if( i % ( steps / 4 ) == steps / 4 - 1 ) {
            s.settle( focus );
            CHECK( s.last.to_edge >= ( options.around - options.past ) * options.side - 1e-9 );
            wrong += s.wrong_ids( ids, 900 );
          }
        }
        CHECK( wrong == 0 );
        CHECK( faults == 0 );
        CHECK( s.bad == 0 );
        CHECK( s.dropped > 0 );
        CHECK( s.shifts > steps / 35 );
        CHECK( empty > 0 );
        CHECK( s.most_handled <= 22 ); // 20, and a pair that is joined
        s.g.closing = true;
        s.settle( focus );
        CHECK( s.bodies_in() == 0 );
        CHECK( joints_in( s.w ) == 0 );
        CHECK( s.wrong_ids( ids, 900 ) == 0 );
        // all of it at once, in a world of its own
        storing_scene all( 900, k % 2 );
        s.load_all( all );
        CHECK( joints_in( all.w ) == joints );
        uint32 moved = 0;
        for( uint32 i = 0; i < all.w.body_count; ++i ) {
          const body &b = all.w.bodies[i];
          moved += len( b.position - at[b.lasting_id - 1] ) < 1e-13 ? 0 : 1;
        }
        CHECK( moved == 0 );
      }
    }
    TEST_CASE( "physics_grid_wanders" ) {
      focus_wanders( 2, 3, 160 );
      focus_wanders( 3, 3, 160 );
    }

    // Balls that roll about while the focus wanders: none is lost, falls through the ground or
    // goes faster than it did.
    inline void balls_roll_about( uint32 k, int32 tiles, uint32 balls, uint32 steps ) {
      const fp64 wide = 5 * tiles, circle = 2.8 * tiles;
      {
        CAPTURE( k );
        grid_options options;
        options.side            = 6;
        options.around          = 1 + k;
        options.bodies_per_step = 30;
        grid_scene s( 900, k, options );
        uint32     ids    = s.build_land( tiles );
        s.o.sleep.enabled = false;
        for( uint32 i = 0; i < balls; ++i ) {
          const vec3 at( s.rng.drand( -wide, wide ), 0.31, s.rng.drand( -wide, wide ) );
          body      &b = s.add( geo::make_sphere( at + vec3( 0, 3.5, 0 ), 0.3 ), 500 );
          b.velocity   = vec3( s.rng.drand( -4, 4 ), 0, s.rng.drand( -4, 4 ) );
          b.lasting_id = ++ids;
        }
        fp64   fastest = 0, lowest = 1;
        uint32 frozen = 0;
        for( uint32 i = 0; i < steps; ++i ) {
          const fp64 a = i * 0.02;
          s.move( vec3( circle * std::cos( a ), 1, circle * std::sin( a ) ) );
          s.run( 1 );
          frozen += s.w.frozen.count;
          for( uint32 j = 0; j < s.w.body_count; ++j ) {
            const body &b = s.w.bodies[j];
            if( b.used && b.inverse_mass != 0 ) {
              fastest = std::fmax( fastest, len( b.velocity ) );
              lowest  = std::fmin( lowest, b.position.y );
            }
          }
        }
        s.settle( vec3( 0, 1, 0 ) );
        CHECK( s.wrong_ids( ids, 900 ) == 0 );
        CHECK( fastest < 12 );
        CHECK( lowest > 0.1 );
        CHECK( frozen > 0 );
      }
    }
    TEST_CASE( "physics_grid_moving" ) {
      balls_roll_about( 0, 3, 20, 100 );
      balls_roll_about( 1, 3, 20, 100 );
    }

    // What goes wrong is reported, and the grid goes on: damaged bytes, a hull without a name, a
    // body whose position is no number, and a world without room.
    TEST_CASE( "physics_grid_reports" ) {
      grid_options options;
      options.side = 6;
      grid_scene   s( 900, 0, options );
      const uint32 ids = s.build_land( 4 );
      s.late           = 0;
      s.settle( vec3( 0, 1, 0 ) );

      for( uint32 i = 0; i < s.store.count; ++i ) {
        s.store.items[i].data[s.store.items[i].size / 2] ^= 1;
      }
      const uint32 bodies = s.bodies_in();
      s.settle( vec3( 20, 1, 0 ) );
      CHECK( s.bad > 5 );
      CHECK( s.bodies_in() < bodies );
      for( uint32 i = 0; i < s.store.count; ++i ) {
        s.store.items[i].data[s.store.items[i].size / 2] ^= 1;
      }

      grid_scene   t( 900, 0, options );
      const uint64 name = t.build_land( 3 );
      CHECK( name < ids );
      const fp64 none                     = std::nan( "" );
      t.w.bodies[5].position              = vec3( none, 1, 1 );
      t.g.closing                         = true;
      const geo::named_hull         other = { 78, t.names[0].core };
      const col::slice<const uint8> no{ nullptr, 0 };
      CHECK( !give_place( t.g, place_everywhere, no ) );
      uint32 unstored = 0;
      for( uint32 i = 0; i < 200; ++i ) {
        t.move( vec3( 0, 1, 0 ) );
        unstored += t.last.unstored.generation != 0 ? 1 : 0;
      }
      CHECK( t.last.settled );
      CHECK( unstored == 1 );
      CHECK( t.bodies_in() == 2 ); // and the one it is joined to
      remove_body( t.w, id_of_body( t.w, 5 ) );
      remove_body( t.w, id_of_body( t.w, 6 ) );

      // the table calls the rock something else now
      t.g.closing = false;
      t.names[0]  = other;
      t.settle( vec3( 0, 1, 0 ) );
      CHECK( t.bad > 0 );
      CHECK( t.bodies_in() > 20 );

      // too little room waits, and goes on elsewhere or once there is some
      storing_scene fill( 900, 0 );
      grid_scene    u( 30, 0, options );
      u.names[0].core = t.names[0].core;
      u.names[0].name = 77;
      u.late          = 0;
      for( uint32 i = 0; i < s.store.count; ++i ) {
        if( s.store.items[i].used ) {
          u.store.add(
            { s.store.items[i].place, { s.store.items[i].data, s.store.items[i].size } }
          );
        }
      }
      for( uint32 i = 0; i < 30; ++i ) {
        u.move( vec3( 0, 1, -16 ) );
      }
      CHECK( u.last.full );
      CHECK( !u.last.settled );
      CHECK( u.bodies_in() <= 30 );
      // the place that waits comes once those that took the room are gone
      for( uint32 i = 0; i < u.w.body_count; ++i ) {
        if( u.w.bodies[i].used ) {
          remove_body( u.w, id_of_body( u.w, i ) );
        }
      }
      CHECK( u.bodies_in() == 0 );
      u.move( vec3( 0, 1, -16 ) );
      CHECK( u.bodies_in() > 0 );
      CHECK( u.bodies_in() <= 30 );
      for( uint32 i = 0; i < 60; ++i ) {
        u.move( vec3( 500, 1, 0 ) );
      }
      CHECK( !u.last.full );
      CHECK( u.last.settled );
      CHECK( u.bodies_in() == 0 );
    }

    // Moving the origin leaves everything as it was, seen from the bodies: the trees and pairs are
    // right, what sleeps sleeps on, and moving there and back gives the same steps.
    // How many contacts slept.
    inline uint32 origin_moves( uint32 k, uint32 heap, uint32 steps ) {
      uint32 held = 0;
      {
        CAPTURE( k );
        storing_scene s( 80, k % 2 ), t( 80, k % 2 );
        s.build( k, heap );
        t.build( k, heap );
        s.run( steps );
        t.run( steps );
        const uint32 active = s.w.active.count;
        const vec3   by( 96, -32, 1024 );
        move_origin( s.w, by );
        CHECK( s.w.active.count == active );
        CHECK( find_unreported( s.w ) == no_body );
        CHECK( faults_of_trees( s.w ) == 0 );
        CHECK( pairs_that_differ( s.w, 0.02, 1.0 / 60, s.scratch ) == 0 );
        // the sleepers' contacts have moved along
        fp64 off = 0;
        for( uint32 i = 0; i < t.w.resting.count; ++i ) {
          const resting_contact &a = s.w.resting.items[i], &b = t.w.resting.items[i];
          REQUIRE( a.held == b.held );
          held += b.held ? 1 : 0;
          for( uint32 n = 0; b.held && n < b.contact.key.count; ++n ) {
            const geo::manifold_point &p = a.contact.m.points[n], &q = b.contact.m.points[n];
            off = std::fmax( off, len( p.point_a - by - q.point_a ) );
            off = std::fmax( off, len( p.point_b - by - q.point_b ) );
          }
        }
        CHECK( off < 1e-12 );
        fp64 apart = 0;
        s.run( 1 );
        t.run( 1 );
        for( uint32 i = 0; i < s.w.body_count; ++i ) {
          const body &a = s.w.bodies[i], &b = t.w.bodies[i];
          apart = std::fmax( apart, len( a.position - by - b.position ) );
          CHECK( a.asleep == b.asleep );
        }
        // what falls differs as much after any change of its last bits
        CHECK( apart < ( active > 0 ? 0.01 : 1e-12 ) );
        CHECK( faults_of_resting( s.w ) == 0 );
      }
      return held;
    }
    TEST_CASE( "physics_move_origin" ) {
      origin_moves( 1, 16, 20 );
      CHECK( origin_moves( 2, 16, 200 ) > 10 );
    }

    // What is joined stays for as long as some of it reaches a cell that is loaded, whichever of it
    // came first; what is as far out alone leaves.
    TEST_CASE( "physics_grid_joined" ) {
      grid_options options;
      options.side   = 6;
      options.around = 1; // loaded to 9 m out
      for( uint32 k = 0; k < 2; ++k ) {
        CAPTURE( k );
        grid_scene s( 20, 0, options );
        const fp64 outer = 10.5, inner = 8.7;
        const vec3 at[3] =
          { vec3( k == 0 ? outer : inner, 1, 0 ), vec3( k == 0 ? inner : outer, 1, 0 ),
            vec3( outer, 1, 3 ) };
        body_id ids[3];
        for( uint32 i = 0; i < 3; ++i ) {
          ids[i] = add_body( s.w, geo::make_sphere( at[i], 0.2 ), 1000, s.scratch );
          s.w.bodies[ids[i].slot].lasting_id = i + 1;
        }
        add_ball( s.w, ids[0], ids[1], vec3( 9.6, 1, 0 ) );
        s.w.gravity = vec3( 0, 0, 0 );
        s.settle( vec3( 0, 1, 0 ) );
        CHECK( find_body( s.w, ids[0] ) != nullptr );
        CHECK( find_body( s.w, ids[1] ) != nullptr );
        CHECK( find_body( s.w, ids[2] ) == nullptr );
        CHECK( joints_in( s.w ) == 1 );
      }
    }

    // A world a million million cells out does the same to the bit as one at 0.
    TEST_CASE( "physics_grid_far_out" ) {
      grid_options options;
      options.side            = 6;
      options.bodies_per_step = 30;
      grid_scene  a( 900, 0, options );
      const int64 out = int64( 1000000000000 ) * 7; // of 7 places, so they are kept in one order
      options.start   = grid_cell{ { out, 0, -out } };
      grid_scene b( 900, 0, options );
      a.build_land( 4 );
      b.build_land( 4 );
      uint32 apart = 0;
      vec3   focus( 0, 1, 0 ), other = focus;
      for( uint32 i = 0; i < 180; ++i ) {
        const vec3 way( 0.1 * std::cos( i * 0.02 ), 0, 0.1 );
        focus += way;
        other += way;
        grid_scene *scenes[2] = { &a, &b };
        vec3       *at[2]     = { &focus, &other };
        for( uint32 n = 0; n < 2; ++n ) {
          scenes[n]->step_at( *at[n] );
        }
        apart += focus == other && a.w.body_count == b.w.body_count ? 0 : 1;
      }
      for( uint32 i = 0; i < a.w.body_count; ++i ) {
        const body &p = a.w.bodies[i], &q = b.w.bodies[i];
        apart += p.used == q.used &&
                     ( !p.used || ( p.position == q.position && p.lasting_id == q.lasting_id ) ) ?
                   0 :
                   1;
      }
      CHECK( apart == 0 );
      CHECK( a.shifts >= 2 );
      CHECK( b.g.middle.at[0] - a.g.middle.at[0] == out );
      CHECK( b.g.middle.at[2] - a.g.middle.at[2] == -out );
      CHECK( a.store.count > 20 );
    }

    // A grid of squares that starts at a cell off 0 along the axis it doesn't have, as one made
    // with the middle of a saved game: what leaves comes back when the focus does, as
    // a body leaves under the place that is asked for later.
    TEST_CASE( "physics_grid_start_off_the_missing_axis" ) {
      grid_options options;
      options.side  = 6;
      options.start = grid_cell{ { 0, 5, 0 } };
      grid_scene s( 20, 0, options );
      s.late      = 0;
      s.w.gravity = vec3( 0, 0, 0 );
      const vec3 at( 30, 1, 0 ), home( 0, 1, 0 ), up( 0, 5 * options.side, 0 ); // move takes it off
      s.add( geo::make_sphere( at, 0.2 ), 1000 ).lasting_id = 1;
      s.settle( home + up );
      REQUIRE( s.bodies_in() == 0 );
      REQUIRE( s.store.count == 1 );
      // the place that it was stored under is one that is asked for there
      const place_id stored = s.store.items[0].place;
      s.move( at + up );
      uint32 asked = 0;
      for( usize i = 0; i < s.last.wanted.count; ++i ) {
        asked += s.last.wanted.data[i] == stored ? 1 : 0;
      }
      CAPTURE( stored.x, stored.y, stored.z );
      CHECK( asked == 1 );
      s.settle( at + up );
      CHECK( s.bodies_in() == 1 );
      CHECK( s.lasting( 1 ) != nullptr );
    }
  } // namespace physics_test
} // namespace styx
