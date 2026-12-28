// Bodies that leave the world and come back: piles that sleep, without their contacts, and bodies
// that move, at full speed. What does it do to them? See the README.
//
//   streaming [sleeping [part of a pile's name] | moving]
#include "../scenes/scenes.h"
#include <cstdio>
#include <cstring>
#include <thread>

using namespace styx;
using physics::body;
using physics::body_id;
using physics::joint;
using scenes::stage;

constexpr uint32 most_bodies = 400, most_joints = 400, seeds = 6;
constexpr fp64   dt = 1.0 / 60;

// ---- What is put to sleep ----

inline void stacks( stage &s ) {
  s.ground();
  for( uint32 i = 0; i < 9; ++i ) {
    for( uint32 k = 0; k < 10; ++k ) {
      const vec3 off( s.rng.drand( -0.1, 0.1 ), 0.5 + k, s.rng.drand( -0.1, 0.1 ) );
      s.box( vec3( i % 3 * 4.0, 0, i / 3 * 4.0 ) + off, vec3( 0.5, 0.5, 0.5 ), 1000 );
    }
  }
}

inline void pyramid( stage &s ) {
  s.ground();
  for( uint32 row = 0; row < 12; ++row ) {
    for( uint32 i = 0; i < 12 - row; ++i ) {
      const fp64 x = i * 1.1 + row * 0.55 + s.rng.drand( -0.02, 0.02 );
      s.box( vec3( x, 0.5 + row, 0 ), vec3( 0.5, 0.5, 0.5 ), 1000 );
    }
  }
}

inline void house( stage &s ) {
  s.ground();
  for( uint32 course = 0; course < 10; ++course ) {
    scenes::bricks( s, 0.25 + 0.5 * course, course, true );
  }
}

inline void heap( stage &s ) {
  s.ground();
  for( uint32 i = 0; i < 200; ++i ) {
    const fp64 wide = 0.3;
    const vec3 p(
      0.9 * ( i % 3 ) + s.rng.drand( -wide, wide ), 1 + 0.9 * ( i / 9 ),
      0.9 * ( i / 3 % 3 ) + s.rng.drand( -wide, wide )
    );
    if( i % 3 == 0 ) {
      s.box( p, vec3( 0.25, 0.3, 0.2 ), 800 );
    } else if( i % 3 == 1 ) {
      s.box( p, vec3( 0.32, 0.12, 0.32 ), 800 );
    } else {
      s.add( geometric::make_hull( p, quat::identity(), s.rock[i % 12] ), 800 );
    }
  }
}

// Boards that lean on a wall and on each other: only friction holds them.
inline void leaning( stage &s ) {
  s.ground();
  s.box( vec3( -0.25, 1.5, 0 ), vec3( 0.25, 1.5, 12 ), 0 );
  for( uint32 i = 0; i < 20; ++i ) {
    const fp64 tilt = s.rng.drand( 0.15, 0.4 ), half = 1;
    const quat q = quat::rotation_z( tilt );
    const vec3 up( -std::sin( tilt ), std::cos( tilt ), 0 );
    const vec3 foot( 2 * half * std::sin( tilt ) + 0.07 + 0.12 * ( i % 2 ), 0.03, i / 2 * 1.2 - 6 );
    s.box( foot + up * half, q, vec3( 0.05, half, 0.4 ), 600 );
  }
}

inline void figures( stage &s ) {
  s.ground();
  for( uint32 i = 0; i < 16; ++i ) {
    const vec3 p( 0.8 * ( i % 2 ), 1.2 + 1.2 * ( i / 4 ), 0.9 * ( i / 2 % 2 ) );
    const vec3 v( s.rng.drand( -1, 1 ), 0, s.rng.drand( -1, 1 ) );
    scenes::figure( s, p, v, i + 1, 0 );
  }
}

struct pile {
  const char *name;
  void ( *build )( stage & );
};
const pile piles[] = { { "stacks of 10", stacks },    { "pyramid of 12 rows", pyramid },
                       { "brick house", house },      { "heap", heap },
                       { "leaning boards", leaning }, { "figures in a heap", figures } };

// ---- A world of its own ----

struct arenas {
  mem::growing_arena memory, scratch, a, b, resting, c, d, e, cells, swapped;
  arenas()
  : memory( 1 << 20, 1 << 20, usize( 1 ) << 32 ), scratch( 1 << 20, 1 << 20, usize( 1 ) << 32 ),
    a( 1 << 20, 1 << 20, usize( 1 ) << 30 ), b( 1 << 20, 1 << 20, usize( 1 ) << 30 ),
    resting( 1 << 20, 1 << 20, usize( 1 ) << 30 ), c( 1 << 20, 1 << 20, usize( 1 ) << 30 ),
    d( 1 << 20, 1 << 20, usize( 1 ) << 30 ), e( 1 << 20, 1 << 20, usize( 1 ) << 30 ),
    cells( 1 << 20, 1 << 20, usize( 1 ) << 30 ), swapped( 1 << 20, 1 << 20, usize( 1 ) << 30 ) {}
};

struct run {
  arenas                room;
  stage                 s;
  physics::avbd_state   avbd;
  physics::step_options o;

  run( void ( *build )( stage & ), uint32 seed, bool with_avbd )
  : s( room.memory, room.scratch, room.a, room.b, room.resting, room.cells, room.swapped ),
    avbd( physics::make_avbd_state( s.w, room.memory, room.c, room.d, room.e ) ) {
    s.rng    = split_mix::Rng64( 1000 + seed );
    o.solver = with_avbd ? physics::solver_avbd : physics::solver_soft;
    build( s );
  }
  void step() { physics::step( s.w, &avbd, dt, o, s.scratch ); }
};

inline bool moves( const body &b ) { return b.used && b.awake_inverse_mass > 0; }

inline uint32 awake_in( const physics::world &w ) {
  uint32 n = 0;
  for( uint32 i = 0; i < w.body_count; ++i ) {
    n += moves( w.bodies[i] ) && !w.bodies[i].asleep ? 1 : 0;
  }
  return n;
}

// ---- Out and in again ----

enum way : uint32 {
  way_kept,      // it never left
  way_bare,      // back without contacts, in the same slots
  way_reordered, // the same, in other slots
  way_searched,  // back without contacts, which are found when it comes
  way_impulses,  // the same, and what they gave is stored
  way_forgotten, // it never left, but AVBD's own memory is lost
  way_count
};
const char *const way_names[] = { "never left",
                                  "no contacts",
                                  "no contacts, other slots",
                                  "contacts found on arrival",
                                  "and impulses stored",
                                  "AVBD's memory lost" };

// Takes all that moves out of the world and puts it back as it was. `now` gets each one's slot.
inline void out_and_in( run &r, way how, uint32 *now ) {
  stage                      &s = r.s;
  physics::world             &w = s.w;
  static thread_local body    old[most_bodies];
  static thread_local joint   held[most_joints];
  static thread_local body_id ids[most_bodies];
  const uint32                bodies = w.body_count, joints = w.joint_count;
  uint32                      count = 0;
  for( uint32 i = 0; i < bodies; ++i ) {
    old[i] = w.bodies[i];
    now[i] = i;
    if( moves( w.bodies[i] ) ) {
      ids[count++] = physics::id_of_body( w, i );
    }
  }
  if( how == way_forgotten ) {
    for( uint32 i = 0; i < bodies; ++i ) {
      r.avbd.bodies[i].generation = 0;
    }
    for( uint32 i = 0; i < joints; ++i ) {
      r.avbd.joints[i].generation = 0;
    }
    for( uint32 i = 0; i < r.avbd.resting.count; ++i ) {
      r.avbd.resting.items[i].search = 0;
    }
    r.avbd.search = 0;
  }
  if( how == way_kept || how == way_forgotten ) {
    return;
  }
  static thread_local physics::contact_pair touched[4 * most_bodies];
  uint32                                    touched_count = 0;
  for( uint32 i = 0; i < w.resting.count; ++i ) {
    if( w.resting.items[i].held && touched_count < 4 * most_bodies ) {
      touched[touched_count++] = w.resting.items[i].contact;
    }
  }
  for( uint32 i = 0; i < joints; ++i ) {
    held[i] = w.joints[i];
  }
  physics::remove_bodies( w, ids, count, s.scratch );
  for( uint32 k = 0; k < count; ++k ) { // the place freed last is taken first
    const uint32  i          = ids[how == way_reordered ? k : count - 1 - k].slot;
    const body   &b          = old[i];
    const body_id id         = physics::add_body( w, shape_of( b ), 1000, s.scratch );
    body         &to         = w.bodies[id.slot];
    const uint32  generation = to.generation;
    to                       = b;
    to.generation            = generation;
    to.asleep                = false;
    to.next_asleep           = physics::no_island;
    to.inverse_mass          = b.awake_inverse_mass;
    to.inverse_inertia_local = b.awake_inverse_inertia_local;
    to.inverse_inertia       = physics::helpers::world_inverse_inertia( to );
    to.slept_at              = 0;
    now[i]                   = id.slot;
  }
  for( uint32 i = 0; i < joints; ++i ) {
    joint j = held[i];
    if( !j.used ) {
      continue;
    }
    j.a                        = now[j.a];
    j.b                        = now[j.b];
    const physics::joint_id id = physics::add_ball(
      w, physics::id_of_body( w, j.a ), physics::id_of_body( w, j.b ), vec3( 0, 0, 0 )
    );
    j.generation      = id.generation;
    w.joints[id.slot] = j;
  }
  if( how == way_searched || how == way_impulses ) {
    const usize mark = s.scratch.pos();
    physics::update_boxes( w, s.scratch );
    physics::contact_options o;
    physics::find_contacts( w, physics::find_pairs( w, o.reach, 0, s.scratch ), o, 0, s.scratch );
    for( uint32 i = 0; i < w.contacts.count && how == way_impulses; ++i ) {
      const physics::contact_key &c = w.contacts.keys[i];
      for( uint32 k = 0; k < touched_count; ++k ) {
        const physics::contact_pair &t = touched[k];
        if( t.key.a == c.a && t.key.b == c.b && t.key.count == c.count ) {
          w.contacts.impulses[i] = t.impulse;
        }
      }
    }
    s.scratch.pop( s.scratch.pos() - mark );
  }
  for( uint32 k = 0; k < count; ++k ) {
    const body &b  = old[ids[k].slot];
    body       &to = w.bodies[now[ids[k].slot]];
    if( b.asleep ) {
      physics::helpers::sleep_body( to );
      to.next_asleep = b.next_asleep == physics::no_island ? b.next_asleep : now[b.next_asleep];
    }
  }
}

// ---- Piles that sleep ----

enum wakes : uint32 { wake_all, wake_one, wake_hit, wake_support, wakes_count };
const char *const wake_names[] = { "all woken", "one woken", "hit by a ball", "one taken away" };

struct outcome {
  fp64   most, mean; // m, how far the bodies are from where they slept, after 4 s
  fp64   speed;      // m/s, the highest of any
  fp64   slept;      // s, until all slept again, or 4
  uint32 moved;      // bodies more than 5 cm away
  uint32 count, awake;
};

inline outcome wake_a_pile( const pile &p, uint32 seed, bool avbd, way how, wakes what ) {
  run                       *r = new run( p.build, seed, avbd );
  stage                     &s = r->s;
  static thread_local uint32 now[most_bodies];
  static thread_local vec3   at[most_bodies];
  for( uint32 i = 0; i < 60 * 25 && ( i < 60 || awake_in( s.w ) > 0 ); ++i ) {
    r->step();
  }
  outcome      out{ 0, 0, 0, 4, 0, 0, awake_in( s.w ) };
  const uint32 bodies = s.w.body_count;
  vec3         middle( 0, 0, 0 );
  fp64         top = 0;
  vec3         above( 0, 0, 0 ); // the highest one's place
  for( uint32 i = 0; i < bodies; ++i ) {
    at[i] = s.w.bodies[i].position;
    if( moves( s.w.bodies[i] ) ) {
      middle += at[i];
      ++out.count;
    }
  }
  middle = middle / fp64( out.count );
  for( uint32 i = 0; i < bodies; ++i ) {
    const vec3 d = at[i] - middle;
    if( moves( s.w.bodies[i] ) && at[i].y + 0.01 * ( d.x + d.z ) > top ) {
      top   = at[i].y + 0.01 * ( d.x + d.z );
      above = at[i];
    }
  }
  uint32 lowest = 0; // of those near the middle, what most else stands on
  fp64   best   = 1e9;
  for( uint32 i = 0; i < bodies; ++i ) {
    const vec3 d = at[i] - middle;
    const fp64 v = 4 * at[i].y + std::sqrt( d.x * d.x + d.z * d.z );
    if( moves( s.w.bodies[i] ) && v < best ) {
      best   = v;
      lowest = i;
    }
  }
  out_and_in( *r, how, now );
  r->step();
  r->step(); // the world goes on a little before anything happens
  uint32 gone = physics::no_body;
  switch( what ) {
    case wake_all: {
      for( uint32 i = 0; i < bodies; ++i ) {
        if( moves( s.w.bodies[now[i]] ) ) {
          physics::wake( s.w, physics::id_of_body( s.w, now[i] ) );
        }
      }
    } break;
    case wake_one: {
      physics::wake( s.w, physics::id_of_body( s.w, now[lowest] ) );
    } break;
    case wake_hit: {
      const vec3    p0      = above + vec3( 0, 2, 0 );
      const body_id ball    = s.add( geometric::make_sphere( p0, 0.25 ), 1000 );
      s.at( ball ).velocity = vec3( 0, -5, 0 );
    } break;
    default: {
      gone = lowest;
      physics::remove_body( s.w, physics::id_of_body( s.w, now[lowest] ) );
    } break;
  }
  for( uint32 k = 0; k < 240; ++k ) {
    r->step();
    for( uint32 i = 0; i < bodies; ++i ) {
      if( i != gone && moves( s.w.bodies[now[i]] ) ) {
        out.speed = std::fmax( out.speed, len( s.w.bodies[now[i]].velocity ) );
      }
    }
    if( awake_in( s.w ) > 0 ) {
      out.slept = 4;
    } else if( out.slept == 4 ) {
      out.slept = ( k + 1 ) * dt;
    }
  }
  for( uint32 i = 0; i < bodies; ++i ) {
    if( i != gone && moves( s.w.bodies[now[i]] ) ) {
      const fp64 d = len( s.w.bodies[now[i]].position - at[i] );
      out.most     = std::fmax( out.most, d );
      out.mean += d / out.count;
      out.moved += d > 0.05 ? 1 : 0;
    }
  }
  delete r;
  return out;
}

constexpr uint32 job_count = 6 * seeds * 2 * way_count * wakes_count, threads = 16;

struct sleeping_job {
  uint32  p, seed, avbd, how, what;
  outcome out;
};

inline void sleeping( const char *only ) {
  static sleeping_job jobs[job_count];
  uint32              n = 0;
  for( uint32 i = 0; i < job_count; ++i ) {
    uint32 k     = i;
    jobs[i].seed = k % seeds, k /= seeds;
    jobs[i].how  = k % way_count, k /= way_count;
    jobs[i].avbd = k % 2, k /= 2;
    jobs[i].what = k % wakes_count, k /= wakes_count;
    jobs[i].p    = k;
    ++n;
  }
  std::thread t[threads];
  for( uint32 k = 0; k < threads; ++k ) {
    t[k] = std::thread(
      [only]( uint32 from ) {
        for( uint32 i = from; i < job_count; i += threads ) {
          sleeping_job &j = jobs[i * 37 % job_count];
          if( only != nullptr && std::strstr( piles[j.p].name, only ) == nullptr ) {
            continue;
          }
          j.out = wake_a_pile( piles[j.p], j.seed, j.avbd == 1, way( j.how ), wakes( j.what ) );
        }
      },
      k
    );
  }
  for( std::thread &one : t ) {
    one.join();
  }
  for( uint32 i = 0; i < n; i += seeds ) {
    const sleeping_job &j = jobs[i];
    if( j.out.count == 0 ) {
      continue;
    }
    if( j.how == 0 && j.avbd == 0 ) {
      printf( "\n%s, %s (%u bodies)\n", piles[j.p].name, wake_names[j.what], j.out.count );
    }
    outcome sum{ 0, 0, 0, 0, 0, 0, 0 };
    for( uint32 k = 0; k < seeds; ++k ) {
      const outcome &o = jobs[i + k].out;
      sum.most         = std::fmax( sum.most, o.most );
      sum.mean += o.mean / seeds;
      sum.speed = std::fmax( sum.speed, o.speed );
      sum.slept += o.slept / seeds;
      sum.moved += o.moved;
      sum.awake += o.awake;
    }
    printf(
      "  %-4s %-26s mean %8.3f mm  most %9.2f mm  fastest %6.3f m/s  slept %4.2f s  moved "
      "%5.1f%s\n",
      j.avbd ? "avbd" : "soft", way_names[j.how], 1000 * sum.mean, 1000 * sum.most, sum.speed,
      sum.slept, fp64( sum.moved ) / seeds, sum.awake > 0 ? "  (some never slept)" : ""
    );
  }
}

// ---- Bodies that move ----

inline void sliding( stage &s ) {
  s.ground();
  for( uint32 i = 0; i < 10; ++i ) {
    const body_id id    = s.box( vec3( 0, 0.5, 2.0 * i ), vec3( 0.5, 0.5, 0.5 ), 1000 );
    s.at( id ).velocity = vec3( 8, 0, 0 );
  }
}
inline void rolling( stage &s ) {
  s.ground();
  for( uint32 i = 0; i < 10; ++i ) {
    const body_id id    = s.add( geometric::make_sphere( vec3( 0, 0.5, 2.0 * i ), 0.5 ), 1000 );
    s.at( id ).velocity = vec3( 8, 0, 0 );
    s.at( id ).angular_velocity = vec3( 0, 0, -16 );
  }
}
inline void carried( stage &s ) { // stacks of 5 that slide together
  s.ground();
  for( uint32 i = 0; i < 30; ++i ) {
    const body_id id =
      s.box( vec3( 0, 0.25 + 0.5 * ( i % 5 ), i / 5 * 2.0 ), vec3( 0.5, 0.25, 0.5 ), 1000 );
    s.at( id ).velocity = vec3( 6, 0, 0 );
    s.at( id ).friction = i % 5 == 0 ? 0.1 : 0.6;
  }
}
const pile moving_things[] =
  { { "sliding boxes", sliding },
    { "rolling balls", rolling },
    { "sliding stacks", carried },
    { "a heap that falls", heap },
    { "figures that fall", figures } };

inline fp64 energy( const physics::world &w ) {
  fp64 e = 0;
  for( uint32 i = 0; i < w.body_count; ++i ) {
    const body &b = w.bodies[i];
    if( moves( b ) ) {
      const vec3 turn = rotate( b.angular_velocity, conj( b.rotation ) );
      e += 0.5 * dot( b.velocity, b.velocity ) / b.awake_inverse_mass;
      e += 0.5 * dot( turn, b.inertia_local * turn );
      e += 9.81 * b.position.y / b.awake_inverse_mass;
    }
  }
  return e;
}

// How far what was out for a moment is from what never left, and its energy.
inline void moving() {
  printf(
    "\n%-20s %-4s %12s %12s %12s %12s %12s\n", "moving", "", "at s", "apart mm", "apart, 1 s",
    "energy step", "gained most"
  );
  for( const pile &p : moving_things ) {
    for( uint32 avbd = 0; avbd < 2; ++avbd ) {
      for( uint32 when = 10; when <= 50; when += 20 ) {
        run          *a = new run( p.build, 1, avbd == 1 ), *b = new run( p.build, 1, avbd == 1 );
        static uint32 now[most_bodies];
        for( uint32 i = 0; i < when; ++i ) {
          a->step();
          b->step();
        }
        const uint32 bodies = b->s.w.body_count;
        const fp64   start  = energy( b->s.w );
        out_and_in( *b, way_bare, now );
        fp64 first = 0, last = 0, change = 0, gained = 0, before = start;
        for( uint32 k = 0; k < 60; ++k ) {
          a->step();
          b->step();
          const fp64 e = energy( b->s.w );
          gained       = std::fmax( gained, e - before );
          before       = e;
          if( k == 0 ) {
            change = e - energy( a->s.w );
          }
          for( uint32 i = 0; i < bodies && ( k == 0 || k == 59 ); ++i ) {
            const fp64 d = len( b->s.w.bodies[now[i]].position - a->s.w.bodies[i].position );
            ( k == 0 ? first : last ) = std::fmax( k == 0 ? first : last, d );
          }
        }
        printf(
          "%-20s %-4s %12.2f %12.4f %12.3f %11.4f%% %11.4f%%\n", p.name, avbd ? "avbd" : "soft",
          when * dt, 1000 * first, 1000 * last, 100 * change / start, 100 * gained / start
        );
        delete a;
        delete b;
      }
    }
  }
}

int main( int argc, char **argv ) {
  const char *what = argc > 1 ? argv[1] : "all";
  if( std::strcmp( what, "moving" ) != 0 ) {
    sleeping( argc > 2 ? argv[2] : nullptr ); // a part of a pile's name
  }
  if( std::strcmp( what, "sleeping" ) != 0 ) {
    moving();
  }
  return 0;
}
