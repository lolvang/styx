// Seams: a body sliding over ground made of several static bodies catches where two pieces meet.
// See README.md for what was tried and what it showed.
//
// A contact is found for two bodies at a time. As a box on piece 1 comes near piece 2, the nearest
// parts of those two are edges, and the normal between them is diagonal, though piece 1 hides the
// edge. The pass here looks at all contacts of one body together, after find_contacts and before
// the solver, and takes out those that another piece hides.
//
// Arguments: the scenes to run (slide, uneven, real, piles, hills, cost), all without any.
#include "../../src/styx.h"
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace styx;

struct SeamOptions {
  bool on       = false;
  bool moving   = false;  // moving bodies hide contacts too, not static ones only
  fp64 near_gap = 0.015;  // m: how far from the hiding piece a point may lie
  fp64 step     = 0.005;  // m: and how far above its surface; a higher step is real
  fp64 probe    = 0.01;   // m: how far along a direction the shapes are looked at
  fp64 same     = 0.9999; // cosine: normals closer than this (0.8 degrees) don't disagree
};

struct SeamCounts {
  uint64 contacts, asked, queries, dropped, turned;
};

// The distance from a point to a shape, 0 inside it, and the shape's nearest point, there the
// point.
struct Nearest {
  fp64 distance;
  vec3 at;
};
static Nearest nearest( const vec3 &p, const geometric::shape &s, SeamCounts &n ) {
  ++n.queries;
  const geometric::distance_res d = geometric::distance( geometric::make_point( p ), s );
  if( d.status == geometric::gjk_deep || d.distance <= 0 ) {
    return Nearest{ 0, p };
  }
  return Nearest{ d.distance, d.point_b };
}

// Whether the point is within `gap` of the shape's box along the world's axes.
static bool within_box( const vec3 &p, const geometric::axis_box &b, fp64 gap ) {
  return p.x >= b.lower.a[0] - gap && p.x <= b.upper.a[0] + gap && p.y >= b.lower.a[1] - gap &&
         p.y <= b.upper.a[1] + gap && p.z >= b.lower.a[2] - gap && p.z <= b.upper.a[2] + gap;
}

// Contact c seen from body m: the other body, the normal towards m, a point on the other's surface.
struct Side {
  uint32 other;
  vec3   normal;
};
static Side side_of( const physics::contact_pair &c, uint32 m ) {
  // the manifold's normal is from B to A
  return c.key.a == m ? Side{ c.key.b, c.m.normal } : Side{ c.key.a, -c.m.normal };
}

// Which points of body m's contact c with piece P are hidden by piece Q, which m touches in contact
// cq, as bits. A point is when
//  - it lies on Q's surface, or close enough to it;
//  - it pushes m in a direction in which Q, not P, is the nearest surface: a step along the normal
//    leads less far from Q than from P;
//  - and P doesn't rise above Q there, as a wall on a floor does.
static uint32 hidden_by(
  const physics::world &w, uint32 m, const physics::contact_pair &c,
  const physics::contact_pair &cq, const geometric::axis_box &box_q, const SeamOptions &o,
  SeamCounts &n
) {
  const Side sp = side_of( c, m ), sq = side_of( cq, m );
  const fp64 along = dot( sp.normal, sq.normal );
  if( along > o.same ) {
    return 0;
  }
  ++n.asked;
  vec3       up = sq.normal - sp.normal * along;
  const fp64 l  = len( up ); // the sine of the angle between the normals
  if( l < 1e-9 ) {
    return 0; // straight against each other: m is squeezed
  }
  up                            = up / l;
  const geometric::shape p      = physics::shape_of( w.bodies[sp.other] );
  const geometric::shape q      = physics::shape_of( w.bodies[sq.other] );
  uint32                 hidden = 0;
  // Q's surface, as the plane it touches m in
  const vec3 touch = cq.key.a == m ? cq.m.points[0].point_b : cq.m.points[0].point_a;
  for( uint32 k = 0; k < c.key.count; ++k ) {
    const vec3 at     = c.key.a == m ? c.m.points[k].point_b : c.m.points[k].point_a;
    const fp64 height = dot( at - touch, sq.normal );
    if( height > o.step || height < -o.near_gap || !within_box( at, box_q, o.near_gap ) ) {
      continue;
    }
    const Nearest on = nearest( at, q, n );
    if( on.distance > o.near_gap ) {
      continue;
    }
    // Both tests start on Q's surface, so that a piece slightly higher or lower, or a point down
    // P's side, doesn't matter. A step along a normal that Q has there leads as far from it as
    // the step is long; along one that leans over Q, less far.
    const vec3 base = on.at + sq.normal * dot( touch - on.at, sq.normal );
    if( nearest( base + sp.normal * o.probe, q, n ).distance > ( 1 - 5e-5 ) * o.probe ) {
      continue;
    }
    if( nearest( base + up * o.probe, p, n ).distance < 0.25 * l * o.probe ) {
      continue;
    }
    hidden |= 1u << k;
  }
  return hidden;
}

// Gives the contact another normal towards m, the points on m and their distances kept.
static void turn(
  const physics::world &w, physics::contact_pair &c, uint32 m, const vec3 &normal
) {
  const vec3 to_m        = normal / len( normal );
  c.m.normal             = c.key.a == m ? to_m : -to_m;
  const physics::body &a = w.bodies[c.key.a], &b = w.bodies[c.key.b];
  c.anchors.normal_b = rotate( c.m.normal, conj( b.rotation ) );
  for( uint32 k = 0; k < c.key.count; ++k ) {
    geometric::manifold_point &q = c.m.points[k];
    if( c.key.a == m ) {
      q.point_b            = q.point_a - to_m * q.distance;
      c.anchors.local_b[k] = rotate( q.point_b - b.position, conj( b.rotation ) );
    } else {
      q.point_a            = q.point_b - to_m * q.distance;
      c.anchors.local_a[k] = rotate( q.point_a - a.position, conj( a.rotation ) );
    }
  }
}

// Takes the hidden contacts out of w.contacts. All are marked before any is taken out, so that the
// order doesn't matter.
static void take_out_hidden(
  physics::world &w, const SeamOptions &o, mem::arena_ref scratch, SeamCounts &n
) {
  const usize  mark  = scratch.pos();
  const uint32 count = w.contacts.count;
  n.contacts += count;
  algo::edge *ends = scratch.push_array<algo::edge>( count );
  uint32     *by   = scratch.push_array<uint32>( count );
  for( uint32 i = 0; i < count; ++i ) {
    ends[i] = algo::edge{ w.contacts.keys[i].a, w.contacts.keys[i].b };
    by[i]   = ~0u;
  }
  const algo::key_groups by_body =
    algo::edges_by_node( col::slice<const algo::edge>{ ends, count }, w.body_count, scratch );
  // the pieces' boxes, each made when it is first asked for
  physics::helpers::search_boxes boxes = physics::helpers::no_boxes( w.body_count, scratch );
  for( uint32 i = 0; i < count; ++i ) {
    const physics::contact_pair c = physics::contact_at( w.contacts, i );
    for( uint32 s = 0; s < 2 && by[i] == ~0u; ++s ) {
      const uint32 m = s == 0 ? c.key.a : c.key.b, p = s == 0 ? c.key.b : c.key.a;
      if(
        physics::is_static( w.bodies[m] ) || ( !o.moving && !physics::is_static( w.bodies[p] ) )
      ) {
        continue;
      }
      uint32 hidden = 0; // several pieces may share the points between them
      for( uint32 e = by_body.first[m]; e < by_body.first[m + 1]; ++e ) {
        const uint32                h  = by_body.index[e];
        const physics::contact_pair cq = physics::contact_at( w.contacts, h );
        const uint32                q  = cq.key.a == m ? cq.key.b : cq.key.a;
        if( h == i || ( !o.moving && !physics::is_static( w.bodies[q] ) ) ) {
          continue;
        }
        const geometric::axis_box &box = physics::helpers::box_at( boxes, q, w.bodies[q], 0 );
        hidden |= hidden_by( w, m, c, cq, box, o, n );
        if( hidden == ( 1u << c.key.count ) - 1 ) {
          by[i] = h;
          break;
        }
      }
    }
  }
  // Two contacts that hide each other, as when a ball is right over a seam: the first is kept, with
  // the normal between theirs.
  for( uint32 i = 0; i < count; ++i ) {
    const uint32 h = by[i];
    if( h != ~0u && by[h] == i ) {
      physics::contact_pair       c = physics::contact_at( w.contacts, i );
      const physics::contact_pair d = physics::contact_at( w.contacts, h );
      const uint32                m = c.key.a == d.key.a || c.key.a == d.key.b ? c.key.a : c.key.b;
      turn( w, c, m, side_of( c, m ).normal + side_of( d, m ).normal );
      physics::helpers::copy_contact(
        physics::helpers::parts_at( w.contacts, i ), physics::helpers::parts_of( c )
      );
      by[i] = ~0u;
      ++n.turned;
    }
  }
  uint32 kept = 0;
  for( uint32 i = 0; i < count; ++i ) {
    if( by[i] != ~0u ) {
      ++n.dropped;
      continue;
    }
    if( kept != i ) {
      physics::helpers::copy_contact(
        physics::helpers::parts_at( w.contacts, kept ), physics::helpers::parts_at( w.contacts, i )
      );
    }
    ++kept;
  }
  w.contacts.count = kept;
  scratch.pop( scratch.pos() - mark );
}

struct Test {
  mem::growing_arena memory, scratch, contacts_a, contacts_b, resting, kept_a, kept_b, kept_resting;
  physics::world     w;
  physics::avbd_state   state;
  physics::step_options step;
  SeamOptions           seams;
  SeamCounts            n;
  bool                  avbd;

  Test( bool with_avbd, const SeamOptions &o )
  : memory( 1 << 20, 1 << 20, usize( 1 ) << 30 ), scratch( 1 << 20, 1 << 20, usize( 1 ) << 32 ),
    contacts_a( 1 << 20, 1 << 20, usize( 1 ) << 32 ),
    contacts_b( 1 << 20, 1 << 20, usize( 1 ) << 32 ), resting( 1 << 20, 1 << 20, usize( 1 ) << 32 ),
    kept_resting( 1 << 20, 1 << 20, usize( 1 ) << 32 ),
    kept_a( 1 << 20, 1 << 20, usize( 1 ) << 32 ), kept_b( 1 << 20, 1 << 20, usize( 1 ) << 32 ),
    w( physics::make_world( 4000, 1, memory, contacts_a, contacts_b, resting ) ),
    state( physics::make_avbd_state( w, memory, kept_a, kept_b, kept_resting ) ), seams( o ), n(),
    avbd( with_avbd ) {}

  physics::body_id add( const geometric::shape &s, fp64 density ) {
    return physics::add_body( w, s, density, scratch );
  }
  void run() {
    const usize                          mark = mem::arena_ref( scratch ).pos();
    const col::slice<physics::body_pair> pairs =
      physics::find_pairs( w, step.contacts.reach, 0, scratch );
    physics::find_contacts( w, pairs, step.contacts, 0, scratch );
    if( seams.on ) {
      take_out_hidden( w, seams, scratch, n );
    }
    if( avbd ) {
      physics::avbd_step( w, state, 1.0 / 60, step.avbd, scratch );
    } else {
      physics::soft_step( w, 1.0 / 60, step.soft, scratch );
    }
    mem::arena_ref s( scratch );
    s.pop( s.pos() - mark );
  }
};

static fp64 noise( uint32 i ) { // -1 .. 1, the same for the same i
  const fp64 v = std::sin( i * 12.9898 + 1.0 ) * 43758.5453;
  return 2 * ( v - std::floor( v ) ) - 1;
}

enum Ground { ground_one, ground_row, ground_gaps, ground_heights, ground_bricks };
static const char *ground_name[] = { "one", "row", "gaps", "heights", "bricks" };

// 40 m along x, its top at y = 0: one box; a row of 1 m boxes; with 2 mm gaps; with tops up to 1 mm
// off; or two rows of uneven length whose joint runs under the body, so that corners meet edges.
static void add_ground( Test &t, Ground g ) {
  const quat no = quat::identity();
  switch( g ) {
    case ground_one: {
      t.add( geometric::make_box( vec3( 20, -1, 0 ), no, vec3( 20, 1, 5 ) ), 0 );
    } break;
    case ground_row:
    case ground_gaps:
    case ground_heights: {
      const fp64 half = g == ground_gaps ? 0.499 : 0.5;
      for( uint32 i = 0; i < 40; ++i ) {
        const fp64 y = g == ground_heights ? 0.001 * noise( i ) : 0;
        t.add( geometric::make_box( vec3( i + 0.5, y - 1, 0 ), no, vec3( half, 1, 5 ) ), 0 );
      }
    } break;
    case ground_bricks: {
      for( uint32 side = 0; side < 2; ++side ) {
        fp64 x = 0;
        for( uint32 i = 0; x < 40; ++i ) {
          const fp64 half = 0.5 + 0.2 * noise( i + 100 * side );
          t.add(
            geometric::make_box(
              vec3( x + half, -1, side == 0 ? 2.5 : -2.5 ), no, vec3( half, 1, 2.5 )
            ),
            0
          );
          x += 2 * half;
        }
      }
    } break;
  }
}

enum Slider { slide_box, slide_turned, slide_rounded, slide_ball, slide_capsule, slide_hull };
static const char *slider_name[] = { "box",  "turned box", "rounded box",
                                     "ball", "capsule",    "hull" };

static physics::body_id add_slider( Test &t, Slider s, fp64 x ) {
  const fp64 pi = 3.14159265358979323846;
  switch( s ) {
    case slide_box: {
      return t.add( geometric::make_box( vec3( x, 0.5, 0 ), quat::identity(), vec3( 0.5 ) ), 1000 );
    }
    case slide_turned: {
      return t.add(
        geometric::make_box( vec3( x, 0.5, 0.1 ), quat::rotation_y( 0.4 ), vec3( 0.5 ) ), 1000
      );
    }
    case slide_rounded: {
      return t.add(
        geometric::make_box( vec3( x, 0.5, 0 ), quat::identity(), vec3( 0.45 ), 0.05 ), 1000
      );
    }
    case slide_ball: {
      return t.add( geometric::make_sphere( vec3( x, 0.5, 0.1 ), 0.5 ), 1000 );
    }
    case slide_capsule: {
      return t.add(
        geometric::make_segment( vec3( x, 0.2, 0 ), quat::rotation_x( pi / 2 ), 0.4, 0.2 ), 1000
      );
    }
    case slide_hull: {
      vec3 points[12]; // a prism on six sides, flat side down
      for( uint32 i = 0; i < 6; ++i ) {
        points[i]     = vec3( 0.5 * std::cos( i * pi / 3 ), 0.4, 0.5 * std::sin( i * pi / 3 ) );
        points[i + 6] = points[i] - vec3( 0, 0.8, 0 );
      }
      const geometric::hull_data *h =
        geometric::make_hull_data( points, 12, t.memory, t.scratch ).hull;
      return t.add( geometric::make_hull( vec3( x, 0.4, 0 ), quat::identity(), h ), 1000 );
    }
  }
  return physics::body_id{ 0, 0 };
}

struct SlideResult {
  fp64 slowest, lift, end, tilt;
};
// Over 4 s at most, or until 38 m.
static SlideResult slide(
  Ground g, Slider s, fp64 speed, fp64 friction, bool avbd, const SeamOptions &o, SeamCounts *n
) {
  Test *t = new Test( avbd, o );
  add_ground( *t, g );
  const physics::body_id id = add_slider( *t, s, 2.2 );
  physics::body         *b  = physics::find_body( t->w, id );
  b->velocity               = vec3( speed, 0, 0 );
  b->friction               = friction;
  const fp64  y0            = b->position.y;
  const vec3  up0           = rotate( vec3( 0, 1, 0 ), conj( b->rotation ) );
  SlideResult r             = { speed, 0, 0, 0 };
  for( uint32 i = 0; i < 240 && b->position.x < 38; ++i ) {
    t->run();
    r.slowest = std::fmin( r.slowest, b->velocity.x );
    r.lift    = std::fmax( r.lift, b->position.y - y0 );
    if( s != slide_ball && s != slide_capsule ) {
      r.tilt = std::fmax( r.tilt, len( cross( rotate( up0, b->rotation ), vec3( 0, 1, 0 ) ) ) );
    }
  }
  r.end = b->position.x;
  if( n != nullptr ) {
    n->contacts += t->n.contacts;
    n->asked += t->n.asked;
    n->queries += t->n.queries;
    n->dropped += t->n.dropped;
    n->turned += t->n.turned;
  }
  delete t;
  return r;
}

static SeamOptions with( bool on ) {
  SeamOptions o;
  o.on = on;
  return o;
}

// Every slider at five speeds on each ground against the same on one piece: the most speed lost and
// the most lift, over the speeds.
static void scene_slide( bool uneven ) {
  printf(
    "\n%s: worst over 0.5, 1, 2, 4 and 8 m/s, without friction. lost = share of the speed lost at "
    "the slowest, %%; lift mm; both lower is better\n",
    uneven ? "uneven" : "slide"
  );
  printf(
    "%-8s %-12s %-5s | %8s %8s | %8s %8s %8s\n", "ground", "body", "", "lost", "lift", "lost",
    "lift", "dropped"
  );
  const fp64   speeds[] = { 0.5, 1, 2, 4, 8 };
  const uint32 first    = uneven ? ground_gaps : ground_one;
  const uint32 last     = uneven ? ground_bricks : ground_row;
  for( uint32 g = first; g <= last; ++g ) {
    for( uint32 s = slide_box; s <= slide_hull; ++s ) {
      for( uint32 a = 0; a < 2; ++a ) {
        fp64       lost[2] = { 0, 0 }, lift[2] = { 0, 0 };
        SeamCounts n = {};
        for( uint32 on = 0; on < 2; ++on ) {
          for( fp64 v : speeds ) {
            const SlideResult r = slide(
              Ground( g ), Slider( s ), v, 0, a == 1, with( on == 1 ), on == 1 ? &n : nullptr
            );
            lost[on] = std::fmax( lost[on], 100 * ( 1 - r.slowest / v ) );
            lift[on] = std::fmax( lift[on], 1000 * r.lift );
          }
        }
        printf(
          "%-8s %-12s %-5s | %8.2f %8.2f | %8.2f %8.2f %8llu\n", ground_name[g], slider_name[s],
          a == 1 ? "avbd" : "soft", lost[0], lift[0], lost[1], lift[1],
          (unsigned long long)n.dropped
        );
      }
    }
  }
}

// Edges that must still stop or carry a body: where it ends with the pass off and on.
static void scene_real() {
  printf(
    "\nreal edges: end x, y (m) and speed (m/s) after 3 s, off and on; should agree, but for steps "
    "under 5 mm\n"
  );
  const char *names[] = { "step 2 mm",     "step 5 mm",   "step 10 mm",    "step 20 mm",
                          "step 100 mm",   "wall",        "toe on wall",   "ridge 20 deg",
                          "valley 20 deg", "ramp 10 deg", "valley 60 deg", "off a ledge" };
  const fp64  pi      = 3.14159265358979323846;
  for( uint32 k = 0; k < 12; ++k ) {
    for( uint32 a = 0; a < 2; ++a ) {
      printf( "%-14s %-5s", names[k], a == 1 ? "avbd" : "soft" );
      for( uint32 on = 0; on < 2; ++on ) {
        Test            *t  = new Test( a == 1, with( on == 1 ) );
        const quat       no = quat::identity();
        physics::body_id id = { 0, 0 };
        vec3             v( 2, 0, 0 );
        if( k <= 4 ) {
          const fp64 h[] = { 0.002, 0.005, 0.01, 0.02, 0.1 };
          t->add( geometric::make_box( vec3( 0, -1, 0 ), no, vec3( 5, 1, 5 ) ), 0 );
          t->add( geometric::make_box( vec3( 10, h[k] - 1, 0 ), no, vec3( 5, 1, 5 ) ), 0 );
          id = add_slider( *t, slide_box, 3 );
        } else if( k == 5 || k == 6 ) {
          t->add( geometric::make_box( vec3( 0, -1, 0 ), no, vec3( 5, 1, 5 ) ), 0 );
          t->add( geometric::make_box( vec3( 6, 2, 0 ), no, vec3( 1, 2, 5 ) ), 0 );
          if( k == 5 ) {
            id = add_slider( *t, slide_box, 3 );
          } else { // leaning back, its lower edge against the foot of the wall
            const fp64 e      = 0.35;
            const quat q      = quat::rotation_z( e );
            const vec3 corner = rotate( vec3( 0.5, -0.5, 0 ), q );
            id                = t->add(
              geometric::make_box( vec3( 4.99, 0.001, 0 ) - corner, q, vec3( 0.5 ) ), 1000
            );
            v = vec3( 1, 0, 0 );
          }
        } else if( k == 11 ) {
          t->add( geometric::make_box( vec3( 0, -1, 0 ), no, vec3( 5, 1, 5 ) ), 0 );
          t->add( geometric::make_box( vec3( 10, -2, 0 ), no, vec3( 5, 1, 5 ) ), 0 );
          id = add_slider( *t, slide_box, 3 );
        } else { // two slabs meeting at the origin, each falling or rising by an angle
          const fp64 deg   = pi / 180;
          const fp64 left  = k == 7 ? 20 * deg : k == 8 ? -20 * deg : k == 9 ? 0 : -60 * deg;
          const fp64 right = k == 7 ? -20 * deg : k == 8 ? 20 * deg : k == 9 ? 10 * deg : 60 * deg;
          const quat ql = quat::rotation_z( left ), qr = quat::rotation_z( right );
          t->add(
            geometric::make_box( rotate( vec3( -10, -1, 0 ), ql ), ql, vec3( 10, 1, 5 ) ), 0
          );
          t->add( geometric::make_box( rotate( vec3( 10, -1, 0 ), qr ), qr, vec3( 10, 1, 5 ) ), 0 );
          id = t->add(
            geometric::make_box( rotate( vec3( -2, 0.5, 0 ), ql ), ql, vec3( 0.5 ) ), 1000
          );
          v = rotate( vec3( k == 7 ? 5.5 : 3, 0, 0 ), ql );
        }
        physics::body *b = physics::find_body( t->w, id );
        b->velocity      = v;
        b->friction      = 0;
        for( uint32 i = 0; i < 180; ++i ) {
          t->run();
        }
        printf( " | %8.3f %7.3f %6.3f", b->position.x, b->position.y, len( b->velocity ) );
        if( on == 1 ) {
          printf( "  dropped %llu", (unsigned long long)t->n.dropped );
        }
        delete t;
      }
      printf( "\n" );
    }
  }
}

// Piles on one ground piece, on tiles, and on tiles with the pass: how far they shift and turn.
static void scene_piles() {
  printf(
    "\npiles after 10 s with friction: highest top, m; fastest body at the end, mm/s; widest "
    "shift, mm "
    "(from the start; the pit's is not shown)\n"
  );
  const char *names[] = { "pyramid 12", "stack 10", "brick wall", "pit" };
  const char *modes[] = { "one piece", "tiles", "tiles, pass", "pass, moving too" };
  for( uint32 k = 0; k < 4; ++k ) {
    for( uint32 a = 0; a < 2; ++a ) {
      for( uint32 m = 0; m < 4; ++m ) {
        SeamOptions o = with( m >= 2 );
        o.moving      = m == 3;
        Test      *t  = new Test( a == 1, o );
        const quat no = quat::identity();
        if( m == 0 ) {
          t->add( geometric::make_box( vec3( 0, -1, 0 ), no, vec3( 20, 1, 20 ) ), 0 );
        } else { // tiles of 0.7 m, so that seams run under the boxes everywhere
          for( int x = -14; x < 14; ++x ) {
            for( int z = -4; z < 4; ++z ) {
              t->add(
                geometric::make_box(
                  vec3( 0.7 * x + 0.35, -1, 0.7 * z + 0.35 ), no, vec3( 0.35, 1, 0.35 )
                ),
                0
              );
            }
          }
        }
        if( k == 0 ) {
          for( uint32 r = 0; r < 12; ++r ) {
            for( uint32 i = 0; i < 12 - r; ++i ) {
              t->add(
                geometric::make_box( vec3( i - ( 11.0 - r ) / 2, r + 0.5, 0 ), no, vec3( 0.5 ) ),
                1000
              );
            }
          }
        } else if( k == 1 ) {
          for( uint32 r = 0; r < 10; ++r ) {
            t->add( geometric::make_box( vec3( 0, r + 0.5, 0 ), no, vec3( 0.5 ) ), 1000 );
          }
        } else if( k == 2 ) {
          for( uint32 r = 0; r < 8; ++r ) {
            for( uint32 i = 0; i < 6; ++i ) {
              t->add(
                geometric::make_box(
                  vec3( i - 2.5 + ( r % 2 ) * 0.5, 0.5 * r + 0.25, 0 ), no,
                  vec3( 0.499, 0.25, 0.25 )
                ),
                1000
              );
            }
          }
        } else {
          for( int i = 0; i < 4; ++i ) {
            const fp64 at = i % 2 == 0 ? 2.5 : -2.5;
            t->add(
              geometric::make_box(
                i < 2 ? vec3( at, 4, 0 ) : vec3( 0, 4, at ), no,
                i < 2 ? vec3( 0.5, 4, 3 ) : vec3( 3, 4, 0.5 )
              ),
              0
            );
          }
          for( uint32 i = 0; i < 64; ++i ) {
            const vec3 p(
              -1.2 + 0.8 * ( i % 4 ), 0.5 + 0.8 * ( i / 16 ), -1.2 + 0.8 * ( i / 4 % 4 )
            );
            t->add( geometric::make_box( p, quat::rotation_y( noise( i ) ), vec3( 0.3 ) ), 1000 );
          }
        }
        const uint32 bodies = t->w.body_count;
        vec3        *start  = mem::arena_ref( t->memory ).push_array<vec3>( bodies );
        for( uint32 i = 0; i < bodies; ++i ) {
          start[i] = t->w.bodies[i].position;
        }
        for( uint32 i = 0; i < 600; ++i ) {
          t->run();
        }
        fp64 top = 0, fast = 0, shift = 0;
        for( uint32 i = 0; i < bodies; ++i ) {
          const physics::body &b = t->w.bodies[i];
          if( !physics::is_static( b ) ) {
            top              = std::fmax( top, b.position.y );
            fast             = std::fmax( fast, len( b.velocity ) );
            const vec3 moved = b.position - start[i];
            shift = std::fmax( shift, std::sqrt( moved.x * moved.x + moved.z * moved.z ) );
          }
        }
        printf(
          "%-10s %-5s %-17s top %7.4f fastest %8.3f shift %8.2f  asked %8llu dropped %6llu turned "
          "%4llu\n",
          names[k], a == 1 ? "avbd" : "soft", modes[m], top, 1000 * fast,
          k == 3 ? 0.0 : 1000 * shift, (unsigned long long)t->n.asked,
          (unsigned long long)t->n.dropped, (unsigned long long)t->n.turned
        );
        delete t;
      }
    }
  }
}

// Waves 12 m long and 0.6 m from trough to crest, of slabs 1 m long: up to 9 degrees from one to
// the next. The pass is right when the body keeps its energy, as there is no friction; the slabs'
// corners in the troughs are real, so some is lost there.
static void scene_hills() {
  printf(
    "\nhills: energy (speed and height) lost over 4 s from 5 m/s, %% of the speed's; highest above "
    "the ground, m; off, then on\n"
  );
  const fp64 pi = 3.14159265358979323846;
  for( uint32 s = slide_box; s <= slide_hull; ++s ) {
    for( uint32 a = 0; a < 2; ++a ) {
      printf( "%-12s %-5s", slider_name[s], a == 1 ? "avbd" : "soft" );
      for( uint32 on = 0; on < 2; ++on ) {
        Test *t = new Test( a == 1, with( on == 1 ) );
        for( uint32 i = 0; i < 40; ++i ) {
          const vec3 p0( i, 0.3 * std::cos( 2 * pi * i / 12 ), 0 );
          const vec3 p1( i + 1, 0.3 * std::cos( 2 * pi * ( i + 1 ) / 12 ), 0 );
          const vec3 d = p1 - p0;
          const quat q = quat::rotation_z( std::atan2( d.y, d.x ) );
          t->add(
            geometric::make_box(
              ( p0 + p1 ) * 0.5 + rotate( vec3( 0, -0.5, 0 ), q ), q, vec3( len( d ) / 2, 0.5, 5 )
            ),
            0
          );
        }
        const physics::body_id id = add_slider( *t, Slider( s ), 5.5 );
        physics::body         *b  = physics::find_body( t->w, id );
        b->position.y -= 0.24;
        b->velocity   = vec3( 5, 0, 0 );
        b->friction   = 0;
        const fp64 e0 = 12.5 + 10 * b->position.y, r0 = b->position.y + 0.3;
        fp64       high = 0;
        uint32     i    = 0;
        for( ; i < 240 && b->position.x < 38; ++i ) {
          t->run();
          high =
            std::fmax( high, b->position.y - r0 - 0.3 * std::cos( 2 * pi * b->position.x / 12 ) );
        }
        const fp64 e1 = dot( b->velocity, b->velocity ) / 2 + 10 * b->position.y;
        printf(
          " | end x %7.3f lost %7.2f high %6.3f dropped %4llu", b->position.x,
          100 * ( e0 - e1 ) / 12.5, high, (unsigned long long)t->n.dropped
        );
        delete t;
      }
      printf( "\n" );
    }
  }
}

// What the pass costs beside find_contacts, at rest: the least of 100 steps.
static void scene_cost() {
  printf(
    "\ncost: us per step, lower is better; 200 boxes on tiles, each over seams, and the same "
    "turned\n"
  );
  for( uint32 turned = 0; turned < 2; ++turned ) {
    for( uint32 mode = 0; mode < 2; ++mode ) {
      SeamOptions o = with( true );
      o.moving      = mode == 1;
      Test *t       = new Test( false, o );
      for( int x = 0; x < 20; ++x ) {
        for( int z = 0; z < 20; ++z ) {
          t->add(
            geometric::make_box( vec3( x, -1, z ), quat::identity(), vec3( 0.5, 1, 0.5 ) ), 0
          );
        }
      }
      for( uint32 i = 0; i < 200; ++i ) { // stacks of two
        t->add(
          geometric::make_box(
            vec3( 1.9 * ( i / 2 % 10 ) + 0.5, 0.4 + 0.8 * ( i % 2 ), 1.9 * ( i / 20 ) + 0.5 ),
            quat::rotation_y( turned * 0.3 ), vec3( 0.4 )
          ),
          1000
        );
      }
      fp64         best_find = 1e9, best_pass = 1e9, best_solve = 1e9;
      timer::Timer clock;
      for( uint32 i = 0; i < 120; ++i ) {
        const usize                          mark = mem::arena_ref( t->scratch ).pos();
        const col::slice<physics::body_pair> pairs =
          physics::find_pairs( t->w, t->step.contacts.reach, 0, t->scratch );
        clock.tick();
        physics::find_contacts( t->w, pairs, t->step.contacts, 0, t->scratch );
        const fp64 find = clock.tick();
        take_out_hidden( t->w, o, t->scratch, t->n );
        const fp64 pass = clock.tick();
        physics::soft_step( t->w, 1.0 / 60, t->step.soft, t->scratch );
        const fp64 solve = clock.tick();
        if( i >= 20 ) {
          best_find  = std::fmin( best_find, find );
          best_pass  = std::fmin( best_pass, pass );
          best_solve = std::fmin( best_solve, solve );
        }
        mem::arena_ref scratch( t->scratch );
        scratch.pop( scratch.pos() - mark );
      }
      printf(
        "%-8s %-22s find_contacts %7.1f pass %7.1f solver %7.1f | per step: contacts %llu asked "
        "%llu "
        "queries %llu\n",
        turned ? "turned" : "straight", mode ? "moving bodies hide too" : "static only",
        1e6 * best_find, 1e6 * best_pass, 1e6 * best_solve, (unsigned long long)t->n.contacts / 120,
        (unsigned long long)t->n.asked / 120, (unsigned long long)t->n.queries / 120
      );
      delete t;
    }
  }
}

int main( int argc, char **argv ) {
  const char *all[] = { "slide", "uneven", "real", "piles", "hills", "cost" };
  for( const char *name : all ) {
    bool run = argc < 2;
    for( int i = 1; i < argc; ++i ) {
      run = run || std::strcmp( argv[i], name ) == 0;
    }
    if( !run ) {
      continue;
    }
    if( std::strcmp( name, "slide" ) == 0 ) {
      scene_slide( false );
    } else if( std::strcmp( name, "uneven" ) == 0 ) {
      scene_slide( true );
    } else if( std::strcmp( name, "real" ) == 0 ) {
      scene_real();
    } else if( std::strcmp( name, "piles" ) == 0 ) {
      scene_piles();
    } else if( std::strcmp( name, "hills" ) == 0 ) {
      scene_hills();
    } else {
      scene_cost();
    }
  }
  return 0;
}
