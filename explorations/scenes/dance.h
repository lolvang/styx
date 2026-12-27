#pragma once
// The moves of the dance scene: where a couple's hips, heads, hands and feet should be at a time.
// Only these points are scripted; the figures' joints find the rest. In the jumps they are what the
// dancers' muscles aim for, and gravity decides.
#include "../../src/styx.h"
#include <cmath>

namespace scenes {
  using namespace styx;

  // Three beats to a bar. The jumps have a slower beat, as gravity says how long a body is in the
  // air: at the dance's own they would be low hops.
  constexpr fp64 beat      = 0.4 / 1.5; // s
  constexpr fp64 jump_beat = 0.5;       // s
  constexpr fp64 circle    = 2 * 3.14159265358979323846;

  // A hand reaches 0.53 m from its shoulder, which is 0.55 above the hips and 0.22 to the side, and
  // a foot 0.76 m from its hip, 0.08 below and 0.11 to the side. Where a point is out of reach the
  // elbow or knee locks straight and then swings through.
  //
  // A pose in the dancer's own frame, m: x the way it faces, y up from the floor and z to its
  // right, with hand and foot 0 the left ones. The frame's origin is on the floor under its middle.
  struct pose {
    vec3 hips, head;
    vec3 hand[2], foot[2];
  };

  enum dance_move : uint8 {
    move_stand,
    move_waltz, // in a close hold around each other and around the floor
    move_spin,  // she turns by herself, he leads her on
    move_jump,  // both, hand in hand, a quarter around each other in the air
    move_lift,  // he carries her around, over his head
    move_pivot, // the close hold again, twice as fast
    move_apart, // away from each other
    move_leap,  // each by itself, half around in the air
    move_dip,   // she leans back over his arm
  };

  struct dance_part {
    dance_move move;
    fp64       from; // beats
    fp64       step; // beats from a foot's step to its next; 0 when the feet go with the dancer
  };
  constexpr dance_part dance_parts[] = {
    { move_stand, 0, 0 }, { move_waltz, 2, 2 },     { move_spin, 30, 1 },  { move_waltz, 42, 2 },
    { move_jump, 54, 0 }, { move_lift, 66, 1.5 },   { move_pivot, 81, 1 }, { move_apart, 96, 1.5 },
    { move_leap, 99, 0 }, { move_waltz, 106, 1.5 }, { move_dip, 110, 0 },
  };
  constexpr uint32 dance_part_count = sizeof( dance_parts ) / sizeof( dance_parts[0] );
  constexpr fp64   dance_beats      = 121;

  inline bool is_jump( dance_move move ) { return move == move_jump || move == move_leap; }

  // How long a beat of a part is, s, and how many beats the part has.
  inline fp64 beat_of( uint32 part ) {
    return is_jump( dance_parts[part].move ) ? jump_beat : beat;
  }
  inline fp64 beats_in( uint32 part ) {
    const bool last = part + 1 == dance_part_count;
    return ( last ? dance_beats : dance_parts[part + 1].from ) - dance_parts[part].from;
  }
  inline fp64 dance_seconds() {
    fp64 sum = 0;
    for( uint32 i = 0; i < dance_part_count; ++i ) {
      sum += beats_in( i ) * beat_of( i );
    }
    return sum;
  }
  // The beat that a time, s, falls on. The tempo changes where one part ends and the next begins.
  inline fp64 beats_at( fp64 time ) {
    fp64   left = std::fmax( time, 0.0 );
    uint32 part = 0;
    while( part + 1 < dance_part_count && left >= beats_in( part ) * beat_of( part ) ) {
      left -= beats_in( part ) * beat_of( part );
      ++part;
    }
    return dance_parts[part].from + left / beat_of( part );
  }

  // 0 up to `from`, 1 from `to` on, and smooth between.
  inline fp64 ease( fp64 t, fp64 from, fp64 to ) {
    const fp64 x = t <= from ? 0 : t >= to ? 1 : ( t - from ) / ( to - from );
    return x * x * x * ( 10 + x * ( 6 * x - 15 ) );
  }
  // The same at an even pace, but for the first and the last eighth.
  inline fp64 glide( fp64 t, fp64 from, fp64 to ) {
    constexpr fp64 e = 0.125;
    const fp64     x = t <= from ? 0 : t >= to ? 1 : ( t - from ) / ( to - from );
    if( x < e ) {
      return x * x / ( 2 * e * ( 1 - e ) );
    }
    if( x > 1 - e ) {
      return 1 - ( 1 - x ) * ( 1 - x ) / ( 2 * e * ( 1 - e ) );
    }
    return ( x - e / 2 ) / ( 1 - e );
  }
  inline vec3 mixed( const vec3 &a, const vec3 &b, fp64 share ) { return a + ( b - a ) * share; }
  inline fp64 mixed( fp64 a, fp64 b, fp64 share ) { return a + ( b - a ) * share; }

  // From a to b over a stretch that x goes through from 0 to 1, leaving at one speed and arriving
  // at another, both per whole stretch.
  inline fp64 course( fp64 x, fp64 a, fp64 speed_a, fp64 b, fp64 speed_b ) {
    const fp64 y = 1 - x;
    return a * y * y * ( 1 + 2 * x ) + b * x * x * ( 3 - 2 * x ) + speed_a * x * y * y -
           speed_b * x * x * y;
  }

  // ---- Jumps ----

  // A jump each bar: the dancer sinks, pushes off, flies and lands. The legs do it, so nothing may
  // go faster than they can: sinking takes its time, as only gravity pulls a body down. What a body
  // has as it leaves the floor it keeps in the air, its spin and its speed but for gravity, and the
  // floor gives both in the push and takes them back after the landing.
  constexpr fp64 sinks  = 0.9;  // beats
  constexpr fp64 leaves = 1.3;  // when, beats
  constexpr fp64 gives  = 0.45; // beats from landing until the knees stop bending

  // The two jump higher together than alone, and take longer over it.
  struct jump_plan {
    fp64   from; // beats, when the first begins
    fp64   bar;  // beats from one to the next
    uint32 count;
    fp64   height; // m
    fp64   legs;   // N m, the most that a hip or a knee can do
    fp64   crouch; // m, how high the hips are where the push begins
  };
  constexpr jump_plan pair_jumps = { 54, 4, 3, 0.75, 900, 0.57 };
  constexpr jump_plan lone_jumps = { 99, 3.5, 2, 0.55, 750, 0.62 };

  struct flight {
    fp64 in;       // beats into its jump; 0 before the first and a whole bar after the last
    fp64 jump;     // how many came before
    fp64 height;   // m
    fp64 airborne; // beats
    fp64 bar;      // beats
    bool last;
    fp64 legs;   // N m
    fp64 crouch; // m
  };
  inline flight flight_at( fp64 t, const jump_plan &p ) {
    const fp64 bar = std::fmin( std::floor( ( t - p.from ) / p.bar ), fp64( p.count ) );
    flight     f   = { 0,     0,     p.height, 2 * std::sqrt( 2 * p.height / 10 ) / jump_beat,
                       p.bar, false, p.legs,   p.crouch };
    if( bar >= p.count ) {
      f.in   = p.bar;
      f.jump = p.count - 1.0;
    } else if( bar >= 0 ) {
      f.in   = t - p.from - p.bar * bar;
      f.jump = bar;
    }
    f.last = f.jump + 1 >= p.count;
    return f;
  }
  // In a part of jumps.
  inline flight flight_in( dance_move move, fp64 t ) {
    return flight_at( t, move == move_jump ? pair_jumps : lone_jumps );
  }

  // How high the feet are, m, and the hips over where they stand.
  inline fp64 feet_up( const flight &f ) {
    const fp64 u = ( f.in - leaves ) / f.airborne;
    return u > 0 && u < 1 ? f.height * 4 * u * ( 1 - u ) : 0;
  }
  // How far the legs are drawn up, 0 to 1: they leave the floor straight, and are
  // stretched again to meet it.
  inline fp64 tuck( const flight &f ) {
    const fp64 u = ( f.in - leaves ) / f.airborne;
    return ease( u, 0.15, 0.5 ) - ease( u, 0.5, 0.85 );
  }
  // Where an arm points in a leap, from its shoulder: down and back as the legs fold, forwards and
  // up with the push, close to the head as the body spins, and out to the sides to land.
  inline vec3 arm_swing( const flight &f, fp64 side ) {
    constexpr fp64 back = 0.4, top = 1.4;                        // beats into the jump
    const fp64     angle = -0.6 + 3.3 * ease( f.in, back, top ); // radians from straight down
    const fp64     fall  = 0.35 + 1.25 * ease( f.in, 1.7, 2.7 ); // radians from straight up
    const vec3     swung( std::sin( angle ), -std::cos( angle ), 0.3 * side );
    const vec3     out( 0.25, 0, side ), fallen( 0.25, std::cos( fall ), std::sin( fall ) * side );
    const vec3     rising = mixed( norm( out ), norm( swung ), ease( f.in, 0, back ) );
    return norm( mixed( rising, norm( fallen ), ease( f.in, top - 0.2, top + 0.2 ) ) );
  }
  inline fp64 hips_up( const flight &f ) {
    constexpr fp64 low = -0.25, stretched = 0;
    // m per beat. The hips aim for more in the push, as the legs have to come along and lag behind
    const fp64 speed = 4 * f.height / f.airborne, landed = f.in - leaves - f.airborne;
    if( f.in < sinks ) { // the first from standing, the others out of the last landing
      const fp64 crouched = std::fmax( f.bar - leaves - f.airborne - gives, 0.01 ),
                 x        = ( f.in + crouched ) / ( sinks + crouched );
      return f.jump == 0 ? course( f.in / sinks, 0, 0, low, 0 ) :
                           low + 0.05 * ( 0.5 - 0.5 * std::cos( circle * x ) );
    }
    if( f.in < leaves ) {
      const fp64 push = leaves - sinks;
      return course( ( f.in - sinks ) / push, low, 0, stretched, 1.6 * speed * push );
    }
    if( landed < 0 ) {
      return stretched + feet_up( f );
    }
    return landed < gives ? course( landed / gives, stretched, -speed * gives, low, 0 ) : low;
  }

  // How far the jumps have turned the body by now, each by `whole`. It winds up the other way,
  // leaves the floor `lead` ahead of the feet, and lands with all of it done. The
  // feet stay where they are until they leave the floor, and land where the body will end.
  inline fp64 jumped( const flight &f, fp64 whole, fp64 wind, fp64 lead, bool feet ) {
    const fp64 rate = ( whole - lead ) / f.airborne;
    fp64       now  = whole;
    if( feet ) {
      now = whole * glide( f.in, leaves, leaves + f.airborne );
    } else if( f.in < sinks ) {
      now = course( f.in / sinks, 0, 0, -wind, 0 );
    } else if( f.in < leaves ) {
      const fp64 push = leaves - sinks;
      now             = course( ( f.in - sinks ) / push, -wind, 0, lead, 1.5 * rate * push );
    } else if( f.in < leaves + f.airborne ) {
      now = lead + rate * ( f.in - leaves );
    }
    return whole * f.jump + now;
  }

  // ---- Where the couple goes ----

  constexpr fp64 aside = 0.05; // m that each stands to its left, so that knees pass each other

  struct couple_place {
    vec3 middle;
    fp64 heading; // of the line from him to her, radians
    fp64 gap;     // m between them
    fp64 turn[2]; // what each has turned by itself
  };

  inline fp64 gap_of( dance_move move ) {
    switch( move ) {
      case move_stand: {
        return 1.6;
      } break;
      case move_spin: {
        return 0.95;
      } break;
      case move_jump: {
        return 0.5; // close, as what pulls them apart as they swing around grows with it
      } break;
      case move_lift: {
        return 0.52;
      } break;
      case move_apart:
      case move_leap: {
        return 2;
      } break;
      default: {
        return 0.48;
      } break;
    }
  }

  // The lift, m: from a crouch he swings her up on all but straight arms until they stand over his
  // shoulders, where her weight goes down through him and not out onto his arms.
  struct lift_state {
    fp64 held;   // 0 to 1, how far they have moved into it from standing
    fp64 over;   // 0 to 1, from in front of him to over him
    fp64 crouch; // of his hips
    fp64 ahead;  // her hips from his
    fp64 high;   // her hips from the floor
  };
  inline lift_state lift_at( fp64 t ) {
    lift_state l;
    l.held   = ease( t, 66, 67.5 ) - ease( t, 80, 81 );
    l.over   = ease( t, 67.5, 71 ) - ease( t, 76.5, 80 );
    l.crouch = 0.18 * ( ease( t, 66, 67.5 ) - ease( t, 67.7, 69.5 ) + ease( t, 78, 79.8 ) -
                        ease( t, 80, 81 ) );
    // an arm swings around its shoulder, which leans ahead of the hips in the crouch
    const fp64 angle = -0.95 + 2.26 * l.over; // radians from level
    l.ahead = mixed( gap_of( move_lift ), 0.9 * l.crouch + 0.54 * std::cos( angle ), l.held );
    l.high  = mixed( 0.9, 1.45 - 1.1 * l.crouch + 0.54 * std::sin( angle ), l.held );
    return l;
  }

  // At t beats, for the bodies or for the feet, which stay behind where a jump turns.
  inline couple_place place_at( fp64 t, bool feet = false ) {
    const flight together = flight_at( t, pair_jumps ), alone = flight_at( t, lone_jumps );
    const fp64   turned = jumped( together, 0.5, 0.05, 0.07, feet );
    const fp64   spun   = jumped( alone, 1, 0.07, 0.08, feet );
    const fp64   way    = jumped( alone, 0.125, 0, 0.015, feet ); // the leaps go somewhere too
    couple_place p;
    const fp64   lap =
      circle * ( glide( t, 5, 30 ) + 0.5 * glide( t, 42, 54 ) + 0.5 * glide( t, 81, 96 ) );
    p.middle  = vec3( std::sin( lap ), 0, -std::cos( lap ) );
    p.heading = circle * ( 4 * glide( t, 6, 30 ) + 0.5 * glide( t, 30, 42 ) +
                           2 * glide( t, 42, 54 ) + turned + 2 * glide( t, 68, 80 ) +
                           5 * glide( t, 81, 97 ) + way + 0.25 * glide( t, 106, 111 ) );
    p.turn[0] = circle * spun;
    p.turn[1] = circle * ( 3 * glide( t, 31.5, 41 ) - spun );
    p.gap     = gap_of( move_stand );
    for( uint32 i = 1; i < dance_part_count; ++i ) {
      const dance_part &d     = dance_parts[i];
      const fp64        there = gap_of( d.move );
      p.gap += ( there - p.gap ) * ease( t, d.from, d.from + ( i == 1 ? 4 : 2.5 ) );
    }
    p.gap += lift_at( t ).ahead - gap_of( move_lift );
    return p;
  }

  // From the frame of dancer 0, he, or 1, she, to the world.
  inline vec3 placed( const couple_place &c, uint32 dancer, const vec3 &p ) {
    const vec3 up( 0, 1, 0 );
    const fp64 side = dancer == 0 ? -1 : 1;
    const quat line = quat::rotation( up, c.heading );
    const quat own =
      quat::rotation( up, c.heading + ( dancer == 0 ? 0 : 0.5 * circle ) + c.turn[dancer] );
    return c.middle + rotate( vec3( side * c.gap / 2, 0, side * aside ), line ) + rotate( p, own );
  }

  // A point between them, x from him to her and z to his right, in one dancer's own frame.
  inline vec3 between( dance_move move, uint32 dancer, const vec3 &p ) {
    const fp64 half = gap_of( move ) / 2;
    return dancer == 0 ? vec3( p.x + half, p.y, p.z + aside ) :
                         vec3( half - p.x, p.y, aside - p.z );
  }

  // ---- The poses ----

  // One dancer's in a move that began at `from`, at t beats.
  inline pose pose_of( const dance_part &part, uint32 dancer, fp64 t ) {
    const dance_move move  = part.move;
    const bool       she   = dancer == 1;
    const fp64       swing = std::sin( circle * t / 3 ); // once a bar
    fp64             high  = 0.9;           // of the hips, or as high as the legs reach
    vec3             lean( 0.02, 0.85, 0 ); // the head over the hips
    pose             p;
    p.hips    = vec3( 0, high, 0 );
    p.foot[0] = vec3( 0, 0.06, -0.12 );
    p.foot[1] = vec3( 0, 0.06, 0.12 );
    // the close hold: his left hand and her right out to the side, his right on her ribs and her
    // left on his shoulder
    const fp64 half     = gap_of( move ) / 2;
    p.hand[she ? 1 : 0] = between( move, dancer, vec3( 0, 1.38, -0.56 ) );
    p.hand[she ? 0 : 1] = between(
      move, dancer, she ? vec3( 0.09 - half, 1.53, 0.2 ) : vec3( half - 0.03, 1.26, 0.2 )
    );
    switch( move ) {
      case move_stand: { // as they are built
        p.hips = vec3( 0, 0.9, 0 );
        lean   = vec3( 0, 0.85, 0 );
        for( uint32 i = 0; i < 2; ++i ) {
          const fp64 z = i == 0 ? -1 : 1;
          p.hand[i]    = vec3( 0, 0.93, 0.22 * z );
          p.foot[i]    = vec3( 0, 0.06, 0.11 * z );
        }
      } break;
      case move_waltz: {
        lean.x = -0.04;
        lean.z = ( she ? -0.06 : 0.06 ) * swing;
      } break;
      case move_spin: {
        if( she ) { // arms all but straight up, falling out to the sides as she comes out of it
          const fp64 fall = 0.2 + 1.6 * ease( t, 36.5, 41.5 ); // radians from straight up
          for( uint32 i = 0; i < 2; ++i ) {
            const fp64 z = i == 0 ? -1 : 1;
            // on a circle around the shoulder, and a little forwards, as far as that lets them
            p.hand[i] = vec3(
              0.14, high + 0.55 + 0.49 * std::cos( fall ), ( 0.22 + 0.49 * std::sin( fall ) ) * z
            );
          }
        } else {
          p.hand[0] = vec3( 0.4, high + 0.72, -0.2 );
          p.hand[1] = vec3( 0.1, high + 0.5, 0.68 );
        }
      } break;
      case move_jump: {
        const flight f = flight_at( t, pair_jumps );
        p.hips.y       = 0.9 + hips_up( f );
        for( uint32 i = 0; i < 2; ++i ) {
          const fp64 z = i == 0 ? -1 : 1, way = she ? -z : z;
          p.hand[i] = between(
            move, dancer, vec3( 0, p.hips.y + 0.17, 0.3 * way )
          ); // level with their middles, or the pull tips them
          const fp64 up = tuck( f );
          p.foot[i]     = vec3( -0.12 * up, 0.06 + feet_up( f ) + 0.2 * up, 0.13 * z );
        }
      } break;
      case move_lift: {
        const lift_state l = lift_at( t );
        if( she ) { // upright on the way up, and then lying forwards over him, arms out, legs
                    // behind
          const fp64 lies = ease( l.over, 0.4, 1 );
          const fp64 off  = 2 * aside * l.held; // straight in front of him, not beside
          p.hips          = vec3( 0, l.high, off );
          lean            = mixed( lean, vec3( 0.55, 0.65, 0 ), lies );
          for( uint32 i = 0; i < 2; ++i ) {
            const fp64 z    = i == 0 ? -1 : 1;
            const vec3 side = vec3( 0.16, 0.5, 0.66 * z ), out( 0.4, 0.58, 0.68 * z );
            p.hand[i]       = p.hips + mixed( side, out, lies );
            const vec3 down( 0, 0.06 - 0.9, 0.11 * z ),
              behind( -0.54, i == 0 ? -0.56 : -0.66, 0.1 * z );
            p.foot[i]   = p.hips + mixed( down, behind, lies );
            p.foot[i].y = std::fmax( p.foot[i].y, 0.06 );
          }
        } else { // at her hips
          p.hips.y -= l.crouch;
          lean.x += 0.9 * l.crouch;
          for( uint32 i = 0; i < 2; ++i ) {
            p.hand[i] = vec3(
              l.ahead - 0.02, l.high, ( i == 0 ? -0.23 : 0.23 ) + 2 * aside * ( 1 - l.held )
            );
          }
        }
      } break;
      case move_pivot: { // leaning away from each other
        lean.x = -0.1;
      } break;
      case move_apart: {
        for( uint32 i = 0; i < 2; ++i ) {
          p.hand[i] = vec3( 0.2, high + 0.55, i == 0 ? -0.66 : 0.66 );
        }
      } break;
      case move_leap: {
        const flight f  = flight_at( t, lone_jumps );
        const fp64   up = tuck( f );
        p.hips.y        = 0.9 + hips_up( f );
        for( uint32 i = 0; i < 2; ++i ) { // one leg forwards, one back
          const fp64 z = i == 0 ? -1 : 1;
          p.hand[i]    = vec3( 0, p.hips.y + 0.55, 0.22 * z ) + arm_swing( f, z ) * 0.49;
          p.foot[i] =
            vec3( ( i == 0 ? 0.32 : -0.22 ) * up, 0.06 + feet_up( f ) + 0.18 * up, 0.13 * z );
        }
      } break;
      case move_dip: {
        const fp64 down = ease( t, part.from, part.from + 4 );
        if( she ) {
          p.hips    = vec3( 0.1 * down, high - 0.2 * down, 0 );
          lean      = mixed( lean, vec3( -0.6, 0.55, 0 ), down );
          p.foot[0] = mixed( p.foot[0], vec3( 0.36, 0.42, -0.42 ), down );
          p.hand[0] = mixed( p.hand[0], vec3( 0.12, 1.18, -0.24 ), down );
        } else {
          p.hips    = vec3( 0.05 * down, high - 0.12 * down, 0 );
          lean      = mixed( lean, vec3( 0.45, 0.68, 0 ), down );
          p.foot[0] = mixed( p.foot[0], vec3( 0.16, 0.06, -0.24 ), down );
          p.foot[1] = mixed( p.foot[1], vec3( -0.28, 0.06, 0.16 ), down );
          p.hand[1] = mixed( p.hand[1], vec3( 0.72, 1.04, 0.12 ), down );
        }
        p.hand[she ? 1 : 0] =
          mixed( p.hand[she ? 1 : 0], between( move, dancer, vec3( 0.14, 1.18, -0.5 ) ), down );
      } break;
    }
    p.head = p.hips + lean;
    return p;
  }

  // ---- The scripted points in the world ----

  enum dance_point : uint8 {
    point_hip, // the left end of the hips, then the right
    point_head = 2,
    point_hand = 3, // left, right
    point_foot = 5, // left, right
  };
  constexpr uint32 dance_points = 7;
  struct dance_targets {
    vec3 p[dance_points];
  };

  // Where a foot stands while the dancer goes places: it stays for half of its cycle, and is then
  // lifted over to where it will be needed. The right one goes half a cycle after the left.
  struct footing {
    fp64 at;   // the time, beats, whose place the foot is at
    fp64 lift; // m
  };
  inline footing footing_at( fp64 t, uint32 side, fp64 cycle ) {
    const fp64 u = t / cycle + 0.5 * side, whole = std::floor( u ), part = u - whole;
    const fp64 over = ease( part, 0.5, 1 );
    footing    f;
    f.at   = ( whole + 0.25 - 0.5 * side + over ) * cycle;
    f.lift = 0.08 * std::sin( 0.5 * circle * over );
    return f;
  }

  // One part's targets, whether or not it is on at t.
  inline dance_targets targets_of( const dance_part &part, uint32 dancer, fp64 t ) {
    const pose         p  = pose_of( part, dancer, t );
    const couple_place at = place_at( t );
    const vec3         across( 0, 0, 0.09 );
    const vec3         own[5] = { p.hips - across, p.hips + across, p.head, p.hand[0], p.hand[1] };
    dance_targets      out;
    for( uint32 i = 0; i < 5; ++i ) {
      out.p[i] = placed( at, dancer, own[i] );
    }
    const bool carried = part.move == move_lift && dancer == 1;
    // A leg that carries is all but straight, so the feet on the floor say how high the hips are.
    // The two legs' heights blend where the weight goes from one to the other.
    constexpr fp64 straight = 0.765, blend = 0.006; // m
    fp64           sum = std::exp( -out.p[point_hip].y / blend );
    for( uint32 i = 0; i < 2; ++i ) {
      vec3 &foot = out.p[point_foot + i];
      if( part.step == 0 || carried ) {
        foot = placed( place_at( t, true ), dancer, p.foot[i] );
      } else {
        const footing f = footing_at( t, i, part.step );
        foot            = placed( place_at( f.at, true ), dancer, p.foot[i] );
        foot.y += f.lift;
      }
      const vec3 joint = placed( at, dancer, p.hips + vec3( 0, -0.08, i == 0 ? -0.11 : 0.11 ) );
      const fp64 x = foot.x - joint.x, z = foot.z - joint.z;
      const fp64 tall = std::sqrt( std::fmax( straight * straight - x * x - z * z, 0.25 ) );
      // a lifted foot carries nothing
      const fp64 off = foot.y - 0.06;
      sum += std::exp( -( 0.06 + tall + 0.08 + 4 * off ) / blend );
    }
    if( part.move != move_stand && !is_jump( part.move ) && !carried ) {
      const fp64 down = -blend * std::log( sum ) - out.p[point_hip].y;
      for( uint32 i = 0; i < point_foot; ++i ) {
        out.p[i].y += down;
      }
    }
    return out;
  }

  // The part that is on at t beats.
  inline uint32 part_at( fp64 t ) {
    uint32 part = 0;
    while( part + 1 < dance_part_count && dance_parts[part + 1].from <= t ) {
      ++part;
    }
    return part;
  }

  // Each part grows out of the last over its first beats.
  inline dance_targets targets_at( fp64 time, uint32 dancer ) {
    const fp64    t    = beats_at( time );
    const uint32  part = part_at( t );
    dance_targets to   = targets_of( dance_parts[part], dancer, t );
    const fp64 from = dance_parts[part].from, grown = ease(
                                                t, from,
                                                from + ( part == 1                         ? 3 :
                                                         is_jump( dance_parts[part].move ) ? 0.5 :
                                                                                             1.5 )
                                              );
    if( part > 0 && grown < 1 ) {
      const dance_targets last = targets_of( dance_parts[part - 1], dancer, t );
      for( uint32 i = 0; i < dance_points; ++i ) {
        to.p[i] = mixed( last.p[i], to.p[i], grown );
      }
    }
    return to;
  }

  // ---- Holding each other ----

  // What may hold what: a joint is there while they do, and the script then lets go of the led one.
  struct dance_grip {
    uint8 his, hers; // dance_points
    bool  leads_him; // whether his point is the one led
  };
  constexpr dance_grip dance_grips[] = {
    { point_hand, point_hand + 1, false }, // his left hand and her right
    { point_hand + 1, point_hand, false }, // the others
    { point_hand, point_hip + 1, true },   // his hands at her hips
    { point_hand + 1, point_hip, true },
  };
  constexpr uint32 dance_grip_count = sizeof( dance_grips ) / sizeof( dance_grips[0] );

  inline bool is_held( uint32 grip, fp64 time ) {
    const fp64       t    = beats_at( time );
    const dance_part part = dance_parts[part_at( t )];
    // taken once the hands have met, and let go in time for the next move
    const fp64 from = part.from + ( part.from == 2         ? 4 :
                                    part.move == move_jump ? 0.7 :
                                                             1.5 ); // before the push
    if( t < from ) {
      return false;
    }
    switch( part.move ) {
      case move_waltz:
      case move_pivot:
      case move_dip: {
        return grip == 0;
      } break;
      case move_jump: {
        return grip < 2;
      } break;
      case move_lift: {
        return grip >= 2 && t < 79.9;
      } break;
      default: {
        return false;
      } break;
    }
  }
} // namespace scenes
