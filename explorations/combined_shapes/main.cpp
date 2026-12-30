// Several convex parts in one body: how their poses, masses and boxes fit together, and how to
// find which parts of two of them may touch (combined.h).
//
//   check   the mass of a cut cube against the whole one's, a part taken away in motion, and that
//           no search misses parts that touch
//   one     one convex shape against a combined one: the search, and the contacts it leaves
//   two     two combined shapes
//   world   the box round one in the world: how large, and how long it takes
//   make    making one, step by step
//
// Without a name it does all of them.

#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"
#include "combined.h"

using namespace combined;

namespace {
  // the exploration's own, not the library's of the same names
  using combined::combined_shape;
  using combined::part_pair;
  const vec3 no_move( 0, 0, 0 );
  const quat upright = quat::identity();
  const fp64 slack   = 0.01;

  vec3 in_box( xor_shift::Rng32 &rng ) {
    return vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
  }
  vec3 in_ball( xor_shift::Rng32 &rng ) {
    for( ;; ) {
      const vec3 p = in_box( rng );
      if( dot( p, p ) <= 1 && dot( p, p ) > 1e-6 ) {
        return p;
      }
    }
  }
  quat any_turn( xor_shift::Rng32 &rng ) {
    for( ;; ) {
      const quat q(
        rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 )
      );
      const fp64 l = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
      if( l > 1e-3 && l <= 1 ) {
        return norm( q );
      }
    }
  }

  // ---- What is combined ----

  struct part_list {
    shape *parts;
    uint32 count;
  };

  // A cube of side 2 broken into cells round random points, which fill it: what breaking gives.
  part_list make_rubble( uint32 count, mem::arena_ref out, mem::arena_ref scratch ) {
    xor_shift::Rng32 rng( 7 + count );
    const shape      cube   = make_box( no_move, upright, vec3( 1, 1, 1 ) );
    part_list        l      = { out.push_array<shape>( count ), count };
    vec3            *points = scratch.push_array<vec3>( count );
    hull_plane      *planes = scratch.push_array<hull_plane>( count );
    for( uint32 i = 0; i < count; ++i ) {
      points[i] = in_box( rng );
    }
    for( uint32 i = 0; i < count; ++i ) {
      uint32 n = 0;
      for( uint32 j = 0; j < count; ++j ) {
        if( j != i ) {
          const vec3 way = norm( points[j] - points[i] );
          planes[n++]    = { way, dot( way, ( points[i] + points[j] ) * 0.5 ) };
        }
      }
      l.parts[i] = clip_shape( cube, planes, n, out, scratch ).placed;
    }
    return l;
  }

  // A bowl: tiles over the lower half of a ball of radius 1.
  part_list make_bowl( uint32 count, mem::arena_ref out ) {
    part_list  l    = { out.push_array<shape>( count ), count };
    const fp64 side = 0.55 * std::sqrt( 6.283185307179586 / count );
    for( uint32 i = 0; i < count; ++i ) {
      const fp64 y = -( i + 0.5 ) / count, r = std::sqrt( 1 - y * y ), a = 2.399963229728653 * i;
      const vec3 way( r * std::cos( a ), y, r * std::sin( a ) );
      const vec3 axis = cross( vec3( 0, 1, 0 ), way );
      const quat turn = norm( quat( axis.x, axis.y, axis.z, 1 + way.y ) ); // y to way
      l.parts[i]      = make_box( way, turn, vec3( side, 0.05, side ) );
    }
    return l;
  }

  part_list make_ell( mem::arena_ref out ) {
    part_list l = { out.push_array<shape>( 2 ), 2 };
    l.parts[0]  = make_box( vec3( 0, 0.25, 0 ), upright, vec3( 1, 0.25, 0.25 ) );
    l.parts[1]  = make_box( vec3( -0.75, 1, 0 ), upright, vec3( 0.25, 0.5, 0.25 ) );
    return l;
  }

  part_list make_table( mem::arena_ref out ) {
    part_list l = { out.push_array<shape>( 5 ), 5 };
    l.parts[0]  = make_box( vec3( 0, 1, 0 ), upright, vec3( 1, 0.05, 0.6 ) );
    for( uint32 i = 0; i < 4; ++i ) {
      const vec3 at( i & 1 ? 0.9 : -0.9, 0.475, i & 2 ? 0.5 : -0.5 );
      l.parts[1 + i] = make_box( at, upright, vec3( 0.05, 0.475, 0.05 ) );
    }
    return l;
  }

  constexpr int kinds = 10;
  struct made {
    char           name[16];
    combined_shape shape;
    combined_mass  mass;
    part_list      given;
  };
  made make_kind( int kind, mem::arena_ref out, mem::arena_ref scratch ) {
    const uint32 counts[kinds] = { 2, 5, 8, 32, 128, 512, 8, 32, 128, 512 };
    const uint32 count         = counts[kind];
    made         m;
    const char  *what = kind == 0 ? "L" : kind == 1 ? "table" : kind < 6 ? "rubble" : "bowl";
    std::snprintf( m.name, sizeof( m.name ), "%s %u", what, count );
    m.given         = kind == 0 ? make_ell( out ) :
                      kind == 1 ? make_table( out ) :
                      kind < 6  ? make_rubble( count, out, scratch ) :
                                  make_bowl( count, out );
    fp64 *densities = scratch.push_array<fp64>( count );
    for( uint32 i = 0; i < count; ++i ) {
      densities[i] = 1000;
    }
    m.mass  = mass_of( m.given.parts, densities, count, scratch );
    m.shape = combine( m.given.parts, count, m.mass.centre, out, scratch );
    return m;
  }

  // ---- Where the others are ----

  constexpr uint32 most_parts = 520;
  // Large enough for every pair of parts of two that are measured.
  struct lists {
    part_pair *pairs;
    uint32    *found, *spare;
  };
  lists make_lists( mem::arena_ref out ) {
    return lists{
      out.push_array<part_pair>( most_parts * most_parts ), out.push_array<uint32>( most_parts ),
      out.push_array<uint32>( 2 * most_parts )
    };
  }

  bool parts_touch( const shape &a, const shape &b, mem::arena_ref scratch ) {
    return convex_contact( a, b, scratch ).status != contact_separated;
  }

  bool one_touches( const combined_shape &c, const shape &s, const lists &l, mem::arena_ref x ) {
    const uint32 n = find_parts( c, s, 0, search_tree, l.found );
    for( uint32 i = 0; i < n; ++i ) {
      if( parts_touch( c.parts[l.found[i]], s, x ) ) {
        return true;
      }
    }
    return false;
  }

  bool two_touch(
    const combined_shape &a, const combined_shape &b, const pose &p, const lists &l,
    mem::arena_ref x
  ) {
    const uint32 n = find_pairs( a, b, p, 0, pair_tree_back, l.pairs, l.spare );
    for( uint32 i = 0; i < n; ++i ) {
      if( parts_touch( a.parts[l.pairs[i].a], placed( p, b.parts[l.pairs[i].b] ), x ) ) {
        return true;
      }
    }
    return false;
  }

  // Comes in from far away along `way` until it just touches; `touches` tells whether it does at a
  // place. Where it never does it ends up at 0.
  template <class F> fp64 come_in( fp64 far, F touches ) {
    fp64       out = far, in = far;
    const fp64 step = 0.05;
    while( in > 0 && !touches( in ) ) {
      out = in;
      in -= step;
    }
    for( int i = 0; i < 8; ++i ) {
      const fp64 mid = ( in + out ) / 2;
      if( touches( mid ) ) {
        in = mid;
      } else {
        out = mid;
      }
    }
    return in;
  }

  // ---- Timing ----

  fp64 now() { return fp64( os::ticks() ) * os::tick_seconds(); }

  // The least of several runs, ns for each of `sets`.
  template <class F> fp64 best_of( int sets, F work ) {
    fp64 best = DBL_MAX, all = 0;
    for( int r = 0; r < 200 && ( r < 5 || all < 0.02 ); ++r ) {
      const fp64 t0 = now();
      for( int i = 0; i < sets; ++i ) {
        work( i );
      }
      const fp64 t = now() - t0;
      best         = t < best ? t : best;
      all += t;
    }
    return 1e9 * best / sets;
  }

  // ---- check ----

  bool failed = false;
  void check( bool ok, const char *what ) {
    std::printf( "  %-4s %s\n", ok ? "ok" : "BAD", what );
    failed = failed || !ok;
  }
  fp64 largest( const mat3 &m ) {
    fp64 most = 0;
    for( int r = 0; r < 3; ++r ) {
      for( int c = 0; c < 3; ++c ) {
        most = std::fmax( most, std::fabs( m( r, c ) ) );
      }
    }
    return most;
  }

  void check_mass( mem::arena_ref out, mem::arena_ref x ) {
    std::printf( "\nmass and motion\n" );
    const made            rubble = make_kind( 4, out, x );
    const mass_properties cube =
      shape_mass_properties( make_box( no_move, upright, vec3( 1, 1, 1 ) ), x );
    const mat3 apart = rubble.mass.inertia - cube.inertia * 1000.0;
    std::printf(
      "  a cube in 128 parts: mass off by %.1e, centre by %.1e, inertia by %.1e\n",
      std::fabs( rubble.mass.mass / 8000 - 1 ), len( rubble.mass.centre ),
      largest( apart ) / largest( cube.inertia * 1000.0 )
    );
    check(
      std::fabs( rubble.mass.mass / 8000 - 1 ) < 1e-9 && len( rubble.mass.centre ) < 1e-9 &&
        largest( apart ) < 1e-9 * largest( cube.inertia * 1000.0 ),
      "as the whole cube's"
    );
    const made ell = make_kind( 0, out, x );
    check(
      len( ell.mass.centre - vec3( -0.25, 0.5, 0 ) ) < 1e-12 &&
        std::fabs( ell.mass.mass - 750 ) < 1e-9,
      "an L's centre and mass as worked out by hand"
    );

    // A third of a spinning cube breaks off. What stays and what goes are combined shapes of their
    // own. Nothing may jump, and nothing of the motion may be lost.
    xor_shift::Rng32      rng( 11 );
    const pose            p = { vec3( 3, -2, 5 ), any_turn( rng ) };
    const vec3            v( 1, 2, -3 ), w( 4, -1, 2 );
    const combined_shape &c = rubble.shape;
    shape *half[2]          = { x.push_array<shape>( c.count ), x.push_array<shape>( c.count ) };
    uint32 many[2]          = { 0, 0 };
    for( uint32 i = 0; i < c.count; ++i ) {
      const int side           = c.parts[i].position.x > 0.3 ? 1 : 0;
      half[side][many[side]++] = c.parts[i];
    }
    fp64 *densities = x.push_array<fp64>( c.count );
    for( uint32 i = 0; i < c.count; ++i ) {
      densities[i] = 1000;
    }
    const mat3 turn = mat3( p.rotation );
    vec3       push = no_move, spin = no_move;
    fp64       jump = 0;
    for( int side = 0; side < 2; ++side ) {
      const combined_mass  m   = mass_of( half[side], densities, many[side], x );
      const combined_shape s   = combine( half[side], many[side], m.centre, out, x );
      const vec3           arm = rotate( m.centre, p.rotation );
      const pose           q   = { p.position + arm, p.rotation }; // where its own centre is
      const vec3           u   = v + cross( w, arm );              // and how that moves
      for( uint32 i = 0; i < s.count; ++i ) {
        const vec3 before = placed( p, half[side][i] ).position;
        jump              = std::fmax( jump, len( placed( q, s.parts[i] ).position - before ) );
      }
      push += u * m.mass;
      spin += cross( q.position, u * m.mass ) + turn * ( m.inertia * ( transpose( turn ) * w ) );
    }
    const mat3 &I           = rubble.mass.inertia;
    const vec3  push_before = v * rubble.mass.mass;
    // the cube's own centre is off by rounding only
    const vec3 spin_before =
      cross( p.position, push_before ) + turn * ( I * ( transpose( turn ) * w ) );
    std::printf(
      "  broken in two (%u and %u parts): parts jump %.1e m, momentum off by %.1e, spin by %.1e\n",
      many[0], many[1], jump, len( push - push_before ) / len( push_before ),
      len( spin - spin_before ) / len( spin_before )
    );
    check(
      jump < 1e-12 && len( push - push_before ) < 1e-9 * len( push_before ) &&
        len( spin - spin_before ) < 1e-9 * len( spin_before ),
      "nothing jumps and no motion is lost"
    );
  }

  bool has( const uint32 *found, uint32 n, uint32 i ) {
    for( uint32 k = 0; k < n; ++k ) {
      if( found[k] == i ) {
        return true;
      }
    }
    return false;
  }

  void check_searches( const lists &l, mem::arena_ref out, mem::arena_ref x ) {
    std::printf( "\nparts that touch and aren't found, of 2,000 poses each\n" );
    uint32 touching = 0, missed_one = 0, missed_two = 0, unlike = 0, twice = 0;
    for( int kind = 0; kind < kinds; ++kind ) {
      const usize mark = out.pos(), mx = x.pos();
      const made  m = make_kind( kind, out, x );
      {
        const combined_shape &c = m.shape;
        xor_shift::Rng32      rng( 5 );
        part_pair            *other = out.push_array<part_pair>( c.count * c.count );
        uint8                *seen  = out.push_array<uint8>( c.count * c.count );
        for( int i = 0; i < 2000; ++i ) {
          const pose  p = { in_box( rng ) * 1.5, any_turn( rng ) };
          const shape s = placed( p, make_box( no_move, upright, vec3( 0.3, 0.2, 0.1 ) ) );
          for( int how = 0; how < search_kinds; ++how ) {
            const uint32 n = find_parts( c, s, slack, search_kind( how ), l.found );
            for( uint32 a = 0; a < c.count; ++a ) {
              if( how == 0 || !has( l.found, n, a ) ) {
                const bool touch = parts_touch( c.parts[a], s, x );
                touching += touch && how == 0;
                missed_one += touch && !has( l.found, n, a );
              }
            }
          }
          // fewer of the large ones, whose every pair takes long
          if( i % ( c.count <= 32 ? 10 : c.count ) != 0 ) {
            continue;
          }
          const uint32 all = find_pairs( c, c, p, slack, pair_each, l.pairs, l.spare );
          for( int how = 0; how < pair_kinds; ++how ) {
            const uint32 n = find_pairs( c, c, p, slack, pair_kind( how ), other, l.spare );
            std::memset( seen, 0, c.count * c.count );
            for( uint32 k = 0; k < n; ++k ) {
              uint8 &is = seen[other[k].a * c.count + other[k].b];
              twice += is;
              is = 1;
            }
            // those that go through every part by the same boxes find the same pairs
            unlike += ( how == pair_list || how == pair_tree ) && n < all;
            for( uint32 a = 0; a < c.count; ++a ) {
              for( uint32 b = 0; b < c.count; ++b ) {
                if( seen[a * c.count + b] == 0 ) {
                  missed_two += parts_touch( c.parts[a], placed( p, c.parts[b] ), x );
                }
              }
            }
          }
        }
      }
      out.pop( out.pos() - mark );
      x.pop( x.pos() - mx );
    }
    std::printf( "  %u parts touched the box\n", touching );
    check( missed_one == 0, "one convex shape: every search finds them all" );
    check( missed_two == 0, "two combined shapes: every search finds them all" );
    check( unlike == 0 && twice == 0, "none finds fewer than its boxes say, or a pair twice" );
  }

  // ---- one ----

  void time_one( const lists &l, mem::arena_ref out, mem::arena_ref x ) {
    constexpr int sets = 512;
    std::printf(
      "\none convex shape that just touches a combined one: ns for a search, the parts it leaves,\n"
      "of them really touching, and ns for contact() on those that the boxes left\n"
      "in one frame and in both. `two`: also the search in both frames.\n"
      "%-11s %-6s | %6s %6s %6s %6s %6s %6s | %6s %6s %6s %6s | %8s %8s\n",
      "combined", "with", "each", "balls", "list", "tree", "list2", "tree2", "balls", "one", "both",
      "touch", "contacts", "after 2"
    );
    for( int kind = 0; kind < kinds; ++kind ) {
      const usize           mark = out.pos(), mx = x.pos();
      const made            m = make_kind( kind, out, x );
      const combined_shape &c = m.shape;
      for( int with = 0; with < 2; ++with ) {
        // a small box anywhere on it, or a floor that it lies on
        xor_shift::Rng32 rng( 3 );
        shape           *at = out.push_array<shape>( sets );
        for( int i = 0; i < sets; ++i ) {
          const quat turn = any_turn( rng );
          const vec3 way  = norm( in_ball( rng ) );
          const vec3 half = with == 0 ? vec3( 0.2, 0.1, 0.15 ) : vec3( 20, 1, 20 );
          const vec3 side = with == 0 ? in_ball( rng ) * 0.5 : no_move;
          // the floor below, turned with it as seen from the combined shape
          const vec3  down = with == 0 ? way : rotate( vec3( 0, -1, 0 ), turn );
          const shape s    = make_box( no_move, turn, half );
          const fp64  t    = come_in( c.bound + ( with == 0 ? 0.8 : 1 ), [&]( fp64 d ) {
            shape moved    = s;
            moved.position = down * d + side;
            return one_touches( c, moved, l, x );
          } );
          at[i]            = s;
          at[i].position   = down * t + side;
        }
        fp64 ns[search_kinds], left[search_kinds];
        for( int how = 0; how < search_kinds; ++how ) {
          uint32 sink = 0;
          ns[how]     = best_of( sets, [&]( int i ) {
            sink += find_parts( c, at[i], slack, search_kind( how ), l.found );
          } );
          keep_value( sink );
          left[how] = 0;
          for( int i = 0; i < sets; ++i ) {
            left[how] += fp64( find_parts( c, at[i], slack, search_kind( how ), l.found ) ) / sets;
          }
        }
        uint32 touch = 0;
        for( int i = 0; i < sets; ++i ) {
          const uint32 n = find_parts( c, at[i], slack, search_tree, l.found );
          for( uint32 k = 0; k < n; ++k ) {
            touch += parts_touch( c.parts[l.found[k]], at[i], x );
          }
        }
        fp64 whole[2];
        for( int two = 0; two < 2; ++two ) {
          const search_kind how = two ? search_tree_two : search_tree;
          whole[two]            = best_of( sets, [&]( int i ) {
            uint32       hits = 0;
            const uint32 n    = find_parts( c, at[i], slack, how, l.found );
            for( uint32 k = 0; k < n; ++k ) {
              hits += parts_touch( c.parts[l.found[k]], at[i], x );
            }
            keep_value( hits );
          } );
        }
        std::printf(
          "%-11s %-6s | %6.0f %6.0f %6.0f %6.0f %6.0f %6.0f | %6.1f %6.1f %6.1f %6.1f | %8.0f "
          "%8.0f\n",
          m.name, with == 0 ? "box" : "floor", ns[0], ns[1], ns[2], ns[3], ns[4], ns[5],
          left[search_balls], left[search_tree], left[search_tree_two], fp64( touch ) / sets,
          whole[0] - ns[search_tree], whole[1] - ns[search_tree_two]
        );
      }
      out.pop( out.pos() - mark );
      x.pop( x.pos() - mx );
    }
  }

  // ---- two ----

  void time_two( const lists &l, mem::arena_ref out, mem::arena_ref x ) {
    constexpr int sets = 128;
    std::printf(
      "\ntwo of the same: ns for a search, the pairs it leaves, of them really touching, and ns\n"
      "for contact() on them. `back` first asks which parts of the second the first may slack.\n"
      "%-11s %-6s | %7s %7s %7s %7s %7s %7s %7s | %6s %6s %6s %6s | %8s %8s\n",
      "", "", "each", "list", "tree", "list bk", "tree bk", "both", "bk two", "all", "back", "two",
      "touch", "contacts", "after 2"
    );
    for( int kind = 0; kind < kinds; ++kind ) {
      const usize           mark = out.pos(), mx = x.pos();
      const made            m = make_kind( kind, out, x );
      const combined_shape &c = m.shape;
      pose                  at[2][sets];
      xor_shift::Rng32      rng( 3 );
      for( int i = 0; i < sets; ++i ) {
        const quat turn = any_turn( rng );
        const vec3 way = norm( in_ball( rng ) ), side = in_ball( rng ) * 0.5;
        const fp64 t = come_in( 2 * c.bound + 0.5, [&]( fp64 d ) {
          return two_touch( c, c, pose{ way * d + side, turn }, l, x );
        } );
        at[0][i]     = { way * t + side, turn };
        at[1][i]     = { way * ( t + 0.1 ) + side, turn };
      }
      for( int with = 0; with < 2; ++with ) {
        fp64 ns[pair_kinds], left[pair_kinds];
        for( int how = 0; how < pair_kinds; ++how ) {
          uint32 sink = 0;
          ns[how]     = best_of( sets, [&]( int i ) {
            sink += find_pairs( c, c, at[with][i], slack, pair_kind( how ), l.pairs, l.spare );
          } );
          keep_value( sink );
          left[how] = 0;
          for( int i = 0; i < sets; ++i ) {
            left[how] +=
              fp64( find_pairs( c, c, at[with][i], slack, pair_kind( how ), l.pairs, l.spare ) ) /
              sets;
          }
        }
        uint32 touch = 0;
        fp64   whole[2];
        for( int two = 0; two < 2; ++two ) {
          const pair_kind how = two ? pair_tree_two : pair_tree_back;
          whole[two]          = best_of( sets, [&]( int i ) {
            const pose  &p    = at[with][i];
            uint32       hits = 0;
            const uint32 n    = find_pairs( c, c, p, slack, how, l.pairs, l.spare );
            for( uint32 k = 0; k < n; ++k ) {
              hits += parts_touch( c.parts[l.pairs[k].a], placed( p, c.parts[l.pairs[k].b] ), x );
            }
            touch = i == 0 ? hits : touch + hits;
          } );
        }
        std::printf(
          "%-11s %-6s | %7.0f %7.0f %7.0f %7.0f %7.0f %7.0f %7.0f | %6.1f %6.1f %6.1f %6.1f | "
          "%8.0f "
          "%8.0f\n",
          m.name, with == 0 ? "touch" : "10 cm", ns[0], ns[1], ns[2], ns[3], ns[4], ns[5], ns[6],
          left[pair_each], left[pair_tree_back], left[pair_tree_two], fp64( touch ) / sets,
          whole[0] - ns[pair_tree_back], whole[1] - ns[pair_tree_two]
        );
      }
      out.pop( out.pos() - mark );
      x.pop( x.pos() - mx );
    }
  }

  // ---- world ----

  void time_world( mem::arena_ref out, mem::arena_ref x ) {
    constexpr int sets = 512;
    std::printf(
      "\nthe box in the world: ns, and its volume over the smallest one's, mean and largest of\n"
      "%d turns. By turning the box of all, the root's eight, or asking every part.\n"
      "%-11s | %7s %7s %7s | %13s %13s\n",
      sets, "", "whole", "eight", "parts", "whole", "eight"
    );
    for( int kind = 0; kind < kinds; ++kind ) {
      const usize      mark = out.pos(), mx = x.pos();
      const made       m = make_kind( kind, out, x );
      pose             at[sets];
      xor_shift::Rng32 rng( 3 );
      for( int i = 0; i < sets; ++i ) {
        at[i] = { in_box( rng ) * 10.0, any_turn( rng ) };
      }
      fp64 ns[world_kinds], mean[world_kinds] = { 0, 0, 0 }, most[world_kinds] = { 0, 0, 0 };
      for( int how = 0; how < world_kinds; ++how ) {
        ns[how] = best_of( sets, [&]( int i ) {
          keep_value( world_box( m.shape, at[i], world_kind( how ) ).lower.x );
        } );
        for( int i = 0; i < sets; ++i ) {
          const axis_box b = world_box( m.shape, at[i], world_kind( how ) );
          const axis_box s = world_box( m.shape, at[i], world_parts );
          const vec3     u = b.upper - b.lower, v = s.upper - s.lower;
          const fp64     over = u.x * u.y * u.z / ( v.x * v.y * v.z );
          mean[how] += over / sets;
          most[how] = std::fmax( most[how], over );
        }
      }
      std::printf(
        "%-11s | %7.0f %7.0f %7.0f | %6.2f %6.2f %6.2f %6.2f\n", m.name, ns[0], ns[1], ns[2],
        mean[0], most[0], mean[1], most[1]
      );
      out.pop( out.pos() - mark );
      x.pop( x.pos() - mx );
    }
  }

  // ---- make ----

  void time_make( mem::arena_ref out, mem::arena_ref x ) {
    std::printf(
      "\nmaking one of finished parts, ns: the mass, then all else (boxes, list, balls and tree);\n"
      "and the bytes of the parts, a list and a tree\n%-11s | %8s %8s | %8s %8s %8s\n",
      "", "mass", "the rest", "parts", "list", "tree"
    );
    for( int kind = 0; kind < kinds; ++kind ) {
      const usize mark = out.pos(), mx = x.pos();
      const made  m         = make_kind( kind, out, x );
      fp64       *densities = x.push_array<fp64>( m.shape.count );
      for( uint32 i = 0; i < m.shape.count; ++i ) {
        densities[i] = 1000;
      }
      const fp64 mass = best_of( 16, [&]( int ) {
        keep_value( mass_of( m.given.parts, densities, m.given.count, x ).mass );
      } );
      const fp64 rest = best_of( 16, [&]( int ) {
        const usize mo = out.pos();
        keep_value( combine( m.given.parts, m.given.count, m.mass.centre, out, x ).bound );
        out.pop( out.pos() - mo );
      } );
      std::printf(
        "%-11s | %8.0f %8.0f | %8zu %8zu %8zu\n", m.name, mass, rest,
        m.shape.count * sizeof( shape ), m.shape.rows * sizeof( box_node ),
        m.shape.nodes * sizeof( box_node )
      );
      out.pop( out.pos() - mark );
      x.pop( x.pos() - mx );
    }
  }
} // namespace

int main( int argc, char **argv ) {
  mem::growing_arena out( 1 << 20, 1 << 20, usize( 1 ) << 30 );
  mem::growing_arena x( 1 << 20, 1 << 20, usize( 1 ) << 30 );
  const lists        l     = make_lists( out );
  const auto         asked = [&]( const char *name ) {
    for( int i = 1; i < argc; ++i ) {
      if( std::strcmp( argv[i], name ) == 0 ) {
        return true;
      }
    }
    return argc == 1;
  };
  if( asked( "check" ) ) {
    check_mass( out, x );
    check_searches( l, out, x );
  }
  if( asked( "one" ) ) {
    time_one( l, out, x );
  }
  if( asked( "two" ) ) {
    time_two( l, out, x );
  }
  if( asked( "world" ) ) {
    time_world( out, x );
  }
  if( asked( "make" ) ) {
    time_make( out, x );
  }
  return failed ? 1 : 0;
}
