#pragma once

// The exact motion of the hanging chain, to compare the solvers against. The chain starts level and
// never leaves its plane, so link i is one angle t_i from level and the joints can't open by
// construction: no constraint, no iterations. Lagrange's equations for links of 1 m,
//
//   sum_j M_ij cos( t_i - t_j ) t_j'' = -sum_j M_ij sin( t_i - t_j ) t_j'^2 - G_i cos( t_i )
//
// solved by Cholesky and stepped by RK4 at a step small enough that halving it changes nothing
// that is compared (the "truth" scene prints that check). The chain may branch: M_ij is 0 between
// two links neither of which hangs from the other.

#include <cmath>

#include "world.h"

namespace solver {

  const uint32 truth_links_most = 32;
  const uint32 truth_anchor     = 0xffffffffu; // the parent of a link that hangs from the anchor

  // Links of 1 m hanging from an anchor, each from the far end of the one before it or of another
  // earlier link.
  struct chain_shape {
    const char *name; // nullptr for a chain without branches
    uint32      links;
    uint32      length;                   // links from the anchor to the farthest end
    uint32      parent[truth_links_most]; // an earlier link, or truth_anchor
    uint32      depth[truth_links_most];  // links from the anchor to its far end
    fp64        angle[truth_links_most];  // from level at the start
    fp64        heavy;                    // the last link's density against the others'
  };

  // Adds `count` links in a row, the first hanging from `parent`. Returns the last.
  inline uint32 add_links( chain_shape &c, uint32 parent, uint32 count, fp64 angle ) {
    for( uint32 i = 0; i < count; ++i ) {
      const uint32 k = c.links++;
      c.parent[k]    = parent;
      c.depth[k]     = parent == truth_anchor ? 1 : c.depth[parent] + 1;
      c.angle[k]     = angle;
      c.length       = c.depth[k] > c.length ? c.depth[k] : c.length;
      parent         = k;
    }
    return parent;
  }

  struct truth_state {
    fp64 angle[truth_links_most], speed[truth_links_most];
  };

  struct truth_chain {
    uint32      links;
    uint32      parent[truth_links_most];
    fp64        mass[truth_links_most];
    fp64        turning[truth_links_most];                    // inertia about the centre
    fp64        coupling[truth_links_most][truth_links_most]; // M
    fp64        weight[truth_links_most];                     // G
    truth_state now;
  };

  // Fills in M and G from the links' masses, their inertias about their centres and what each
  // hangs from (nullptr: the one before).
  inline truth_chain make_truth_chain(
    const fp64 *mass, const fp64 *turning, const uint32 *parent, uint32 links, fp64 gravity,
    fp64 angle
  ) {
    truth_chain c                        = {};
    fp64        beyond[truth_links_most] = {}; // the mass hanging from each
    c.links                              = links;
    for( uint32 i = 0; i < links; ++i ) {
      c.parent[i] = parent != nullptr ? parent[i] : i > 0 ? i - 1 : truth_anchor;
      for( uint32 j = c.parent[i]; j != truth_anchor; j = c.parent[j] ) {
        beyond[j] += mass[i];
      }
    }
    for( uint32 i = 0; i < links; ++i ) {
      c.mass[i]        = mass[i];
      c.turning[i]     = turning[i];
      c.coupling[i][i] = turning[i] + 0.25 * mass[i] + beyond[i];
      c.weight[i]      = gravity * ( 0.5 * mass[i] + beyond[i] );
      for( uint32 j = c.parent[i]; j != truth_anchor; j = c.parent[j] ) {
        c.coupling[i][j] = c.coupling[j][i] = 0.5 * mass[i] + beyond[i];
      }
      c.now.angle[i] = angle;
    }
    return c;
  }

  // The links are the world's bodies from `first` on, 1 m each with their centres in the middle.
  inline truth_chain make_truth_chain(
    const world &w, uint32 first, const uint32 *parent, uint32 links, fp64 angle
  ) {
    fp64       mass[truth_links_most], turning[truth_links_most];
    const vec3 z( 0, 0, 1 );
    for( uint32 i = 0; i < links; ++i ) {
      mass[i]    = 1 / w.bodies[first + i].inverse_mass;
      turning[i] = dot( z, w.bodies[first + i].inertia_local * z );
    }
    return make_truth_chain( mass, turning, parent, links, -w.gravity.y, angle );
  }

  // The state's rate of change: the speeds, and the accelerations from the equations above.
  inline truth_state truth_rate( const truth_chain &c, const truth_state &s ) {
    const uint32 n = c.links;
    fp64         a[truth_links_most][truth_links_most], co[truth_links_most], si[truth_links_most];
    truth_state  d = {};
    for( uint32 i = 0; i < n; ++i ) {
      co[i] = std::cos( s.angle[i] );
      si[i] = std::sin( s.angle[i] );
    }
    for( uint32 i = 0; i < n; ++i ) {
      fp64 b = -c.weight[i] * co[i];
      for( uint32 j = 0; j < n; ++j ) {
        b -= c.coupling[i][j] * ( si[i] * co[j] - co[i] * si[j] ) * s.speed[j] * s.speed[j];
        a[i][j] = c.coupling[i][j] * ( co[i] * co[j] + si[i] * si[j] );
      }
      d.angle[i] = s.speed[i];
      d.speed[i] = b;
    }
    for( uint32 i = 0; i < n; ++i ) {
      for( uint32 j = 0; j <= i; ++j ) {
        fp64 v = a[i][j];
        for( uint32 k = 0; k < j; ++k ) {
          v -= a[i][k] * a[j][k];
        }
        a[i][j] = i == j ? std::sqrt( v ) : v / a[j][j];
      }
    }
    for( uint32 i = 0; i < n; ++i ) {
      for( uint32 k = 0; k < i; ++k ) {
        d.speed[i] -= a[i][k] * d.speed[k];
      }
      d.speed[i] /= a[i][i];
    }
    for( uint32 i = n; i-- > 0; ) {
      for( uint32 k = i + 1; k < n; ++k ) {
        d.speed[i] -= a[k][i] * d.speed[k];
      }
      d.speed[i] /= a[i][i];
    }
    return d;
  }

  inline truth_state truth_moved( const truth_chain &c, const truth_state &d, fp64 h ) {
    truth_state s = c.now;
    for( uint32 i = 0; i < c.links; ++i ) {
      s.angle[i] += h * d.angle[i];
      s.speed[i] += h * d.speed[i];
    }
    return s;
  }

  // One step of RK4.
  inline void step_truth( truth_chain &c, fp64 h ) {
    const truth_state k1 = truth_rate( c, c.now );
    const truth_state k2 = truth_rate( c, truth_moved( c, k1, h / 2 ) );
    const truth_state k3 = truth_rate( c, truth_moved( c, k2, h / 2 ) );
    const truth_state k4 = truth_rate( c, truth_moved( c, k3, h ) );
    for( uint32 i = 0; i < c.links; ++i ) {
      c.now.angle[i] += h / 6 * ( k1.angle[i] + 2 * k2.angle[i] + 2 * k3.angle[i] + k4.angle[i] );
      c.now.speed[i] += h / 6 * ( k1.speed[i] + 2 * k2.speed[i] + 2 * k3.speed[i] + k4.speed[i] );
    }
  }

  // A chain at one moment, from either side: each link's centre against the anchor, its angle from
  // level (a line's: it may be half a turn round), and the
  // energies in J (potential against the anchor's height). Swing is the kinetic energy of the whole
  // chain's centre of mass, the rest of the kinetic energy being the links' motion against it.
  struct chain_frame {
    vec3 centre[truth_links_most];
    fp64 angle[truth_links_most];
    fp64 kinetic, swing, potential;
  };

  inline chain_frame frame_of( const truth_chain &c, fp64 gravity ) {
    chain_frame f = {};
    vec3        ends[truth_links_most], end_speeds[truth_links_most], momentum( 0, 0, 0 );
    fp64        total = 0;
    for( uint32 i = 0; i < c.links; ++i ) {
      const uint32 up        = c.parent[i];
      const vec3   end       = up == truth_anchor ? vec3( 0, 0, 0 ) : ends[up];
      const vec3   end_speed = up == truth_anchor ? vec3( 0, 0, 0 ) : end_speeds[up];
      const vec3   along( std::cos( c.now.angle[i] ), std::sin( c.now.angle[i] ), 0 );
      const vec3   turn = vec3( -along.y, along.x, 0 ) * c.now.speed[i];
      const vec3   v    = end_speed + turn * 0.5;
      f.centre[i]       = end + along * 0.5;
      f.angle[i]        = c.now.angle[i];
      f.potential += c.mass[i] * gravity * f.centre[i].y;
      momentum      = momentum + v * c.mass[i];
      ends[i]       = end + along;
      end_speeds[i] = end_speed + turn;
      total += c.mass[i];
      for( uint32 j = 0; j < c.links; ++j ) {
        f.kinetic += 0.5 * c.coupling[i][j] * std::cos( c.now.angle[i] - c.now.angle[j] ) *
                     c.now.speed[i] * c.now.speed[j];
      }
    }
    f.swing = 0.5 * dot( momentum, momentum ) / total;
    return f;
  }

  inline chain_frame frame_of( const world &w, uint32 anchor, uint32 links ) {
    chain_frame f = {};
    vec3        momentum( 0, 0, 0 );
    fp64        total = 0;
    for( uint32 i = 0; i < links; ++i ) {
      const body &b  = w.bodies[anchor + 1 + i];
      const fp64  m  = 1 / b.inverse_mass;
      const vec3  wl = rotate( b.angular_velocity, conj( b.rotation ) );
      f.centre[i]    = b.position - w.bodies[anchor].position;
      // a capsule lies along its own y
      const vec3 along = rotate( vec3( 0, 1, 0 ), b.rotation );
      f.angle[i]       = std::atan2( along.y, along.x );
      f.kinetic += 0.5 * m * dot( b.velocity, b.velocity ) + 0.5 * dot( wl, b.inertia_local * wl );
      f.potential -= m * dot( w.gravity, f.centre[i] );
      momentum = momentum + b.velocity * m;
      total += m;
    }
    f.swing = 0.5 * dot( momentum, momentum ) / total;
    return f;
  }

  // ---- Checks of the exact motion against known results ----

  // One bar released level: its period over 4 sqrt( I / ( m g d ) ) K( 1/2 ), K the complete
  // elliptic integral. 1 is right.
  inline fp64 check_period( fp64 h ) {
    const fp64  mass = 1, turning = 1 / 12.0, gravity = 10;
    truth_chain c   = make_truth_chain( &mass, &turning, nullptr, 1, gravity, 0 );
    const fp64  law = 4 * std::sqrt( ( 1 / 3.0 ) / ( gravity * 0.5 ) ) * 1.8540746773013719;
    // it passes straight down once each half period, first after a quarter; 21 passes
    const fp64 down = -3.14159265358979323846 / 2;
    fp64       time = 0, first = 0, last = 0;
    int        passes = 0;
    while( passes < 21 ) {
      const fp64 before = c.now.angle[0] - down;
      step_truth( c, h );
      time += h;
      const fp64 after = c.now.angle[0] - down;
      if( ( before > 0 ) != ( after > 0 ) ) {
        last  = time - h + h * before / ( before - after );
        first = passes == 0 ? last : first;
        ++passes;
      }
    }
    return ( last - first ) / 10 / law;
  }

  // Two thin bars released level: their angular accelerations over the textbook's -9/7 g and
  // 3/7 g. 1 is right.
  inline vec3 check_release() {
    const fp64        mass[2] = { 1, 1 }, turning[2] = { 1 / 12.0, 1 / 12.0 }, gravity = 10;
    const truth_chain c = make_truth_chain( mass, turning, nullptr, 2, gravity, 0 );
    const truth_state d = truth_rate( c, c.now );
    return vec3( d.speed[0] / ( -9 * gravity / 7 ), d.speed[1] / ( 3 * gravity / 7 ), 0 );
  }

  // Bessel's J0 by its series.
  inline fp64 bessel_j0( fp64 x ) {
    fp64 term = 1, sum = 1;
    for( int k = 1; k < 30; ++k ) {
      term *= -x * x / ( 4.0 * k * k );
      sum += term;
    }
    return sum;
  }

  // A hanging chain of thin bars released in the slowest shape of Bernoulli's hanging rope, x( s )
  // = J0( 2.4048 sqrt( s / L ) ) from the free end, very small: its frequency over the rope's
  // 1.2024 sqrt( g / L ). Goes to 1 as the links grow in number.
  inline fp64 check_rope( uint32 links, fp64 h ) {
    const fp64 zero = 2.404825557695773, gravity = 10, pi = 3.14159265358979323846;
    fp64       mass[truth_links_most], turning[truth_links_most];
    for( uint32 i = 0; i < links; ++i ) {
      mass[i]    = 1;
      turning[i] = 1 / 12.0;
    }
    truth_chain c = make_truth_chain( mass, turning, nullptr, links, gravity, 0 );
    for( uint32 i = 0; i < links; ++i ) {
      const fp64 top    = bessel_j0( zero * std::sqrt( fp64( links - i ) / links ) );
      const fp64 bottom = bessel_j0( zero * std::sqrt( fp64( links - i - 1 ) / links ) );
      c.now.angle[i]    = -pi / 2 + 1e-5 * ( bottom - top );
    }
    fp64 time = 0, first = 0, last = 0;
    int  passes = 0;
    while( passes < 21 ) {
      fp64 before = 0, after = 0;
      for( uint32 i = 0; i < links; ++i ) {
        before += c.now.angle[i] + pi / 2;
      }
      step_truth( c, h );
      time += h;
      for( uint32 i = 0; i < links; ++i ) {
        after += c.now.angle[i] + pi / 2;
      }
      if( ( before > 0 ) != ( after > 0 ) ) {
        last  = time - h + h * before / ( before - after );
        first = passes == 0 ? last : first;
        ++passes;
      }
    }
    return 2 * pi * 10 / ( last - first ) / ( zero / 2 * std::sqrt( gravity / links ) );
  }

  // The energy (x) and angular momentum about the anchor (y), summed link by link from their
  // centres' positions and velocities, without M.
  inline vec3 kept_of( const truth_chain &c, fp64 gravity ) {
    vec3 ends[truth_links_most], end_speeds[truth_links_most], kept( 0, 0, 0 );
    for( uint32 i = 0; i < c.links; ++i ) {
      const uint32 up        = c.parent[i];
      const vec3   end       = up == truth_anchor ? vec3( 0, 0, 0 ) : ends[up];
      const vec3   end_speed = up == truth_anchor ? vec3( 0, 0, 0 ) : end_speeds[up];
      const vec3   along( std::cos( c.now.angle[i] ), std::sin( c.now.angle[i] ), 0 );
      const vec3   turn = vec3( -along.y, along.x, 0 ) * c.now.speed[i];
      const vec3   p = end + along * 0.5, v = end_speed + turn * 0.5;
      const fp64   w = c.now.speed[i];
      kept.x +=
        0.5 * c.mass[i] * dot( v, v ) + 0.5 * c.turning[i] * w * w + c.mass[i] * gravity * p.y;
      kept.y += c.mass[i] * ( p.x * v.y - p.y * v.x ) + c.turning[i] * w;
      ends[i]       = end + along;
      end_speeds[i] = end_speed + turn;
    }
    return kept;
  }

  // Links of different masses thrown at different speeds without gravity, for 10 s: how far the
  // energy (x) and the angular momentum (y) move, as shares of what they were. 0 is right. Two
  // links have only these two degrees of freedom, so nothing else is left to be wrong there.
  inline vec3 check_kept( uint32 links, const uint32 *parent, fp64 h ) {
    fp64 mass[truth_links_most], turning[truth_links_most];
    for( uint32 i = 0; i < links; ++i ) {
      mass[i]    = 1 + i % 3;
      turning[i] = mass[i] / 12;
    }
    truth_chain c = make_truth_chain( mass, turning, parent, links, 0, 0 );
    for( uint32 i = 0; i < links; ++i ) {
      c.now.angle[i] = 0.7 * i;
      c.now.speed[i] = i % 2 == 0 ? 3 : -1;
    }
    const vec3 start = kept_of( c, 0 );
    vec3       worst( 0, 0, 0 );
    for( uint32 i = 0; i < uint32( 10 / h + 0.5 ); ++i ) {
      step_truth( c, h );
      const vec3 now = kept_of( c, 0 );
      worst.x        = std::fmax( worst.x, std::fabs( now.x / start.x - 1 ) );
      worst.y        = std::fmax( worst.y, std::fabs( now.y / start.y - 1 ) );
    }
    return worst;
  }

  // Two links with two equal branches of three, side by side: the exact motion must be that of a
  // chain of five whose last three are twice as heavy. The largest angle between them over 2 s
  // from level, in radians. 0 is right.
  inline fp64 check_twins( fp64 h ) {
    const uint32 parent[8] = { truth_anchor, 0, 1, 2, 3, 1, 5, 6 };
    const fp64   one = 1 / 12.0, two = 2 / 12.0, gravity = 10;
    const fp64   mass[8] = { 1, 1, 1, 1, 1, 1, 1, 1 }, chain_mass[5] = { 1, 1, 2, 2, 2 };
    const fp64   turning[8]       = { one, one, one, one, one, one, one, one };
    const fp64   chain_turning[5] = { one, one, two, two, two };
    truth_chain  twins            = make_truth_chain( mass, turning, parent, 8, gravity, 0 );
    truth_chain  chain = make_truth_chain( chain_mass, chain_turning, nullptr, 5, gravity, 0 );
    fp64         worst = 0;
    for( uint32 k = 0; k < uint32( 2 / h + 0.5 ); ++k ) {
      step_truth( twins, h );
      step_truth( chain, h );
      for( uint32 i = 0; i < 8; ++i ) {
        const fp64 off = twins.now.angle[i] - chain.now.angle[i < 5 ? i : i - 3];
        worst          = std::fmax( worst, std::fabs( off ) );
      }
    }
    return worst;
  }
} // namespace solver
