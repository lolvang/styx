// Structures for the physics layer's pair search, against each other and brute force. See README.md
// for what they are and what came out.
//
// The bodies are boxes that move by a script, as only the search is measured. A body is fixed
// (static or asleep) or moving; a search gives every pair whose boxes meet, but for two fixed ones,
// sorted. Every list is compared with the brute-force one.
//
// Arguments: the scenes to run (tiles, block, gas, sizes, asleep, waking,
// stirred, flying, wear), all without any.
#include "../../src/styx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#if defined( __AVX__ )
#include <immintrin.h>
#endif

using namespace styx;

struct Box {
  fp32 lo[3], hi[3];
};

static bool meet( const Box &a, const Box &b ) {
  return ( a.lo[0] <= b.hi[0] ) & ( b.lo[0] <= a.hi[0] ) & ( a.lo[1] <= b.hi[1] ) &
         ( b.lo[1] <= a.hi[1] ) & ( a.lo[2] <= b.hi[2] ) & ( b.lo[2] <= a.hi[2] );
}
static bool holds( const Box &a, const Box &b ) {
  return ( a.lo[0] <= b.lo[0] ) & ( b.hi[0] <= a.hi[0] ) & ( a.lo[1] <= b.lo[1] ) &
         ( b.hi[1] <= a.hi[1] ) & ( a.lo[2] <= b.lo[2] ) & ( b.hi[2] <= a.hi[2] );
}
static Box joined( const Box &a, const Box &b ) {
  Box r;
  for( uint32 k = 0; k < 3; ++k ) {
    r.lo[k] = a.lo[k] < b.lo[k] ? a.lo[k] : b.lo[k];
    r.hi[k] = a.hi[k] > b.hi[k] ? a.hi[k] : b.hi[k];
  }
  return r;
}
static Box no_box() { return Box{ { 1e30f, 1e30f, 1e30f }, { -1e30f, -1e30f, -1e30f } }; }
static Box grown( const Box &b, fp32 by ) {
  return Box{
    { b.lo[0] - by, b.lo[1] - by, b.lo[2] - by }, { b.hi[0] + by, b.hi[1] + by, b.hi[2] + by }
  };
}
static fp32 area( const Box &b ) { // half of it
  const fp32 x = b.hi[0] - b.lo[0], y = b.hi[1] - b.lo[1], z = b.hi[2] - b.lo[2];
  return x * y + y * z + z * x;
}

// ---- the scenes

struct Scene {
  mem::growing_arena memory;
  uint32             count, awake;
  uint8             *fixed;
  vec3              *home, *at, *half, *velocity;
  Box               *box;
  vec3               lower, upper; // moving bodies turn round here
  fp64               shiver;       // m: bodies at rest move about this much round their place
  uint32             changes;      // stacks that wake each step, and as many that fall asleep
  uint32             stacks[2], *stack[2]; // awake and asleep: the first of its 4 bodies
  uint32            *turned, turned_count; // the bodies that did either in the last move

  explicit Scene( uint32 room )
  : memory( 1 << 20, 1 << 20, usize( 1 ) << 32 ), count( 0 ), awake( 0 ),
    fixed( memory.push_array_zeroed<uint8>( room ) ), home( memory.push_array<vec3>( room ) ),
    at( memory.push_array<vec3>( room ) ), half( memory.push_array<vec3>( room ) ),
    velocity( memory.push_array<vec3>( room ) ), box( memory.push_array<Box>( room ) ),
    lower( -1e9, -1e9, -1e9 ), upper( 1e9, 1e9, 1e9 ), shiver( 0.0002 ), changes( 0 ), stacks(),
    stack(), turned( memory.push_array<uint32>( room ) ), turned_count( 0 ) {
    stack[0] = memory.push_array<uint32>( room );
    stack[1] = memory.push_array<uint32>( room );
  }

  void add( const vec3 &p, const vec3 &h, bool is_fixed, const vec3 &v = vec3( 0, 0, 0 ) ) {
    home[count]     = p;
    at[count]       = p;
    half[count]     = h;
    velocity[count] = v;
    fixed[count]    = is_fixed ? 1 : 0;
    awake += is_fixed ? 0 : 1;
    set_box( count++ );
  }
  void turn( uint32 i ) {
    for( uint32 k = 0; k < turned_count; ++k ) { // twice in one step is as if it never did
      if( turned[k] == i ) {
        turned[k] = turned[--turned_count];
        fixed[i] ^= 1;
        return;
      }
    }
    turned[turned_count++] = i;
    fixed[i] ^= 1;
  }
  // half the reach round it, rounded outwards
  void set_box( uint32 i ) {
    const fp64 p[3] = { at[i].x, at[i].y, at[i].z }, h[3] = { half[i].x, half[i].y, half[i].z };
    for( uint32 k = 0; k < 3; ++k ) {
      box[i].lo[k] = std::nextafter( fp32( p[k] - h[k] - 0.01 ), -1e30f );
      box[i].hi[k] = std::nextafter( fp32( p[k] + h[k] + 0.01 ), 1e30f );
    }
  }
  void move( split_mix::Rng64 &rng ) {
    turned_count = 0;
    for( uint32 c = 0; c < changes; ++c ) {
      const uint32 a = uint32( rng.next() % stacks[0] ), b = uint32( rng.next() % stacks[1] );
      const uint32 rests = stack[0][a], wakes = stack[1][b];
      stack[0][a] = wakes;
      stack[1][b] = rests;
      for( uint32 k = 0; k < 4; ++k ) {
        turn( rests + k );
        turn( wakes + k );
      }
    }
    for( uint32 i = 0; i < count; ++i ) {
      if( fixed[i] ) {
        continue;
      }
      if( dot( velocity[i], velocity[i] ) == 0 ) {
        const fp64 x = rng.drand( -1, 1 ), y = rng.drand( -1, 1 );
        at[i] = home[i] + vec3( x, y, rng.drand( -1, 1 ) ) * shiver;
      } else {
        at[i]   = at[i] + velocity[i] / 60;
        vec3 &v = velocity[i];
        v.x = at[i].x < lower.x ? std::fabs( v.x ) : at[i].x > upper.x ? -std::fabs( v.x ) : v.x;
        v.y = at[i].y < lower.y ? std::fabs( v.y ) : at[i].y > upper.y ? -std::fabs( v.y ) : v.y;
        v.z = at[i].z < lower.z ? std::fabs( v.z ) : at[i].z > upper.z ? -std::fabs( v.z ) : v.z;
      }
      set_box( i );
    }
  }
};

static vec3 random_vec3( split_mix::Rng64 &rng ) {
  const fp64 x = rng.drand( -1, 1 ), y = rng.drand( -1, 1 );
  return vec3( x, y, rng.drand( -1, 1 ) );
}

enum SceneKind {
  scene_tiles,
  scene_block,
  scene_gas,
  scene_sizes,
  scene_asleep,
  scene_waking,
  scene_stirred,
  scene_kinds
};
static const char *scene_name[] = { "tiles",  "block",  "gas",    "sizes",
                                    "asleep", "waking", "stirred" };

static void build( Scene &s, SceneKind kind, uint32 n ) {
  split_mix::Rng64 rng( 7 );
  switch( kind ) {
    // tiles of 20 m with 4 stacked boxes on each, all awake; or 95 % of the stacks asleep; and of
    // those, one stack in 400 changing over each step
    case scene_tiles:
    case scene_asleep:
    case scene_waking: {
      s.changes          = kind == scene_waking ? ( n + 1999 ) / 2000 : 0;
      const uint32 tiles = n / 5, side = uint32( std::ceil( std::sqrt( fp64( tiles ) ) ) );
      for( uint32 t = 0; t < tiles; ++t ) {
        const vec3 p( 20.0 * ( t % side ), 0, 20.0 * ( t / side ) );
        const bool asleep                                   = kind != scene_tiles && t % 20 != 0;
        s.stack[asleep ? 1 : 0][s.stacks[asleep ? 1 : 0]++] = s.count + 1;
        s.add( p - vec3( 0, 0.5, 0 ), vec3( 10, 0.5, 10 ), true );
        for( uint32 k = 0; k < 4; ++k ) {
          s.add( p + vec3( 0, 0.5 + k, 0 ), vec3( 0.5 ), asleep );
        }
      }
    } break;
    // a cube of touching boxes on one ground, at rest or each thrown up to 10 cm about every step
    case scene_block:
    case scene_stirred: {
      s.shiver          = kind == scene_stirred ? 0.1 : s.shiver;
      const uint32 side = uint32( std::cbrt( fp64( n ) ) );
      s.add( vec3( side / 2.0, -1, side / 2.0 ), vec3( side, 0.5, side ), true );
      for( uint32 i = 0; i < side * side * side; ++i ) {
        s.add( vec3( i % side, i / side / side, i / side % side ), vec3( 0.5 ), false );
      }
    } break;
    // everything in the air at up to 17 m/s, about one body in 27 m^3
    case scene_gas: {
      const fp64 side = 3 * std::cbrt( fp64( n ) ) / 2;
      s.lower         = vec3( -side );
      s.upper         = vec3( side );
      for( uint32 i = 0; i < n; ++i ) {
        const vec3 p = random_vec3( rng ) * side;
        s.add( p, vec3( rng.drand( 0.2, 0.8 ) ), false, random_vec3( rng ) * 10 );
      }
    } break;
    // from 5 cm to 200 m, as many of each size: large ones fixed, half the small ones moving
    case scene_sizes: {
      const fp64 side = 4 * std::sqrt( fp64( n ) );
      s.lower         = vec3( -side, 0, -side );
      s.upper         = vec3( side, 20, side );
      for( uint32 i = 0; i < n; ++i ) {
        // sizes above 5 m rare, or everything would meet everything
        const fp64 h = i % 500 == 0 ? std::exp( rng.drand( std::log( 5.0 ), std::log( 100.0 ) ) ) :
                                      std::exp( rng.drand( std::log( 0.025 ), std::log( 2.0 ) ) );
        const vec3 r = random_vec3( rng );
        const bool big = h > 2;
        const vec3 p   = vec3( r.x * side, big ? -h : 10 + 10 * r.y, r.z * side );
        const vec3 v   = random_vec3( rng ) * 3;
        s.add( p, vec3( h ), big || i % 2 == 0, v );
      }
    } break;
    case scene_kinds:
      break;
  }
}

// ---- lists of pairs, a below b, as a << 32 | b

struct Pairs {
  mem::growing_arena arena;
  uint64            *data;
  usize              count, room;
  Pairs() : arena( 1 << 20, 1 << 20, usize( 1 ) << 32 ), count( 0 ), room( usize( 1 ) << 22 ) {
    data = arena.push_array<uint64>( room );
  }
  void add( uint32 a, uint32 b ) {
    if( count == room ) {
      std::printf( "too many pairs\n" );
      std::abort();
    }
    data[count++] = a < b ? uint64( a ) << 32 | b : uint64( b ) << 32 | a;
  }
};
struct as_key {
  uint64 key( uint64 v ) const { return v; }
};
static void sort_pairs( uint64 *data, usize count, mem::arena_ref scratch ) {
  algo::radix_sort( data, count, as_key{}, scratch );
}

// Which of what a search meets it takes: all, or those above a slot (each moving pair once), or
// those that aren't searched for themselves too, or are above it.
struct Taker {
  uint32       self;
  bool         above;
  const uint8 *searched;        // or nullptr
  const uint8 *never = nullptr; // or those not to take
  bool         takes( uint32 other ) const {
    if( other == self || ( never != nullptr && never[other] ) ) {
      return false;
    }
    if( searched != nullptr ) {
      return !searched[other] || other > self;
    }
    return !above || other > self;
  }
};

// ---- a tree with eight children per node, whose boxes are compared at once

struct WideNode {
  alignas( 32 ) fp32 lo[3][8], hi[3][8];
  uint32 child[8]; // a node, or leaf | body, or empty
};
static const uint32 leaf = 0x80000000u, no_child = 0xFFFFFFFFu;

static uint32 meets_eight( const WideNode &n, const Box &b ) {
#if defined( __AVX__ )
  __m256 r = _mm256_castsi256_ps( _mm256_set1_epi32( -1 ) );
  for( uint32 k = 0; k < 3; ++k ) {
    r = _mm256_and_ps(
      r, _mm256_cmp_ps( _mm256_load_ps( n.lo[k] ), _mm256_set1_ps( b.hi[k] ), _CMP_LE_OQ )
    );
    r = _mm256_and_ps(
      r, _mm256_cmp_ps( _mm256_load_ps( n.hi[k] ), _mm256_set1_ps( b.lo[k] ), _CMP_GE_OQ )
    );
  }
  return uint32( _mm256_movemask_ps( r ) );
#else
  uint32 bits = 0;
  for( uint32 i = 0; i < 8; ++i ) {
    bool in = true;
    for( uint32 k = 0; k < 3; ++k ) {
      in = in & ( n.lo[k][i] <= b.hi[k] ) & ( n.hi[k][i] >= b.lo[k] );
    }
    bits |= in ? 1u << i : 0;
  }
  return bits;
#endif
}

struct WideTree {
  mem::growing_arena memory;
  WideNode          *nodes; // parents before their children
  uint32             count, spare;
  mem::growing_arena places;
  uint32            *above;    // per node: its parent and the place there, node << 3 | place
  uint32            *where;    // per body: the same
  bool               in_order; // false once a body was added or removed, or a part rebuilt
  // For rebuilding in place:
  fp32   *built; // per node: the area of its box when it was made, -1 for a spare one
  uint32 *held;  // per node: the bodies below it
  uint32 *ids;   // the bodies of a part
  uint32 *group; // the nodes and bodies put under a new top, with their boxes
  Box    *group_box;
  uint32 *part; // the nodes still to rebuild, from next_part on
  uint32  groups, parts, next_part;

  WideTree()
  : memory( 1 << 20, 1 << 20, usize( 1 ) << 32 ), nodes( nullptr ), count( 0 ), spare( no_child ),
    places( 1 << 20, 1 << 20, usize( 1 ) << 32 ), above( nullptr ), where( nullptr ),
    in_order( true ), built( nullptr ), held( nullptr ), ids( nullptr ), group( nullptr ),
    group_box( nullptr ), part( nullptr ), groups( 0 ), parts( 0 ), next_part( 0 ) {}

  // Splits ids[0 .. n) in two by the surface area heuristic over 16 bins, in the middle where
  // that fails, and returns how many went left.
  static uint32 split( uint32 *ids, uint32 n, const Box *box ) {
    Box centres = no_box();
    for( uint32 i = 0; i < n; ++i ) {
      const Box &b = box[ids[i]];
      for( uint32 k = 0; k < 3; ++k ) {
        const fp32 c  = b.lo[k] + b.hi[k];
        centres.lo[k] = c < centres.lo[k] ? c : centres.lo[k];
        centres.hi[k] = c > centres.hi[k] ? c : centres.hi[k];
      }
    }
    fp32   best = 1e30f, best_scale = 0;
    uint32 axis = 3, cut = 0;
    for( uint32 k = 0; k < 3; ++k ) {
      const fp32 wide = centres.hi[k] - centres.lo[k];
      if( !( wide > 0 ) ) {
        continue;
      }
      const fp32 scale = 15.999f / wide;
      Box        bin[16];
      uint32     in[16] = {};
      for( uint32 j = 0; j < 16; ++j ) {
        bin[j] = no_box();
      }
      for( uint32 i = 0; i < n; ++i ) {
        const Box   &b = box[ids[i]];
        const uint32 j = uint32( ( b.lo[k] + b.hi[k] - centres.lo[k] ) * scale );
        bin[j]         = joined( bin[j], b );
        ++in[j];
      }
      fp32   right[16];
      Box    r     = no_box();
      uint32 count = 0;
      for( uint32 j = 15; j > 0; --j ) {
        r = joined( r, bin[j] );
        count += in[j];
        right[j] = count > 0 ? area( r ) * fp32( count ) : 0;
      }
      r     = no_box();
      count = 0;
      for( uint32 j = 0; j < 15; ++j ) {
        r = joined( r, bin[j] );
        count += in[j];
        if( count > 0 && count < n ) {
          const fp32 cost = area( r ) * fp32( count ) + right[j + 1];
          if( cost < best ) {
            best       = cost;
            axis       = k;
            cut        = j;
            best_scale = scale;
          }
        }
      }
    }
    if( axis == 3 ) {
      return n / 2;
    }
    const fp32 from = centres.lo[axis];
    uint32     left = 0;
    for( uint32 i = 0; i < n; ++i ) {
      const Box &b = box[ids[i]];
      if( uint32( ( b.lo[axis] + b.hi[axis] - from ) * best_scale ) <= cut ) {
        const uint32 t = ids[i];
        ids[i]         = ids[left];
        ids[left++]    = t;
      }
    }
    return left;
  }

  uint32 take_node() {
    if( spare != no_child ) {
      const uint32 n = spare;
      spare          = above[n];
      return n;
    }
    memory.push_array<WideNode>( 1 );
    return count++;
  }
  void free_node( uint32 n ) {
    above[n] = spare;
    built[n] = -1;
    spare    = n;
  }

  // Makes node `at` hold ids[0 .. n), with new nodes below it. Sets no boxes.
  void make( uint32 node, uint32 *of, uint32 n, const Box *box ) {
    uint32 start[9] = { 0, n }, pieces = 1;
    while( pieces < 8 && pieces < n ) {
      uint32 most = 0, which = 0;
      for( uint32 i = 0; i < pieces; ++i ) {
        if( start[i + 1] - start[i] > most ) {
          most  = start[i + 1] - start[i];
          which = i;
        }
      }
      const uint32 left = split( of + start[which], most, box );
      for( uint32 i = pieces; i > which; --i ) {
        start[i + 1] = start[i];
      }
      start[which + 1] = start[which] + left;
      ++pieces;
    }
    for( uint32 i = 0; i < 8; ++i ) {
      const uint32 many = i < pieces ? start[i + 1] - start[i] : 0;
      uint32       c    = no_child;
      if( many == 1 ) {
        c = leaf | of[start[i]];
      } else if( many > 1 ) {
        c = take_node();
        make( c, of + start[i], many, box );
      }
      nodes[node].child[i] = c;
    }
  }

  void refit( const Box *box ) {
    for( uint32 i = count; i-- > 0; ) {
      WideNode &n = nodes[i];
      for( uint32 j = 0; j < 8; ++j ) {
        const uint32 c = n.child[j];
        Box          b = no_box();
        if( c != no_child && ( c & leaf ) ) {
          b = box[c & ~leaf];
        } else if( c != no_child ) {
          const WideNode &m = nodes[c];
          for( uint32 k = 0; k < 3; ++k ) {
            for( uint32 l = 0; l < 8; ++l ) {
              b.lo[k] = m.lo[k][l] < b.lo[k] ? m.lo[k][l] : b.lo[k];
              b.hi[k] = m.hi[k][l] > b.hi[k] ? m.hi[k][l] : b.hi[k];
            }
          }
        }
        for( uint32 k = 0; k < 3; ++k ) {
          n.lo[k][j] = b.lo[k];
          n.hi[k][j] = b.hi[k];
        }
      }
    }
  }

  // `bodies` is how many there are in all.
  void build( uint32 *from, uint32 n, const Box *box, uint32 bodies ) {
    memory.reset();
    places.reset();
    nodes     = reinterpret_cast<WideNode *>( memory.push_bytes( 0, alignof( WideNode ) ) );
    above     = places.push_array<uint32>( bodies + 1 );
    where     = places.push_array<uint32>( bodies );
    built     = places.push_array<fp32>( bodies + 1 );
    held      = places.push_array<uint32>( bodies + 1 );
    ids       = places.push_array<uint32>( bodies );
    group     = places.push_array<uint32>( bodies );
    group_box = places.push_array<Box>( bodies );
    part      = places.push_array<uint32>( bodies + 1 );
    parts = next_part = 0;
    count             = 0;
    spare             = no_child;
    in_order          = true;
    if( n == 0 ) {
      return;
    }
    make( take_node(), from, n, box );
    refit( box );
    above[0] = no_child;
    for( uint32 i = 0; i < count; ++i ) {
      built[i] = area( whole( i ) );
      for( uint32 j = 0; j < 8; ++j ) {
        hang( i, j, nodes[i].child[j] );
      }
    }
  }

  void hang( uint32 node, uint32 place, uint32 child ) {
    nodes[node].child[place] = child;
    if( child == no_child ) {
      return;
    }
    ( child & leaf ? where[child & ~leaf] : above[child] ) = node << 3 | place;
  }
  void put( uint32 node, uint32 place, const Box &b ) {
    for( uint32 k = 0; k < 3; ++k ) {
      nodes[node].lo[k][place] = b.lo[k];
      nodes[node].hi[k][place] = b.hi[k];
    }
  }
  Box at( uint32 node, uint32 place ) const {
    Box b;
    for( uint32 k = 0; k < 3; ++k ) {
      b.lo[k] = nodes[node].lo[k][place];
      b.hi[k] = nodes[node].hi[k][place];
    }
    return b;
  }
  Box whole( uint32 node ) const {
    Box b = at( node, 0 );
    for( uint32 j = 1; j < 8; ++j ) {
      b = joined( b, at( node, j ) );
    }
    return b;
  }
  // The boxes above a node, after one in it changed.
  void climb( uint32 node ) {
    while( above[node] != no_child ) {
      const uint32 up = above[node] >> 3, place = above[node] & 7;
      const Box    now = whole( node ), old = at( up, place );
      if( std::memcmp( &now, &old, sizeof( Box ) ) == 0 ) {
        return;
      }
      put( up, place, now );
      node = up;
    }
  }
  void change( uint32 body, const Box &b ) {
    put( where[body] >> 3, where[body] & 7, b );
    climb( where[body] >> 3 );
  }
  uint32 new_node() {
    const uint32 n = take_node();
    for( uint32 j = 0; j < 8; ++j ) {
      nodes[n].child[j] = no_child;
      put( n, j, no_box() );
    }
    return n;
  }
  void insert( uint32 body, const Box &b ) {
    in_order = false;
    if( count == 0 ) {
      const uint32 root = new_node();
      above[root]       = no_child;
      built[root]       = 0;
    }
    uint32 node = 0;
    for( ;; ) {
      uint32 best = 8, open = 8;
      fp32   least = 1e30f;
      for( uint32 j = 0; j < 8; ++j ) {
        if( nodes[node].child[j] == no_child ) {
          open = j;
          continue;
        }
        const Box  c      = at( node, j );
        const fp32 growth = area( joined( c, b ) ) - area( c );
        if( growth < least ) {
          least = growth;
          best  = j;
        }
      }
      const bool inner = best < 8 && !( nodes[node].child[best] & leaf );
      if( open < 8 && !( inner && least < area( b ) ) ) {
        hang( node, open, leaf | body );
        put( node, open, b );
        const fp32 now = area( whole( node ) );
        built[node]    = now > built[node] ? now : built[node];
        climb( node );
        return;
      }
      if( inner ) {
        node = nodes[node].child[best];
        continue;
      }
      // full of bodies: the closest one and this share a node of their own
      const uint32 pair = new_node();
      put( pair, 0, at( node, best ) );
      hang( pair, 0, nodes[node].child[best] );
      put( pair, 1, b );
      hang( pair, 1, leaf | body );
      built[pair] = area( whole( pair ) );
      hang( node, best, pair );
      put( node, best, whole( pair ) );
      climb( node );
      return;
    }
  }
  void remove( uint32 body ) {
    in_order    = false;
    uint32 node = where[body] >> 3;
    put( node, where[body] & 7, no_box() );
    nodes[node].child[where[body] & 7] = no_child;
    // a node left with one child, or none, gives its place to it
    uint32 left = 0, last = 0;
    for( uint32 j = 0; j < 8; ++j ) {
      if( nodes[node].child[j] != no_child ) {
        ++left;
        last = j;
      }
    }
    if( left < 2 && above[node] != no_child ) {
      const uint32 up = above[node] >> 3, place = above[node] & 7;
      put( up, place, left == 1 ? at( node, last ) : no_box() );
      hang( up, place, left == 1 ? nodes[node].child[last] : no_child );
      free_node( node );
      node = up;
    }
    climb( node );
  }

  // What a search costs, about: the area of all nodes' boxes.
  fp64 cost() const {
    fp64 sum = 0;
    for( uint32 i = 0; i < count; ++i ) {
      sum += built[i] < 0 ? 0 : area( whole( i ) );
    }
    return sum;
  }

  // Takes a body that stretched its node to twice the size it was made with, and puts it in anew.
  void move_stray( uint32 body, const Box &b ) {
    const uint32 n = where[body] >> 3;
    if( area( whole( n ) ) > 2 * built[n] ) {
      remove( body );
      insert( body, b );
    }
  }

  // The boxes below and in a node, from the bodies' up. `fresh` after make().
  Box refit_below( uint32 n, const Box *box, bool fresh ) {
    Box all = no_box();
    for( uint32 j = 0; j < 8; ++j ) {
      const uint32 c = nodes[n].child[j];
      Box          b = no_box();
      if( c != no_child ) {
        b = ( c & leaf ) ? box[c & ~leaf] : refit_below( c, box, fresh );
      }
      put( n, j, b );
      if( fresh ) {
        hang( n, j, c );
      }
      all = joined( all, b );
    }
    if( fresh ) {
      built[n] = area( all );
    }
    return all;
  }

  // Rebuilding in place, over several steps. The top is made anew with small groups of bodies as
  // its leaves, which puts those that lie close together under the same nodes. Then the parts below
  // it are made anew, a few per step. They hold many groups, so a body can change group. The tree
  // can be searched and changed after either.
  static const uint32 group_size = 64, part_size = 4096;

  uint32 count_below( uint32 n ) {
    uint32 sum = 0;
    for( uint32 j = 0; j < 8; ++j ) {
      const uint32 c = nodes[n].child[j];
      if( c != no_child ) {
        sum += ( c & leaf ) ? 1 : count_below( c );
      }
    }
    held[n] = sum;
    return sum;
  }
  void take_groups( uint32 n ) {
    for( uint32 j = 0; j < 8; ++j ) {
      const uint32 c = nodes[n].child[j];
      if( c == no_child ) {
        continue;
      }
      if( ( c & leaf ) || held[c] <= group_size ) {
        group_box[groups] = at( n, j );
        group[groups++]   = c;
      } else {
        take_groups( c );
        free_node( c );
      }
    }
  }
  Box hang_groups( uint32 n ) {
    Box all = no_box();
    for( uint32 j = 0; j < 8; ++j ) {
      const uint32 c = nodes[n].child[j];
      Box          b = no_box();
      if( c != no_child && ( c & leaf ) ) {
        b = group_box[c & ~leaf];
        hang( n, j, group[c & ~leaf] );
      } else if( c != no_child ) {
        b = hang_groups( c );
        hang( n, j, c );
      }
      put( n, j, b );
      all = joined( all, b );
    }
    built[n] = area( all );
    return all;
  }
  void list_parts( uint32 n ) {
    for( uint32 j = 0; j < 8; ++j ) {
      const uint32 c = nodes[n].child[j];
      if( c == no_child || ( c & leaf ) ) {
        continue;
      }
      if( held[c] <= part_size ) {
        part[parts++] = c;
      } else {
        list_parts( c );
      }
    }
  }
  void rebuild_top() {
    parts = next_part = groups = 0;
    if( count == 0 ) {
      return;
    }
    in_order = false;
    if( count_below( 0 ) > group_size ) {
      take_groups( 0 );
      for( uint32 i = 0; i < groups; ++i ) {
        ids[i] = i;
      }
      make( 0, ids, groups, group_box );
      hang_groups( 0 );
      count_below( 0 );
    }
    list_parts( 0 );
  }
  uint32 take_bodies( uint32 n, uint32 have ) {
    for( uint32 j = 0; j < 8; ++j ) {
      const uint32 c = nodes[n].child[j];
      if( c == no_child ) {
        continue;
      }
      if( c & leaf ) {
        ids[have++] = c & ~leaf;
      } else {
        have = take_bodies( c, have );
        free_node( c );
      }
    }
    return have;
  }
  // Rebuilds parts until `work` runs out, a body in a tree of n counting as log2 n. True when none
  // is left. A listed node may be gone by now, or be used anew elsewhere, which does no harm.
  bool rebuild_parts( const Box *box, fp64 work ) {
    in_order = false;
    while( next_part < parts && work > 0 ) {
      const uint32 n = part[next_part++];
      if( built[n] < 0 ) {
        continue;
      }
      const uint32 have = take_bodies( n, 0 );
      make( n, ids, have, box );
      refit_below( n, box, true );
      climb( n );
      work -= have * std::log2( fp64( have + 2 ) );
    }
    return next_part == parts;
  }

  void search( const Box &b, const Taker &t, Pairs &out ) const {
    uint32 stack[4096], top = 0;
    if( count == 0 ) {
      return;
    }
    stack[top++] = 0;
    while( top > 0 ) {
      const WideNode &n    = nodes[stack[--top]];
      uint32          bits = meets_eight( n, b );
      while( bits != 0 ) {
        const uint32 c = n.child[styx::helpers::lowest_bit( bits )];
        bits &= bits - 1;
        if( !( c & leaf ) ) {
          stack[top++] = c;
        } else if( t.takes( c & ~leaf ) ) {
          out.add( t.self, c & ~leaf );
        }
      }
    }
  }
};

// ---- a binary tree changed body by body, as Box2D's and Bullet's

struct TwoNode {
  Box    box;
  uint32 parent, child[2]; // child[0] is empty in a leaf, and child[1] its body
  uint32 height;
};
struct TwoTree {
  mem::growing_arena memory;
  TwoNode           *nodes;
  uint32            *leaf_of; // by body
  uint32             root, count, spare;

  TwoTree()
  : memory( 1 << 20, 1 << 20, usize( 1 ) << 32 ), nodes( nullptr ), leaf_of( nullptr ),
    root( no_child ), count( 0 ), spare( no_child ) {}

  void start( uint32 bodies ) {
    memory.reset();
    leaf_of = memory.push_array<uint32>( bodies );
    nodes   = memory.push_array<TwoNode>( 2 * usize( bodies ) + 2 );
    root    = no_child;
    count   = 0;
    spare   = no_child;
  }
  uint32 take() {
    if( spare != no_child ) {
      const uint32 i = spare;
      spare          = nodes[i].parent;
      return i;
    }
    return count++;
  }
  void set( uint32 i ) {
    const TwoNode &a = nodes[nodes[i].child[0]], &b = nodes[nodes[i].child[1]];
    nodes[i].box    = joined( a.box, b.box );
    nodes[i].height = 1 + ( a.height > b.height ? a.height : b.height );
  }
  // Swaps a child with a grandchild from the other side where that shrinks the inner box.
  void rotate_at( uint32 i ) {
    fp32   best = 0;
    uint32 side = 2, grand = 0;
    for( uint32 s = 0; s < 2; ++s ) {
      const uint32 lone = nodes[i].child[s], other = nodes[i].child[1 - s];
      if( nodes[other].child[0] == no_child ) {
        continue;
      }
      for( uint32 g = 0; g < 2; ++g ) { // the grandchild that goes up
        const uint32 stays = nodes[other].child[1 - g];
        const fp32   gain =
          area( nodes[other].box ) - area( joined( nodes[lone].box, nodes[stays].box ) );
        if( gain > best ) {
          best  = gain;
          side  = s;
          grand = g;
        }
      }
    }
    if( side == 2 ) {
      return;
    }
    const uint32 lone = nodes[i].child[side], other = nodes[i].child[1 - side];
    const uint32 up           = nodes[other].child[grand];
    nodes[i].child[side]      = up;
    nodes[up].parent          = i;
    nodes[other].child[grand] = lone;
    nodes[lone].parent        = other;
    set( other );
  }
  void insert( uint32 body, const Box &b ) {
    const uint32 l = take();
    nodes[l]       = TwoNode{ b, no_child, { no_child, body }, 0 };
    leaf_of[body]  = l;
    if( root == no_child ) {
      root = l;
      return;
    }
    uint32 at = root;
    while( nodes[at].child[0] != no_child ) {
      const fp32 whole = area( nodes[at].box ), with = area( joined( nodes[at].box, b ) );
      const fp32 here = 2 * with, passed = 2 * ( with - whole );
      fp32       cost[2];
      for( uint32 s = 0; s < 2; ++s ) {
        const TwoNode &c = nodes[nodes[at].child[s]];
        cost[s]          = area( joined( c.box, b ) ) + passed;
        cost[s] -= c.child[0] != no_child ? area( c.box ) : 0;
      }
      if( here < cost[0] && here < cost[1] ) {
        break;
      }
      at = nodes[at].child[cost[1] < cost[0] ? 1 : 0];
    }
    const uint32 p = take(), above = nodes[at].parent;
    nodes[p].parent   = above;
    nodes[p].child[0] = at;
    nodes[p].child[1] = l;
    nodes[at].parent  = p;
    nodes[l].parent   = p;
    if( above == no_child ) {
      root = p;
    } else {
      nodes[above].child[nodes[above].child[1] == at ? 1 : 0] = p;
    }
    for( uint32 i = p; i != no_child; i = nodes[i].parent ) {
      set( i );
      rotate_at( i );
      set( i );
    }
  }
  void remove( uint32 body ) {
    const uint32 l = leaf_of[body], p = nodes[l].parent;
    nodes[l].parent = spare;
    spare           = l;
    if( p == no_child ) {
      root = no_child;
      return;
    }
    const uint32 other = nodes[p].child[nodes[p].child[0] == l ? 1 : 0], above = nodes[p].parent;
    nodes[other].parent = above;
    nodes[p].parent     = spare;
    spare               = p;
    if( above == no_child ) {
      root = other;
      return;
    }
    nodes[above].child[nodes[above].child[1] == p ? 1 : 0] = other;
    for( uint32 i = above; i != no_child; i = nodes[i].parent ) {
      set( i );
    }
  }
  void search( const Box &b, const Taker &t, Pairs &out ) const {
    uint32 stack[512], top = 0;
    if( root == no_child ) {
      return;
    }
    stack[top++] = root;
    while( top > 0 ) {
      const TwoNode &n = nodes[stack[--top]];
      if( !meet( n.box, b ) ) {
        continue;
      }
      if( n.child[0] != no_child ) {
        stack[top++] = n.child[0];
        stack[top++] = n.child[1];
      } else if( t.takes( n.child[1] ) ) {
        out.add( t.self, n.child[1] );
      }
    }
  }
};

// ---- a kd-tree: space split at planes, a body listed on every side it reaches into

struct KdNode {
  uint32 axis; // 3 in a leaf
  fp32   at;
  uint32 child; // the lower side, the upper after it; in a leaf the first of its bodies
  uint32 count;
};
struct KdTree {
  mem::growing_arena memory, lists;
  KdNode            *nodes;
  Box               *region; // of each node
  uint32            *listed;
  Box               *boxes; // of those listed
  uint32             count, used, room;

  KdTree()
  : memory( 1 << 20, 1 << 20, usize( 1 ) << 32 ), lists( 1 << 20, 1 << 20, usize( 1 ) << 32 ),
    nodes( nullptr ), region( nullptr ), listed( nullptr ), boxes( nullptr ), count( 0 ), used( 0 ),
    room( 0 ) {}

  void make( uint32 at, const uint32 *ids, uint32 n, const Box *box, uint32 depth ) {
    // the middle of the centres along the axis where they are spread most
    Box centres = no_box();
    for( uint32 i = 0; i < n; ++i ) {
      for( uint32 k = 0; k < 3; ++k ) {
        const fp32 c  = ( box[ids[i]].lo[k] + box[ids[i]].hi[k] ) / 2;
        centres.lo[k] = c < centres.lo[k] ? c : centres.lo[k];
        centres.hi[k] = c > centres.hi[k] ? c : centres.hi[k];
      }
    }
    uint32 axis = 0;
    for( uint32 k = 1; k < 3; ++k ) {
      axis = centres.hi[k] - centres.lo[k] > centres.hi[axis] - centres.lo[axis] ? k : axis;
    }
    if( n > 8 && depth < 40 ) {
      const usize mark = lists.pos();
      fp32       *c    = lists.push_array<fp32>( n );
      for( uint32 i = 0; i < n; ++i ) {
        c[i] = ( box[ids[i]].lo[axis] + box[ids[i]].hi[axis] ) / 2;
      }
      std::nth_element( c, c + n / 2, c + n );
      const fp32 plane   = c[n / 2];
      uint32    *side[2] = { lists.push_array<uint32>( n ), lists.push_array<uint32>( n ) };
      uint32     held[2] = { 0, 0 };
      for( uint32 i = 0; i < n; ++i ) {
        if( box[ids[i]].lo[axis] < plane ) {
          side[0][held[0]++] = ids[i];
        }
        if( box[ids[i]].hi[axis] >= plane ) {
          side[1][held[1]++] = ids[i];
        }
      }
      if( held[0] + held[1] < n + n / 2 && count + 2 < room ) {
        const uint32 low = count;
        count += 2;
        nodes[at]                = KdNode{ axis, plane, low, 0 };
        region[low]              = region[at];
        region[low + 1]          = region[at];
        region[low].hi[axis]     = plane;
        region[low + 1].lo[axis] = plane;
        make( low, side[0], held[0], box, depth + 1 );
        make( low + 1, side[1], held[1], box, depth + 1 );
        lists.pop( lists.pos() - mark );
        return;
      }
      lists.pop( lists.pos() - mark );
    }
    nodes[at] = KdNode{ 3, 0, used, n };
    if( used + n > room ) {
      std::printf( "kd-tree too large\n" );
      std::abort();
    }
    for( uint32 i = 0; i < n; ++i ) {
      listed[used]  = ids[i];
      boxes[used++] = box[ids[i]];
    }
  }
  void build( const uint32 *ids, uint32 n, const Box *box ) {
    memory.reset();
    room      = 32 * n + 64;
    nodes     = memory.push_array<KdNode>( room );
    region    = memory.push_array<Box>( room );
    listed    = memory.push_array<uint32>( room );
    boxes     = memory.push_array<Box>( room );
    count     = 1;
    used      = 0;
    region[0] = Box{ { -1e30f, -1e30f, -1e30f }, { 1e30f, 1e30f, 1e30f } };
    make( 0, ids, n, box, 0 );
  }
  void search( const Box &b, const Taker &t, Pairs &out ) const {
    uint32 stack[128], top = 0;
    stack[top++] = 0;
    while( top > 0 ) {
      const uint32  i = stack[--top];
      const KdNode &n = nodes[i];
      if( n.axis < 3 ) {
        if( b.lo[n.axis] < n.at ) {
          stack[top++] = n.child;
        }
        if( b.hi[n.axis] >= n.at ) {
          stack[top++] = n.child + 1;
        }
        continue;
      }
      const Box &r = region[i];
      for( uint32 j = n.child; j < n.child + n.count; ++j ) {
        if( !meet( boxes[j], b ) ) {
          continue;
        }
        // reported where the lowest corner of what they share lies, so once
        bool here = true;
        for( uint32 k = 0; k < 3; ++k ) {
          const fp32 c = boxes[j].lo[k] > b.lo[k] ? boxes[j].lo[k] : b.lo[k];
          here         = here & ( c >= r.lo[k] ) & ( c < r.hi[k] );
        }
        if( here && t.takes( listed[j] ) ) {
          out.add( t.self, listed[j] );
        }
      }
    }
  }
};

// ---- a grid of cubes by hash; what reaches into more than 27 lies in a list of its own

struct Grid {
  mem::growing_arena memory;
  fp32               scale;
  uint32             mask, large_count;
  uint32            *first, *listed, *large;
  uint64            *cell; // each entry's, as two cells can share a slot
  Box               *boxes;

  Grid()
  : memory( 1 << 20, 1 << 20, usize( 1 ) << 32 ), scale( 0.5f ), mask( 0 ), large_count( 0 ),
    first( nullptr ), listed( nullptr ), large( nullptr ), cell( nullptr ), boxes( nullptr ) {}

  struct Range {
    int32 lo[3], hi[3];
    bool  large;
  };
  Range range_of( const Box &b ) const {
    Range r;
    fp64  cells = 1;
    for( uint32 k = 0; k < 3; ++k ) {
      r.lo[k] = int32( std::floor( b.lo[k] * scale ) );
      r.hi[k] = int32( std::floor( b.hi[k] * scale ) );
      cells *= fp64( r.hi[k] ) - r.lo[k] + 1;
    }
    r.large = cells > 27;
    return r;
  }
  uint32 slot( int32 x, int32 y, int32 z ) const {
    const uint32 h = uint32( x ) * 73856093u ^ uint32( y ) * 19349663u ^ uint32( z ) * 83492791u;
    return ( h ^ h >> 15 ) & mask;
  }
  static uint64 name( int32 x, int32 y, int32 z ) {
    const uint64 part = ( uint64( 1 ) << 21 ) - 1;
    return ( uint64( x ) & part ) << 42 | ( uint64( y ) & part ) << 21 | ( uint64( z ) & part );
  }
  void build( const uint32 *ids, uint32 n, const Box *box ) {
    memory.reset();
    uint32 size = 16;
    while( size < 2 * n ) {
      size *= 2;
    }
    mask         = size - 1;
    first        = memory.push_array_zeroed<uint32>( size + 1 );
    large        = memory.push_array<uint32>( n );
    large_count  = 0;
    uint32 total = 0;
    for( uint32 pass = 0; pass < 2; ++pass ) {
      for( uint32 i = 0; i < n; ++i ) {
        const Range r = range_of( box[ids[i]] );
        if( r.large ) {
          if( pass == 0 ) {
            large[large_count++] = ids[i];
          }
          continue;
        }
        for( int32 x = r.lo[0]; x <= r.hi[0]; ++x ) {
          for( int32 y = r.lo[1]; y <= r.hi[1]; ++y ) {
            for( int32 z = r.lo[2]; z <= r.hi[2]; ++z ) {
              const uint32 s = slot( x, y, z );
              if( pass == 0 ) {
                ++first[s];
              } else {
                const uint32 at = --first[s];
                listed[at]      = ids[i];
                cell[at]        = name( x, y, z );
                boxes[at]       = box[ids[i]];
              }
            }
          }
        }
      }
      if( pass == 0 ) {
        for( uint32 s = 0; s < size; ++s ) {
          total += first[s];
          first[s] = total;
        }
        first[size] = total;
        listed      = memory.push_array<uint32>( total );
        cell        = memory.push_array<uint64>( total );
        boxes       = memory.push_array<Box>( total );
      }
    }
  }
  // For a box that isn't large itself.
  void search( const Box &b, const Box *box, const Taker &t, Pairs &out ) const {
    for( uint32 i = 0; i < large_count; ++i ) {
      if( meet( box[large[i]], b ) && t.takes( large[i] ) ) {
        out.add( t.self, large[i] );
      }
    }
    const Range r = range_of( b );
    for( int32 x = r.lo[0]; x <= r.hi[0]; ++x ) {
      for( int32 y = r.lo[1]; y <= r.hi[1]; ++y ) {
        for( int32 z = r.lo[2]; z <= r.hi[2]; ++z ) {
          const uint32 s = slot( x, y, z );
          for( uint32 j = first[s]; j < first[s + 1]; ++j ) {
            if( cell[j] != name( x, y, z ) || !meet( boxes[j], b ) || !t.takes( listed[j] ) ) {
              continue;
            }
            const int32 c[3] = { x, y, z };
            bool        here = true;
            for( uint32 k = 0; k < 3; ++k ) {
              const fp32 low = boxes[j].lo[k] > b.lo[k] ? boxes[j].lo[k] : b.lo[k];
              here           = here & ( int32( std::floor( low * scale ) ) == c[k] );
            }
            if( here ) {
              out.add( t.self, listed[j] );
            }
          }
        }
      }
    }
  }
};

// ---- the searches

enum Method {
  method_brute, // every pair
  method_axis,  // sorted along x, from the last step's order
  method_grid,  // grids of 2 m; the moving bodies' built anew each step
  method_kd,    // a kd-tree of the fixed bodies, a wide tree of the moving ones
  method_wide,  // wide trees; the moving bodies' refitted each step and rebuilt every 32nd
  method_two,   // binary trees with 5 cm of margin; a body that leaves its box is moved in the tree
  method_kept,  // wide trees with 5 cm of margin, as the binary ones; rebuilt in place
  method_count
};
static const char *method_name[] = { "brute force",    "one axis",  "grid",
                                     "kd-tree",        "wide tree", "binary tree, kept",
                                     "wide tree, kept" };

// When the kept wide tree is rebuilt: once its boxes have grown this many times in all, over so
// many steps. All at once for 1 step, never for 0.
struct Rebuild {
  fp32   grown = 1.5f;
  uint32 steps = 16;
};

struct Times {
  fp64 build, update, search, order;
};

struct Finder {
  mem::growing_arena memory, scratch;
  Method             method;
  const Scene       &s;
  Pairs              out, kept, fresh;
  WideTree           wide_fixed, wide_moving;
  TwoTree            two_fixed, two_moving;
  KdTree             kd;
  Grid               grid_fixed, grid_moving;
  uint32            *fixed_ids, *moving_ids, *along; // along: all, in order along x
  uint32             fixed_count, moving_count, steps;
  Rebuild            rebuild;
  bool               rebuilding;
  uint32             rebuilt;  // times
  uint32             left_box; // times a body left its larger box since the tree was last looked at
  fp64               first_cost;
  Box               *fat;
  uint8             *moved;
  uint32            *index; // where in moving_ids each moving body is
  Times              t;
  timer::Timer       clock;
  uint64             searched;

  Finder( const Scene &scene, Method m, const Rebuild &r = Rebuild() )
  : memory( 1 << 20, 1 << 20, usize( 1 ) << 32 ), scratch( 1 << 20, 1 << 20, usize( 1 ) << 32 ),
    method( m ), s( scene ), fixed_ids( memory.push_array<uint32>( scene.count ) ),
    moving_ids( memory.push_array<uint32>( scene.count ) ),
    along( memory.push_array<uint32>( scene.count ) ), fixed_count( 0 ), moving_count( 0 ),
    steps( 0 ), rebuild( r ), rebuilding( false ), rebuilt( 0 ), left_box( 0 ), first_cost( 0 ),
    fat( memory.push_array<Box>( scene.count ) ),
    moved( memory.push_array_zeroed<uint8>( scene.count ) ),
    index( memory.push_array<uint32>( scene.count ) ), t(), searched( 0 ) {
    for( uint32 i = 0; i < s.count; ++i ) {
      along[i] = i;
      fat[i]   = s.fixed[i] ? s.box[i] : grown( s.box[i], 0.05f );
      if( s.fixed[i] ) {
        fixed_ids[fixed_count++] = i;
      } else {
        moving_ids[moving_count++] = i;
      }
    }
    clock.tick();
    build_fixed();
    t.build = clock.tick();
  }

  void build_fixed() {
    switch( method ) {
      case method_kept:
      case method_wide: {
        wide_fixed.build( fixed_ids, fixed_count, s.box, s.count );
      } break;
      case method_kd: {
        kd.build( fixed_ids, fixed_count, s.box );
      } break;
      case method_grid: {
        grid_fixed.build( fixed_ids, fixed_count, s.box );
      } break;
      case method_two: {
        two_fixed.start( s.count );
        for( uint32 i = 0; i < fixed_count; ++i ) {
          two_fixed.insert( fixed_ids[i], s.box[fixed_ids[i]] );
        }
      } break;
      case method_brute:
      case method_axis:
      case method_count:
        break;
    }
  }

  // The lists of fixed and moving bodies after some changed over.
  void list_bodies() {
    fixed_count = moving_count = 0;
    for( uint32 i = 0; i < s.count; ++i ) {
      if( s.fixed[i] ) {
        fixed_ids[fixed_count++] = i;
      } else {
        moving_ids[moving_count++] = i;
      }
    }
  }

  void brute() {
    // the boxes side by side, so that the compiler can compare eight at once
    const uint32   n = s.count;
    mem::arena_ref a( scratch );
    fp32          *side[6];
    for( uint32 k = 0; k < 6; ++k ) {
      side[k] = a.push_array<fp32>( n );
      for( uint32 i = 0; i < n; ++i ) {
        side[k][i] = k < 3 ? s.box[i].lo[k] : s.box[i].hi[k - 3];
      }
    }
    uint8 *hit = a.push_array<uint8>( n );
    for( uint32 i = 0; i < n; ++i ) {
      const Box b = s.box[i];
      for( uint32 j = i + 1; j < n; ++j ) {
        hit[j] = ( side[0][j] <= b.hi[0] ) & ( side[3][j] >= b.lo[0] ) & ( side[1][j] <= b.hi[1] ) &
                 ( side[4][j] >= b.lo[1] ) & ( side[2][j] <= b.hi[2] ) & ( side[5][j] >= b.lo[2] );
      }
      for( uint32 j = i + 1; j < n; ++j ) {
        if( hit[j] && !( s.fixed[i] && s.fixed[j] ) ) {
          out.add( i, j );
        }
      }
    }
  }

  struct by_x {
    const Box *box;
    bool       before( uint32 a, uint32 b ) const { return box[a].lo[0] < box[b].lo[0]; }
  };
  void one_axis() {
    if( steps == 0 ) {
      algo::quick_sort( along, s.count, by_x{ s.box } );
    } else {
      algo::insertion_sort( along, s.count, by_x{ s.box } );
    }
    t.update += clock.tick();
    const usize mark = scratch.pos();
    Box        *b    = scratch.push_array<Box>( s.count );
    for( uint32 i = 0; i < s.count; ++i ) {
      b[i] = s.box[along[i]];
    }
    for( uint32 i = 0; i < s.count; ++i ) {
      for( uint32 j = i + 1; j < s.count && b[j].lo[0] <= b[i].hi[0]; ++j ) {
        if( meet( b[i], b[j] ) && !( s.fixed[along[i]] && s.fixed[along[j]] ) ) {
          out.add( along[i], along[j] );
        }
      }
    }
    scratch.pop( scratch.pos() - mark );
  }

  void grids() {
    grid_moving.build( moving_ids, moving_count, s.box );
    t.update += clock.tick();
    for( uint32 i = 0; i < moving_count; ++i ) {
      const uint32 m = moving_ids[i];
      grid_fixed.search( s.box[m], s.box, Taker{ m, false, nullptr }, out );
      grid_moving.search( s.box[m], s.box, Taker{ m, true, nullptr }, out );
    }
  }

  void trees() {
    if( steps % 32 == 0 || wide_moving.count == 0 ) {
      wide_moving.build( moving_ids, moving_count, s.box, s.count );
    } else {
      wide_moving.refit( s.box );
    }
    t.update += clock.tick();
    for( uint32 i = 0; i < moving_count; ++i ) {
      const uint32 m = moving_ids[i];
      if( method == method_kd ) {
        kd.search( s.box[m], Taker{ m, false, nullptr }, out );
      } else {
        wide_fixed.search( s.box[m], Taker{ m, false, nullptr }, out );
      }
      wide_moving.search( s.box[m], Taker{ m, true, nullptr }, out );
    }
  }

  // The box a moving body gets: 5 cm of margin, and room for 2 to 6 steps ahead. With as many for
  // all, bodies that started together would all leave their boxes in the same steps.
  Box ahead( uint32 i ) const {
    Box          b     = grown( s.box[i], 0.05f );
    const uint32 mixed = ( i * 2654435761u ^ ( steps + 1 ) * 2246822519u ) * 2246822519u;
    const fp64   time  = ( 2 + ( mixed >> 16 ) / 16384.0 ) / 60;
    const fp64   v[3]  = { s.velocity[i].x, s.velocity[i].y, s.velocity[i].z };
    for( uint32 k = 0; k < 3; ++k ) {
      const fp32 travel = fp32( v[k] * time );
      ( travel < 0 ? b.lo[k] : b.hi[k] ) += travel;
    }
    return b;
  }

  void build_moving() {
    wide_moving.build( moving_ids, moving_count, fat, s.count );
    first_cost = wide_moving.cost();
    for( uint32 i = 0; i < moving_count; ++i ) {
      index[moving_ids[i]] = i; // the build puts them in another order
    }
  }

  void tend() {
    if( rebuilding ) {
      const fp64 all = moving_count * std::log2( fp64( WideTree::part_size ) );
      if( wide_moving.rebuild_parts( fat, all / rebuild.steps ) ) {
        rebuilding = false;
        first_cost = wide_moving.cost();
        ++rebuilt;
      }
    } else if( 10 * left_box > moving_count ) { // asking costs a visit to every node
      left_box = 0;
      if( wide_moving.cost() <= rebuild.grown * first_cost ) {
        return;
      }
      if( rebuild.steps == 1 ) {
        build_moving();
        ++rebuilt;
      } else {
        rebuilding = true;
        wide_moving.rebuild_top();
      }
    }
  }

  // The pairs of the larger boxes are kept from step to step, sorted. Those of the bodies that left
  // their box are dropped and searched for again.
  void keep() {
    const bool first = steps == 0, two = method == method_two;
    uint32     count = 0;
    uint32    *gone  = scratch.push_array<uint32>( s.count );
    for( uint32 i = 0; i < s.turned_count; ++i ) {
      const uint32 m = s.turned[i];
      moved[m]       = 1;
      if( s.fixed[m] ) {
        two ? two_moving.remove( m ) : wide_moving.remove( m );
        two ? two_fixed.insert( m, s.box[m] ) : wide_fixed.insert( m, s.box[m] );
        const uint32 last    = moving_ids[--moving_count];
        moving_ids[index[m]] = last;
        index[last]          = index[m];
      } else {
        fat[m] = ahead( m );
        two ? two_fixed.remove( m ) : wide_fixed.remove( m );
        two ? two_moving.insert( m, fat[m] ) : wide_moving.insert( m, fat[m] );
        index[m]                   = moving_count;
        moving_ids[moving_count++] = m;
        gone[count++]              = m;
      }
    }
    const uint32 woken = count;
    if( first && two ) {
      two_moving.start( s.count );
    }
    for( uint32 i = 0; i < moving_count; ++i ) {
      const uint32 m = moving_ids[i];
      if( moved[m] ) {
        continue; // woken just now
      }
      moved[m] = first || !holds( fat[m], s.box[m] );
      if( !moved[m] ) {
        continue;
      }
      gone[count++] = m;
      fat[m]        = ahead( m );
      if( two ) {
        if( !first ) {
          two_moving.remove( m );
        }
        two_moving.insert( m, fat[m] );
      }
    }
    searched += count;
    if( !two && first ) {
      build_moving();
    } else if( !two && count > woken ) {
      if( 8 * count > moving_count ) {
        wide_moving.in_order ? wide_moving.refit( fat ) :
                               (void)wide_moving.refit_below( 0, fat, false );
      } else {
        for( uint32 i = woken; i < count; ++i ) {
          wide_moving.change( gone[i], fat[gone[i]] );
        }
      }
      for( uint32 i = woken; i < count; ++i ) {
        wide_moving.move_stray( gone[i], fat[gone[i]] );
      }
    }
    left_box += count;
    if( !two && !first && rebuild.steps > 0 ) {
      tend();
    }
    if( first && two ) {
      for( uint32 i = 0; i < moving_count; ++i ) {
        index[moving_ids[i]] = i;
      }
    }
    t.update += clock.tick();
    if( count + s.turned_count > 0 ) {
      fresh.count = 0;
      for( uint32 i = 0; i < count; ++i ) {
        const uint32 m = gone[i];
        if( two ) {
          two_fixed.search( fat[m], Taker{ m, false, nullptr }, fresh );
          two_moving.search( fat[m], Taker{ m, true, moved }, fresh );
        } else {
          wide_fixed.search( fat[m], Taker{ m, false, nullptr }, fresh );
          wide_moving.search( fat[m], Taker{ m, true, moved }, fresh );
        }
      }
      for( uint32 i = 0; i < s.turned_count; ++i ) { // those that fell asleep, by what is awake
        const uint32 m = s.turned[i];
        if( s.fixed[m] ) {
          const Taker t2{ m, false, nullptr, moved };
          two ? two_moving.search( s.box[m], t2, fresh ) :
                wide_moving.search( s.box[m], t2, fresh );
        }
      }
      t.search += clock.tick();
      sort_pairs( fresh.data, fresh.count, scratch );
      // merged from the end backwards, after the dropped ones are out
      usize stay = 0;
      for( usize i = 0; i < kept.count; ++i ) {
        const uint64 p  = kept.data[i];
        kept.data[stay] = p;
        stay += moved[p >> 32] | moved[uint32( p )] ? 0 : 1;
      }
      usize a = stay, b = fresh.count, to = stay + fresh.count;
      if( to > kept.room ) {
        std::printf( "too many pairs\n" );
        std::abort();
      }
      kept.count = to;
      while( b > 0 ) {
        if( a > 0 && kept.data[a - 1] > fresh.data[b - 1] ) {
          kept.data[--to] = kept.data[--a];
        } else {
          kept.data[--to] = fresh.data[--b];
        }
      }
      for( uint32 i = 0; i < count; ++i ) {
        moved[gone[i]] = 0;
      }
      for( uint32 i = 0; i < s.turned_count; ++i ) {
        moved[s.turned[i]] = 0;
      }
      t.order += clock.tick();
    }
    for( usize i = 0; i < kept.count; ++i ) {
      const uint64 p      = kept.data[i];
      out.data[out.count] = p;
      out.count += meet( s.box[p >> 32], s.box[uint32( p )] ) ? 1 : 0;
    }
  }

  void run() {
    out.count        = 0;
    const usize mark = scratch.pos();
    clock.tick();
    if(
      s.turned_count > 0 &&
      ( method == method_grid || method == method_kd || method == method_wide )
    ) {
      list_bodies();
      build_fixed(); // they have no way to change one body
      wide_moving.count = 0;
      t.update += clock.tick();
    }
    switch( method ) {
      case method_brute: {
        brute();
      } break;
      case method_axis: {
        one_axis();
      } break;
      case method_grid: {
        grids();
      } break;
      case method_kd:
      case method_wide: {
        trees();
      } break;
      case method_two:
      case method_kept: {
        keep();
      } break;
      case method_count:
        break;
    }
    t.search += clock.tick();
    if(
      method == method_axis || method == method_grid || method == method_kd || method == method_wide
    ) {
      sort_pairs( out.data, out.count, scratch );
      t.order += clock.tick();
    }
    scratch.pop( scratch.pos() - mark );
    ++steps;
  }
};

// What many changes do to the trees of fixed bodies: the time to search them for every body, as
// built at once, made body by body, and after each body was taken out and put back `rounds` times.
static uint32 wear( uint32 n ) {
  Scene s( n + 1 );
  build( s, scene_asleep, n );
  mem::growing_arena memory( 1 << 20, 1 << 20, usize( 1 ) << 32 );
  uint32            *ids = memory.push_array<uint32>( s.count );
  for( uint32 i = 0; i < s.count; ++i ) {
    ids[i] = i;
  }
  WideTree         wide;
  TwoTree          two;
  Pairs            out;
  timer::Timer     clock;
  split_mix::Rng64 rng( 5 );
  usize            pairs = 0;
  uint32           wrong = 0;
  for( uint32 state = 0; state < 4; ++state ) {
    if( state == 0 ) {
      wide.build( ids, s.count, s.box, s.count );
    } else if( state == 1 ) {
      wide.build( ids, 0, s.box, s.count );
      two.start( s.count );
      for( uint32 i = 0; i < s.count; ++i ) {
        wide.insert( i, s.box[i] );
        two.insert( i, s.box[i] );
      }
    } else {
      const uint32 rounds = state == 2 ? 1 : 9;
      for( uint32 i = 0; i < rounds * s.count; ++i ) {
        const uint32 b = uint32( rng.next() % s.count );
        wide.remove( b );
        wide.insert( b, s.box[b] );
        two.remove( b );
        two.insert( b, s.box[b] );
      }
    }
    fp64 ms[2] = { 1e30, 1e30 };
    for( uint32 t = state == 0 ? 1 : 0; t < 2; ++t ) {
      for( uint32 again = 0; again < 5; ++again ) {
        out.count = 0;
        clock.tick();
        for( uint32 i = 0; i < s.count; ++i ) {
          const Taker all{ i, true, nullptr };
          t == 0 ? two.search( s.box[i], all, out ) : wide.search( s.box[i], all, out );
        }
        const fp64 took = 1000 * clock.tick();
        ms[t]           = took < ms[t] ? took : ms[t];
      }
      pairs = state == 0 ? out.count : pairs;
      wrong += out.count == pairs ? 0 : 1;
    }
    static const char *name[] =
      { "built at once", "body by body", "1 change each", "10 changes each" };
    std::printf(
      "%-16s %7u bodies | binary %8.3f | wide %8.3f ms\n", name[state], s.count,
      state == 0 ? 0.0 : ms[0], ms[1]
    );
  }
  return wrong;
}

static uint64 mix_pairs( uint64 h, const Pairs &p ) {
  for( usize j = 0; j < p.count; ++j ) {
    h = ( h ^ p.data[j] ) * 0x9E3779B97F4A7C15ull;
    h ^= h >> 32;
  }
  return h;
}

// How the kept wide tree is best rebuilt, with the gas at several speeds, with only a tenth of the
// room moving, and with stacks that wake and fall asleep. Checked against the wide tree in which
// every body is searched for in every step.
static uint32 flying( uint32 n ) {
  static const char *name[] =
    { "up to 1.7 m/s", "up to 17 m/s", "up to 50 m/s", "a tenth moving, up to 17 m/s", "waking" };
  static const fp64    speed[] = { 0.1, 1, 3, 1, 1 };
  static const Rebuild how[]   = { { 2, 1 }, { 1.5f, 8 }, { 1.5f, 16 }, { 1.5f, 32 }, { 0, 16 } };
  const uint32         steps = 150, ways = sizeof( how ) / sizeof( how[0] );
  uint32               wrong = 0;
  for( uint32 k = 0; k < 5; ++k ) {
    std::printf( "\n%s, %u bodies\n", name[k], n );
    uint64 expected = 0;
    for( uint32 w = 0; w <= ways; ++w ) { // the first is what the others are checked against
      Scene *s = new Scene( n + 1 );
      build( *s, k == 4 ? scene_waking : scene_gas, n );
      for( uint32 i = 0; i < s->count; ++i ) {
        const bool still = k == 3 && s->at[i].x > 0.8 * s->lower.x;
        s->velocity[i]   = still ? vec3( 0, 0, 0 ) : s->velocity[i] * speed[k];
      }
      split_mix::Rng64 rng( 3 );
      const Rebuild    r   = w == 0 ? Rebuild() : how[w - 1];
      Finder          *f   = new Finder( *s, w == 0 ? method_wide : method_kept, r );
      fp64             sum = 0, worst = 0;
      uint64           h = 0;
      for( uint32 i = 0; i < steps; ++i ) {
        const Times b = f->t;
        f->run();
        const Times &t  = f->t;
        const fp64   ms = 1000 * ( t.update - b.update + t.search - b.search + t.order - b.order );
        if( i > 0 ) { // the first step builds what later ones keep
          sum += ms;
          worst = ms > worst ? ms : worst;
        }
        h = mix_pairs( h ^ f->out.count, f->out );
        s->move( rng );
      }
      if( w == 0 ) {
        expected = h;
        std::printf( "searched afresh                   " );
      } else {
        wrong += h == expected ? 0 : 1;
        std::printf( "grown %.1f times, over %2u steps    ", fp64( r.grown ), r.steps );
      }
      std::printf(
        "%8.3f mean %8.3f worst, ms %4u rebuilds\n", sum / ( steps - 1 ), worst, f->rebuilt
      );
      std::fflush( stdout );
      delete f;
      delete s;
    }
  }
  return wrong;
}

int main( int argc, char **argv ) {
  const uint32 sizes[] = { 400, 2000, 10000, 100000 };
  std::printf( "ms per step, lower is better; build is once, for the fixed bodies\n" );
  std::printf(
    "%-7s %7s %7s %-18s %8s | %8s %8s %8s | %8s %9s %s\n", "scene", "bodies", "moving", "search",
    "build", "update", "search", "sort", "total", "pairs", "searched for"
  );
  uint32 wrong = 0;
  for( uint32 k = 0; k < scene_kinds; ++k ) {
    bool run = argc < 2;
    for( int i = 1; i < argc; ++i ) {
      run = run || std::strcmp( argv[i], scene_name[k] ) == 0;
    }
    if( !run ) {
      continue;
    }
    for( uint32 n : sizes ) {
      const uint32 steps = n >= 100000 ? 24 : 60, checked = n >= 100000 ? 2 : 20;
      // the brute-force lists first, as a count and a hash, of the first steps
      uint64 expected[20];
      usize  pairs = 0;
      for( uint32 m = 0; m < method_count; ++m ) {
        Scene           *s = new Scene( n + 1 );
        split_mix::Rng64 rng( 3 );
        build( *s, SceneKind( k ), n );
        Finder      *f     = new Finder( *s, Method( m ) );
        const bool   slow  = n >= 100000 && ( m == method_axis || m == method_grid );
        const uint32 last  = m == method_brute ? checked : slow ? 6 : steps;
        Times        after = {};
        for( uint32 i = 0; i < last; ++i ) {
          if( i == 1 ) {
            after = f->t; // the first step builds what later ones keep
          }
          f->run();
          const uint64 h = mix_pairs( f->out.count, f->out );
          if( m == method_brute ) {
            expected[i] = h;
            pairs       = f->out.count;
          } else if( i < checked && h != expected[i] ) {
            ++wrong;
          }
          s->move( rng );
        }
        const fp64 per = 1000.0 / ( last - 1 );
        const fp64 u   = ( f->t.update - after.update ) * per,
                   q   = ( f->t.search - after.search ) * per;
        const fp64 o   = ( f->t.order - after.order ) * per;
        std::printf(
          "%-7s %7u %7u %-18s %8.3f | %8.3f %8.3f %8.3f | %8.3f %9llu", scene_name[k], s->count,
          s->awake, method_name[m], 1000 * f->t.build, u, q, o, u + q + o, (unsigned long long)pairs
        );
        if( m == method_two || m == method_kept ) {
          const fp64 all = fp64( s->awake ) * ( last - 1 );
          std::printf( " %5.1f %%", 100 * ( f->searched - s->awake ) / all );
        }
        std::printf( "\n" );
        std::fflush( stdout );
        delete f;
        delete s;
      }
    }
  }
  bool worn = argc < 2, flown = argc < 2;
  for( int i = 1; i < argc; ++i ) {
    worn  = worn || std::strcmp( argv[i], "wear" ) == 0;
    flown = flown || std::strcmp( argv[i], "flying" ) == 0;
  }
  if( flown ) {
    std::printf( "\nrebuilding the kept wide tree\n" );
    wrong += flying( 5000 );
    wrong += flying( 100000 );
  }
  if( worn ) {
    std::printf( "\nsearching a tree of fixed bodies for each of them, after changes\n" );
    wrong += wear( 10000 );
    wrong += wear( 100000 );
  }
  std::printf( "\n%u lists differ from what they are checked against\n", wrong );
  return wrong == 0 ? 0 : 1;
}
