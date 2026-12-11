// Counting stand-ins for styx's types, so the kernels (kernels.h) can be instantiated once more to
// record what they compute: every operation becomes a node of a graph with the operation's name
// and the nodes its arguments came from. chains.cpp reads the operation counts per kernel from the
// graph (for the least-squares fit) and its critical path (for the latency model).
//
// The types hold no values, only the node that made them (-1: a constant). They define only the
// operations the kernels use, under the names of the cost classes in chains.cpp, so a kernel that
// uses anything else fails to compile instead of going uncounted. a - b counts as a + b, s * a as
// a * s, s / a as a / b: the same work.
#pragma once

#include "../../src/styx.h"

// The output cursor the kernels store their results through.
struct Out {
  unsigned char *p;
};

namespace cnt {

  struct Node {
    int op;
    int dep[4];
  };

  // The nodes in a block array, as their number isn't known before.
  struct Graph {
    styx::col::block_array<Node> nodes;
    explicit Graph( styx::mem::arena_ref a ) : nodes( a ) {}
  };

  // The graph being recorded (only during a counting run).
  inline Graph *&graph() {
    static Graph *g = nullptr;
    return g;
  }

  // The names of the cost classes, shared by both precisions; an operation's id is its index.
  // The names are the literals the operations below pass, kept as views, in an arena of their own
  // for the whole run.
  struct Names {
    styx::mem::growing_arena                 arena;
    styx::col::block_array<styx::col::str>   list;
    styx::col::hash_map<styx::col::str, int> ids;
    Names() : arena( 1 << 16, 1 << 16, 1 << 26 ), list( arena ), ids( arena ) {}
  };
  inline Names &names() {
    static Names n;
    return n;
  }
  inline styx::col::block_array<styx::col::str> &op_names() { return names().list; }
  inline int                                     op_id( styx::col::str name ) {
    Names     &n  = names();
    const int *id = n.ids.find( name );
    if( id != nullptr ) {
      return *id;
    }
    n.ids.insert( name, int( n.list.count ) );
    n.list.push( name );
    return int( n.list.count - 1 );
  }

  inline int node( const char *op, int a = -1, int b = -1, int c = -1, int d = -1 ) {
    Node n;
    n.op     = op_id( op );
    n.dep[0] = a;
    n.dep[1] = b;
    n.dep[2] = c;
    n.dep[3] = d;
    graph()->nodes.push( n );
    return int( graph()->nodes.count - 1 );
  }

  // Each type: the node that made the value. Scalars convert from literals as constants.
  struct S {
    int id;
    S() : id( -1 ) {}
    S( double ) : id( -1 ) {}
  };
#define CNT_TYPE( X ) \
  struct X {          \
    int id;           \
    X() : id( -1 ) {} \
  };
  // Vectors also convert from a scalar constant (every element the same), as styx's do.
#define CNT_VEC_TYPE( X )         \
  struct X {                      \
    int id;                       \
    X() : id( -1 ) {}             \
    explicit X( S ) : id( -1 ) {} \
  };
  CNT_VEC_TYPE( V2 )
  CNT_VEC_TYPE( V3 )
  CNT_VEC_TYPE( V4 )
#undef CNT_VEC_TYPE
  CNT_TYPE( Q )
  CNT_TYPE( M2 )
  CNT_TYPE( M3 )
  CNT_TYPE( M4 )
#undef CNT_TYPE

  template <class X> inline X make( int id ) {
    X x;
    x.id = id;
    return x;
  }

  // --- scalars ---------------------------------------------------------------------------------
  inline S operator+( S a, S b ) { return make<S>( node( "scalar +-*", a.id, b.id ) ); }
  inline S operator-( S a, S b ) { return make<S>( node( "scalar +-*", a.id, b.id ) ); }
  inline S operator*( S a, S b ) { return make<S>( node( "scalar +-*", a.id, b.id ) ); }
  inline S operator-( S a ) { return make<S>( node( "scalar +-*", a.id ) ); }
  inline S operator/( S a, S b ) { return make<S>( node( "scalar /", a.id, b.id ) ); }
  inline S sqrt_( S a ) { return make<S>( node( "scalar sqrt", a.id ) ); }
  inline S max_( S a, S b ) { return make<S>( node( "scalar min/max", a.id, b.id ) ); }
  inline S min_( S a, S b ) { return make<S>( node( "scalar min/max", a.id, b.id ) ); }
  inline S sign_of( S a ) { return make<S>( node( "scalar min/max", a.id ) ); }

  // --- vectors ---------------------------------------------------------------------------------
#define CNT_VEC( V, P )                                                                           \
  inline V operator+( V a, V b ) { return make<V>( node( P " a+b", a.id, b.id ) ); }              \
  inline V operator-( V a, V b ) { return make<V>( node( P " a+b", a.id, b.id ) ); }              \
  inline V operator-( V a ) { return make<V>( node( P " -a", a.id ) ); }                          \
  inline V operator*( V a, S s ) { return make<V>( node( P " a*s", a.id, s.id ) ); }              \
  inline V operator*( S s, V a ) { return make<V>( node( P " a*s", a.id, s.id ) ); }              \
  inline V operator/( V a, S s ) { return make<V>( node( P " a/s", a.id, s.id ) ); }              \
  inline V operator*( V a, V b ) { return make<V>( node( P " a*b", a.id, b.id ) ); }              \
  inline V operator/( V a, V b ) { return make<V>( node( P " a/b", a.id, b.id ) ); }              \
  inline V operator/( S s, V a ) { return make<V>( node( P " a/b", s.id, a.id ) ); }              \
  inline S dot( V a, V b ) { return make<S>( node( P " dot", a.id, b.id ) ); }                    \
  inline S len( V a ) { return make<S>( node( P " len", a.id ) ); }                               \
  inline V norm( V a ) { return make<V>( node( P " norm", a.id ) ); }                             \
  inline V clamp( V a, V lo, V hi ) { return make<V>( node( P " clamp", a.id, lo.id, hi.id ) ); } \
  inline V emin( V a, V b ) { return make<V>( node( P " emin/emax", a.id, b.id ) ); }             \
  inline V emax( V a, V b ) { return make<V>( node( P " emin/emax", a.id, b.id ) ); }             \
  inline S get_x( V a ) { return make<S>( node( P " element", a.id ) ); }                         \
  inline S get_y( V a ) { return make<S>( node( P " element", a.id ) ); }
  CNT_VEC( V2, "vec2" )
  CNT_VEC( V3, "vec3" )
  CNT_VEC( V4, "vec4" )
#undef CNT_VEC
  inline S  get_z( V3 a ) { return make<S>( node( "vec3 element", a.id ) ); }
  inline S  get_z( V4 a ) { return make<S>( node( "vec4 element", a.id ) ); }
  inline S  get_w( V4 a ) { return make<S>( node( "vec4 element", a.id ) ); }
  inline V3 cross( V3 a, V3 b ) { return make<V3>( node( "vec3 cross", a.id, b.id ) ); }
  inline V2 rot_90( V2 a ) { return make<V2>( node( "vec2 rot_90", a.id ) ); }
  inline V2 make_v2( S x, S y ) { return make<V2>( node( "vec2 build", x.id, y.id ) ); }
  inline V3 make_v3( S x, S y, S z ) { return make<V3>( node( "vec3 build", x.id, y.id, z.id ) ); }
  inline V4 make_v4( S x, S y, S z, S w ) {
    return make<V4>( node( "vec4 build", x.id, y.id, z.id, w.id ) );
  }
  inline V4 make_v4( V3 v, S w ) { return make<V4>( node( "vec4 from vec3", v.id, w.id ) ); }
  inline V3 xyz( V4 v ) { return make<V3>( node( "vec3 from vec4", v.id ) ); }

  // --- quaternions -----------------------------------------------------------------------------
  inline Q  operator*( Q a, Q b ) { return make<Q>( node( "quat a*b", a.id, b.id ) ); }
  inline Q  operator+( Q a, Q b ) { return make<Q>( node( "quat a+b", a.id, b.id ) ); }
  inline Q  operator*( Q a, S s ) { return make<Q>( node( "quat a*s", a.id, s.id ) ); }
  inline Q  operator*( S s, Q a ) { return make<Q>( node( "quat a*s", a.id, s.id ) ); }
  inline S  dot( Q a, Q b ) { return make<S>( node( "quat dot", a.id, b.id ) ); }
  inline Q  norm( Q a ) { return make<Q>( node( "quat norm", a.id ) ); }
  inline Q  conj( Q a ) { return make<Q>( node( "quat conj", a.id ) ); }
  inline V3 rotate( V3 v, Q q ) { return make<V3>( node( "quat rotate", v.id, q.id ) ); }
  inline V3 rotate_fast( V3 v, Q q ) { return make<V3>( node( "quat rotate_fast", v.id, q.id ) ); }
  inline Q  make_q( V3 v, S s ) { return make<Q>( node( "quat build", v.id, s.id ) ); }
  // A rotation about the x or y axis by an angle: one sin_cos and the build.
  inline Q rot_x( S a ) { return make<Q>( node( "quat from angle", a.id ) ); }
  inline Q rot_y( S a ) { return make<Q>( node( "quat from angle", a.id ) ); }

  // --- matrices --------------------------------------------------------------------------------
#define CNT_MAT( M, V, P )                                                           \
  inline M operator+( M a, M b ) { return make<M>( node( P " a+b", a.id, b.id ) ); } \
  inline M operator-( M a, M b ) { return make<M>( node( P " a+b", a.id, b.id ) ); } \
  inline M operator*( M a, S s ) { return make<M>( node( P " a*s", a.id, s.id ) ); } \
  inline M operator*( S s, M a ) { return make<M>( node( P " a*s", a.id, s.id ) ); } \
  inline M operator*( M a, M b ) { return make<M>( node( P " a*b", a.id, b.id ) ); } \
  inline V operator*( M m, V v ) { return make<V>( node( P " m*v", m.id, v.id ) ); } \
  inline V operator*( V v, M m ) { return make<V>( node( P " v*m", v.id, m.id ) ); } \
  inline M transpose( M a ) { return make<M>( node( P " transpose", a.id ) ); }      \
  inline S determinant( M a ) { return make<S>( node( P " determinant", a.id ) ); }  \
  inline M inverse( M a ) { return make<M>( node( P " inverse", a.id ) ); }
  CNT_MAT( M2, V2, "mat2" )
  CNT_MAT( M3, V3, "mat3" )
  CNT_MAT( M4, V4, "mat4" )
#undef CNT_MAT
  inline V3 get_row( M3 m, int ) { return make<V3>( node( "mat3 row", m.id ) ); }
  inline M2 make_m2( V2 a, V2 b ) { return make<M2>( node( "mat2 build", a.id, b.id ) ); }
  inline M3 make_m3( V3 a, V3 b, V3 c ) {
    return make<M3>( node( "mat3 build", a.id, b.id, c.id ) );
  }
  inline M4 make_m4( V4 a, V4 b, V4 c, V4 d ) {
    return make<M4>( node( "mat4 build", a.id, b.id, c.id, d.id ) );
  }

  // Loads from the input pools and stores of results (Out is chains.cpp's output cursor). Plain
  // overloads, so they win over chains.cpp's templates for the real types.
#define CNT_IO( X )                                                         \
  inline X    ld( const X & ) { return make<X>( node( "(input load)" ) ); } \
  inline void st( ::Out &, const X &x ) { node( "(result store)", x.id ); }
  CNT_IO( S )
  CNT_IO( V2 )
  CNT_IO( V3 )
  CNT_IO( V4 )
  CNT_IO( Q )
  CNT_IO( M2 )
  CNT_IO( M3 )
  CNT_IO( M4 )
#undef CNT_IO

} // namespace cnt
