// Writes the programs of the mixed benchmark (mixed.cpp) to the file named on the command line.
#define _CRT_SECURE_NO_WARNINGS // fopen on MSVC
//
//   generate <output file> [<programs> [<seed> [<min ops> <max ops>]]]
//
// Defaults: 1920 programs, seed 20261205, 4 to 8 operations per program (longer programs fit
// worse, see README.md).
//
// Each program is a straight-line run of randomly chosen styx operations, written as one function
// template (instantiated for float and double types) whose loop runs the program on NI inputs per
// pass. An operation's arguments are earlier results of the right type (preferably unused ones, so
// results flow from operation to operation as in real code) or fresh loads from mixed.cpp's input
// pools; divisors and clamp bounds always come from their own pools, so values stay in range.
//
// Nothing a program computes may be dead code the optimiser could remove: every result is either
// read by a later operation or stored to the output at the end (mixed.cpp checksums the output).
// Two things the compiler could merge or fold are never generated: the same operation on the same
// arguments twice (also with swapped arguments of a commutative operation), and transpose of a
// transpose. So every counted operation is computed.
//
// Besides the programs, the file holds each program's operation counts, its loads and stores, and
// the operation names, for the least-squares fit in mixed.cpp. The output depends only on the
// arguments (own random generator, no std distributions), so every compiler gets the same programs.
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../../src/styx.h"

using namespace styx;

// Value types, and the names of their input pools in mixed.cpp.
enum Type { S, V2, V3, V4, Q, M2, M3, M4, TYPES };
static const char *const type_name[TYPES]    = { "S", "V2", "V3", "V4", "Q", "M2", "M3", "M4" };
static const char *const pool_name[TYPES]    = { "s", "v2", "v3", "v4", "q", "m2", "m3", "m4" };
static const int         double_bytes[TYPES] = { 8, 32, 32, 32, 32, 64, 96, 128 };

static const int SLOTS       = 4;    // inputs per type per input index (mixed.cpp: Inputs)
static const int BOUND_SLOTS = 2;    // divisor, lower and upper clamp bound inputs per vector type
static const int OUT_BYTES   = 1024; // stored results per input index (mixed.cpp: OUT_STRIDE)

// Argument kinds: a value of the type (earlier result or fresh load), or a load from the type's
// divisor ('p', elements in [1, 2]), lower bound ('l') or upper bound ('h') pool.
struct Op {
  const char *name;
  Type        result;
  const char *expr; // %0, %1, %2: the arguments
  int         args;
  Type        type[3];
  char        kind[3];
  bool        commutative;
};

#define VEC_OPS( N, V )                                                                  \
  { "vec" N " a+b", V, "%0 + %1", 2, { V, V }, { 't', 't' }, true },                     \
    { "vec" N " a*s", V, "%0 * %1", 2, { V, S }, { 't', 't' }, false },                  \
    { "vec" N " a/b", V, "%0 / %1", 2, { V, V }, { 't', 'p' }, false },                  \
    { "vec" N " dot", S, "dot( %0, %1 )", 2, { V, V }, { 't', 't' }, true },             \
    { "vec" N " len", S, "len( %0 )", 1, { V }, { 't' }, false },                        \
    { "vec" N " norm", V, "norm( %0 )", 1, { V }, { 't' }, false }, {                    \
    "vec" N " clamp", V, "clamp( %0, %1, %2 )", 3, { V, V, V }, { 't', 'l', 'h' }, false \
  }

#define MAT_OPS( N, M, V )                                                          \
  { "mat" N " a+b", M, "%0 + %1", 2, { M, M }, { 't', 't' }, true },                \
    { "mat" N " a*s", M, "%0 * %1", 2, { M, S }, { 't', 't' }, false },             \
    { "mat" N " a*b", M, "%0 * %1", 2, { M, M }, { 't', 't' }, false },             \
    { "mat" N " m*v", V, "%0 * %1", 2, { M, V }, { 't', 't' }, false },             \
    { "mat" N " v*m", V, "%0 * %1", 2, { V, M }, { 't', 't' }, false },             \
    { "mat" N " transpose", M, "transpose( %0 )", 1, { M }, { 't' }, false },       \
    { "mat" N " determinant", S, "determinant( %0 )", 1, { M }, { 't' }, false }, { \
    "mat" N " inverse", M, "inverse( %0 )", 1, { M }, { 't' }, false                \
  }

// In simd_paths' order, so the tables line up.
static const Op ops[] = {
  VEC_OPS( "2", V2 ),
  { "vec3 a+b", V3, "%0 + %1", 2, { V3, V3 }, { 't', 't' }, true },
  { "vec3 a*s", V3, "%0 * %1", 2, { V3, S }, { 't', 't' }, false },
  { "vec3 a/b", V3, "%0 / %1", 2, { V3, V3 }, { 't', 'p' }, false },
  { "vec3 dot", S, "dot( %0, %1 )", 2, { V3, V3 }, { 't', 't' }, true },
  { "vec3 cross", V3, "cross( %0, %1 )", 2, { V3, V3 }, { 't', 't' }, false },
  { "vec3 len", S, "len( %0 )", 1, { V3 }, { 't' }, false },
  { "vec3 norm", V3, "norm( %0 )", 1, { V3 }, { 't' }, false },
  { "vec3 clamp", V3, "clamp( %0, %1, %2 )", 3, { V3, V3, V3 }, { 't', 'l', 'h' }, false },
  VEC_OPS( "4", V4 ),
  { "quat a*b", Q, "%0 * %1", 2, { Q, Q }, { 't', 't' }, false },
  { "quat norm", Q, "norm( %0 )", 1, { Q }, { 't' }, false },
  { "quat rotate", V3, "rotate( %0, %1 )", 2, { V3, Q }, { 't', 't' }, false },
  MAT_OPS( "2", M2, V2 ),
  MAT_OPS( "3", M3, V3 ),
  MAT_OPS( "4", M4, V4 ),
};
static const int OPS = int( sizeof( ops ) / sizeof( ops[0] ) );

// xorshift64*: the same numbers with every compiler.
static unsigned long long rng_state = 1;
static unsigned           next() {
  rng_state ^= rng_state >> 12;
  rng_state ^= rng_state << 25;
  rng_state ^= rng_state >> 27;
  return unsigned( ( rng_state * 0x2545F4914F6CDD1DULL ) >> 32 );
}
static int  below( int n ) { return int( next() % unsigned( n ) ); }
static bool chance( int percent ) { return below( 100 ) < percent; }

struct Var {
  col::str name;
  Type     type;
  bool     used;
  bool     transposed; // the result of a transpose
};

struct Program {
  col::slice<col::str> lines; // the loop body, in the program arena
  int                  counts[OPS];
  int                  loads;
  int                  stores;
};

struct made {
  Program program;
  bool    ok; // false if its unused results need more than OUT_BYTES
};

// A program's working state: its variables, what it computed and loaded, and its lines. All in
// the scratch arena, which is reset for each program.
struct Builder {
  mem::arena_ref                    scratch;
  col::block_array<Var>             vars;     // results and fresh loads, in order
  col::hash_map<col::str, char>     computed; // expressions already computed
  col::hash_map<col::str, col::str> loaded; // "pool[slot]" loaded so far -> the variable holding it
  col::block_array<col::str>        lines;  // the loop body
  Program                           p;

  explicit Builder( mem::arena_ref s )
  : scratch( s ), vars( s ), computed( s ), loaded( s ), lines( s ) {
    memset( p.counts, 0, sizeof( p.counts ) );
    p.loads  = 0;
    p.stores = 0;
  }

  // The variable holding pool[slot], loaded on first use.
  col::str load( col::str_slice pool, int slot, Type t ) {
    col::string_builder b( scratch );
    b.append( pool );
    b.append( '[' );
    b.append_int( slot );
    b.append( ']' );
    const col::str  key  = b.finish();
    const col::str *have = loaded.find( key );
    if( have != nullptr ) {
      return *have;
    }
    b.append( 'l' );
    b.append_int( int64( loaded.count ) );
    const col::str name = b.finish();
    loaded.insert( key, name );
    b.append( "const " );
    b.append( type_name[t] );
    b.append( ' ' );
    b.append( name );
    b.append( " = in." );
    b.append( pool );
    b.append( '[' );
    b.append_int( slot );
    b.append( "][i];" );
    lines.push( b.finish() );
    p.loads++;
    return name;
  }
};

// One program of `length` operations; its lines are copied into `keep`, the rest stays in
// `scratch`.
static made make_program( mem::arena_ref keep, mem::arena_ref scratch, int length ) {
  Builder             g( scratch );
  col::string_builder b( scratch );

  int results = 0;
  for( int n = 0; n < length; ++n ) {
    for( int attempt = 0;; ++attempt ) {
      if( attempt > 1000 ) {
        return made{ g.p, false };
      }
      const Op &op = ops[below( OPS )];
      col::str  arg[3];
      int       arg_var[3] = { -1, -1, -1 };
      bool      ok         = true;
      for( int a = 0; a < op.args; ++a ) {
        Type t = op.type[a];
        if( op.kind[a] != 't' ) {
          b.append( pool_name[t] );
          b.append( op.kind[a] == 'p' ? "p" : op.kind[a] == 'l' ? "lo" : "hi" );
          const col::str pool = b.finish();
          arg[a]              = g.load( pool, below( BOUND_SLOTS ), t );
          continue;
        }
        col::fixed_array<int> all( scratch, g.vars.count ), unused( scratch, g.vars.count );
        for( size_t v = 0; v < g.vars.count; ++v ) {
          if( g.vars[v].type == t ) {
            all.push( int( v ) );
            if( !g.vars[v].used ) {
              unused.push( int( v ) );
            }
          }
        }
        if( all.count == 0 || chance( 25 ) ) {
          // A fresh load; scalars from their pool are positive, in [0.5, 2].
          const col::str name = g.load( pool_name[t], below( SLOTS ), t );
          arg[a]              = name;
          bool known          = false;
          for( size_t v = 0; v < g.vars.count; ++v ) {
            if( g.vars[v].name == name ) {
              arg_var[a] = int( v );
              known      = true;
            }
          }
          if( !known ) {
            Var v;
            v.name       = name;
            v.type       = t;
            v.used       = true; // a load needs no store
            v.transposed = false;
            g.vars.push( v );
            arg_var[a] = int( g.vars.count ) - 1;
          }
          continue;
        }
        int v      = unused.count != 0 && chance( 75 ) ? unused[below( int( unused.count ) )] :
                                                         all[below( int( all.count ) )];
        arg[a]     = g.vars[v].name;
        arg_var[a] = v;
      }
      // transpose( transpose( x ) ) folds to x.
      if( strstr( op.name, "transpose" ) && arg_var[0] >= 0 && g.vars[arg_var[0]].transposed ) {
        ok = false;
      }
      // The same expression twice would be computed once.
      const int order[2][3] = { { 0, 1, 2 }, { 1, 0, 2 } };
      col::str  key[2];
      for( int k = 0; k < 2; ++k ) {
        b.append( op.name );
        b.append( '(' );
        b.append( arg[order[k][0]] );
        b.append( ',' );
        b.append( arg[order[k][1]] );
        b.append( ',' );
        b.append( arg[order[k][2]] );
        b.append( ')' );
        key[k] = b.finish();
      }
      if( g.computed.contains( key[0] ) || ( op.commutative && g.computed.contains( key[1] ) ) ) {
        ok = false;
      }
      if( !ok ) {
        continue;
      }
      g.computed.insert( key[0], 1 );
      for( int a = 0; a < op.args; ++a ) {
        if( arg_var[a] >= 0 ) {
          g.vars[arg_var[a]].used = true;
        }
      }
      b.append( 't' );
      b.append_int( results++ );
      const col::str name = b.finish();
      b.append( "const " );
      b.append( type_name[op.result] );
      b.append( ' ' );
      b.append( name );
      b.append( " = " );
      for( const char *c = op.expr; *c; ++c ) {
        if( c[0] == '%' && c[1] >= '0' && c[1] <= '2' ) {
          b.append( arg[c[1] - '0'] );
          ++c;
        } else {
          b.append( *c );
        }
      }
      b.append( "; // " );
      b.append( op.name );
      g.lines.push( b.finish() );
      Var v;
      v.name       = name;
      v.type       = op.result;
      v.used       = false;
      v.transposed = strstr( op.name, "transpose" ) != 0;
      g.vars.push( v );
      g.p.counts[&op - ops]++;
      break;
    }
  }
  // Every result no operation read is stored, so nothing is dead.
  int offset = 0;
  for( size_t v = 0; v < g.vars.count; ++v ) {
    if( g.vars[v].used ) {
      continue;
    }
    int bytes = double_bytes[g.vars[v].type];
    int align = bytes >= 64 ? 64 : bytes;
    offset    = ( offset + align - 1 ) / align * align;
    if( offset + bytes > OUT_BYTES ) {
      return made{ g.p, false };
    }
    b.append( "store( o + " );
    b.append_int( offset );
    b.append( ", " );
    b.append( g.vars[v].name );
    b.append( " );" );
    g.lines.push( b.finish() );
    offset += bytes;
    g.p.stores++;
  }
  // The lines into the program arena; the scratch arena is reset for the next program.
  g.p.lines = col::slice<col::str>{ keep.push_array<col::str>( g.lines.count ), g.lines.count };
  for( size_t l = 0; l < g.lines.count; ++l ) {
    g.p.lines[l] = copy( keep, g.lines[l] );
  }
  return made{ g.p, true };
}

int main( int argc, char **argv ) {
  if( argc < 2 ) {
    fprintf(
      stderr, "usage: generate <output file> [<programs> [<seed> [<min ops> <max ops>]]]\n"
    );
    return 2;
  }
  int programs = argc > 2 ? atoi( argv[2] ) : 1920;
  rng_state    = argc > 3 ? strtoull( argv[3], 0, 10 ) : 20261205;
  int min_ops  = argc > 5 ? atoi( argv[4] ) : 4;
  int max_ops  = argc > 5 ? atoi( argv[5] ) : 8;
  if( rng_state == 0 ) {
    rng_state = 1;
  }
  FILE *f = fopen( argv[1], "wb" );
  if( !f ) {
    fprintf( stderr, "can't write %s\n", argv[1] );
    return 1;
  }
  mem::growing_arena        keep( 1 << 20, 1 << 20, size_t( 1 ) << 32 );    // the programs
  mem::growing_arena        scratch( 1 << 20, 1 << 20, size_t( 1 ) << 30 ); // one at a time
  col::fixed_array<Program> list( keep, size_t( programs ) );
  while( int( list.count ) < programs ) {
    scratch.reset();
    const made m = make_program( keep, scratch, min_ops + below( max_ops - min_ops + 1 ) );
    if( m.ok ) {
      list.push( m.program );
    }
  }
  fprintf( f, "// Generated by benchmarks/mixed/generate.cpp; don't edit.\n\n" );
  fprintf(
    f, "static const int MIXED_PROGRAMS = %d;\nstatic const int MIXED_OPS = %d;\n\n", programs, OPS
  );
  fprintf( f, "static const char *const mixed_op_names[MIXED_OPS] = {\n" );
  for( int o = 0; o < OPS; ++o ) {
    fprintf( f, "  \"%s\",\n", ops[o].name );
  }
  fprintf( f, "};\n\n" );
  fprintf( f, "// Per program: the count of each operation, then its loads and stores.\n" );
  fprintf( f, "static const unsigned char mixed_counts[MIXED_PROGRAMS][MIXED_OPS + 2] = {\n" );
  for( size_t i = 0; i < list.count; ++i ) {
    fprintf( f, "  {" );
    for( int o = 0; o < OPS; ++o ) {
      fprintf( f, " %d,", list[i].counts[o] );
    }
    fprintf( f, " %d, %d },\n", list[i].loads, list[i].stores );
  }
  fprintf( f, "};\n\n" );
  for( size_t i = 0; i < list.count; ++i ) {
    fprintf(
      f,
      "template <class T> MIXED_NOINLINE void mixed_program_%d( const Inputs<T> &in, unsigned char "
      "*out, int passes ) {\n",
      int( i )
    );
    fprintf( f, "  MIXED_TYPES( T )\n" );
    fprintf( f, "  for( int pass = 0; pass < passes; ++pass ) {\n" );
    fprintf( f, "    MIXED_NO_VECTORIZE\n" );
    fprintf( f, "    for( int i = 0; i < NI; ++i ) {\n" );
    fprintf( f, "      unsigned char *o = out + i * OUT_STRIDE;\n" );
    for( size_t l = 0; l < list[i].lines.count; ++l ) {
      fprintf( f, "      %s\n", list[i].lines[l].data );
    }
    fprintf( f, "    }\n    MIXED_CLOBBER();\n  }\n}\n\n" );
  }
  fprintf(
    f, "template <class T> void mixed_run( int p, const Inputs<T> &in, unsigned char *out, int "
       "passes ) {\n"
  );
  fprintf( f, "  switch( p ) {\n" );
  for( size_t i = 0; i < list.count; ++i ) {
    fprintf(
      f, "  case %d: {\n    mixed_program_%d<T>( in, out, passes );\n    break;\n  }\n", int( i ),
      int( i )
    );
  }
  fprintf( f, "  }\n}\n" );
  fclose( f );
  return 0;
}
