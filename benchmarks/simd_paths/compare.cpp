// Puts the output of several simd_paths runs side by side.
#define _CRT_SECURE_NO_WARNINGS // fopen / sscanf on MSVC
//
//   compare [--title <text>] <level file> <scalar file> [<level file> <scalar file> ...]
//
// Each file holds what simd_paths prints: its CPU level, then one line per operation and mode
// (precision and mode, path, operation, ns). The files come in pairs: a SIMD level's run and the
// run of the scalar code it is compared with, usually built for the same CPU. The title is
// printed first (e.g. which CPU each build was for), then the levels that were skipped.
// For each precision and mode it prints one row per operation and four columns per level: the code
// the operation runs at the level (e.g. sse4, or avx512 for mat4), the time of the scalar code of
// its pair, the time of the level's code, and the level's speedup (scalar time / level time). A
// speedup near 1 means the hand-written SIMD gains nothing over what the compiler makes of the
// scalar code with the same instructions. A level whose code for a precision is the scalar code has
// no columns for that precision. Lines starting with "note\t" (the mixed benchmark's fit quality)
// are printed at the end, once per file, after the file's name and level.
#include <cstdio>
#include <cstring>
#include <new>

#include "../../src/styx.h"

using namespace styx;

// Everything lives in one arena for the whole run; nothing is freed.
struct Times {
  col::block_array<col::str>        ops;  // in order of appearance
  col::hash_map<col::str, double>   ns;   // ns[op]
  col::hash_map<col::str, col::str> path; // path[op]: the code that was timed, e.g. "sse4"
  explicit Times( mem::arena_ref a ) : ops( a ), ns( a ), path( a ) {}
};

struct Run {
  col::str                         file;
  col::str                         level;
  col::str                         skipped;    // why the level was not timed, or empty
  col::block_array<col::str>       precisions; // "float (batch)" ..., in order of appearance
  col::hash_map<col::str, Times *> times;      // times[precision]
  col::block_array<col::str>       notes;      // the "note\t" lines, without the prefix
  explicit Run( mem::arena_ref a ) : precisions( a ), times( a ), notes( a ) {}
};

// A T made in the arena from the arena.
template <class T> static T *make( mem::arena_ref a ) {
  return new( a.push_bytes( sizeof( T ), alignof( T ) ) ) T( a );
}

struct line_res {
  col::str line; // without its line ending
  bool     ok;   // false at the end of the file
};

// Reads one line of any length.
static line_res read_line( mem::arena_ref a, FILE *f ) {
  col::string_builder b( a );
  char                buf[512];
  bool                any = false;
  while( fgets( buf, sizeof( buf ), f ) ) {
    any = true;
    b.append( buf );
    const col::str_slice s = b.contents();
    if( s[s.size - 1] == '\n' ) {
      break;
    }
  }
  if( !any ) {
    return line_res{ col::str(), false };
  }
  col::str_slice s = b.contents();
  while( s.size != 0 && ( s[s.size - 1] == '\r' || s[s.size - 1] == '\n' ) ) {
    s = col::drop_last( s, 1 );
  }
  return line_res{ col::copy( a, s ), true };
}

// The run in a file, or null.
static Run *read_run( mem::arena_ref a, const char *file ) {
  FILE *f = fopen( file, "r" );
  if( !f ) {
    fprintf( stderr, "can't open %s\n", file );
    return nullptr;
  }
  Run *run  = make<Run>( a );
  run->file = col::copy( a, file );
  for( line_res r = read_line( a, f ); r.ok; r = read_line( a, f ) ) {
    const char *line = r.line.data;
    if( strncmp( line, "level\t", 6 ) == 0 ) {
      const col::cut_res c = col::cut( col::drop( r.line, 6 ), '\t' );
      run->level           = col::copy( a, c.before );
      run->skipped         = col::copy( a, c.after );
      continue;
    }
    if( strncmp( line, "note\t", 5 ) == 0 ) {
      run->notes.push( col::copy( a, col::drop( r.line, 5 ) ) );
      continue;
    }
    char   precision[32], path[32], op[64];
    double ns = 0;
    if( sscanf( line, "%31[^\t]\t%31[^\t]\t%63[^\t]\t%lf", precision, path, op, &ns ) != 4 ) {
      continue;
    }
    Times **tp = run->times.find( precision );
    if( tp == nullptr ) {
      const col::str key = col::copy( a, precision );
      run->precisions.push( key );
      tp = run->times.insert( key, make<Times>( a ) ).value;
    }
    Times  &t   = **tp;
    double *old = t.ns.find( op );
    if( old == nullptr ) {
      const col::str key = col::copy( a, op );
      t.ops.push( key );
      t.ns.insert( key, ns );
      t.path.insert( key, col::copy( a, path ) );
    } else {
      *old               = ns;
      *t.path.find( op ) = col::copy( a, path );
    }
  }
  fclose( f );
  if( run->level.size == 0 ) {
    fprintf( stderr, "%s has no level line (not simd_paths output?)\n", file );
    return nullptr;
  }
  return run;
}

struct Pair {
  const Run *simd;
  const Run *scalar;
};

// The scalar code's path is named after the precision: "float (batch)" -> "float".
static col::str_slice scalar_path( col::str_slice precision ) {
  return col::take( precision, col::find( precision, ' ' ) );
}

static void print_precision( mem::arena_ref a, col::str precision, col::slice<Pair> pairs ) {
  col::fixed_array<const Pair *> cols( a, pairs.count );
  for( size_t i = 0; i < pairs.count; ++i ) {
    Times *const *t = pairs[i].simd->times.find( precision );
    if( t == nullptr ) {
      continue;
    }
    // A level gets columns when any operation runs other code than the scalar code.
    for( const col::hash_map<col::str, col::str>::entry &p : ( *t )->path ) {
      if( p.value != scalar_path( precision ) ) {
        cols.push( &pairs[i] );
        break;
      }
    }
  }
  if( cols.count == 0 ) {
    return;
  }
  printf(
    "\n%s: ns per operation of the scalar code and each level's code, and the level's speedup\n",
    precision.data
  );
  // The first column as wide as the longest operation name, at least 18.
  const col::block_array<col::str> &ops   = ( *cols[0]->simd->times.find( precision ) )->ops;
  int                               width = 18;
  for( size_t o = 0; o < ops.count; ++o ) {
    if( int( ops[o].size ) + 2 > width ) {
      width = int( ops[o].size ) + 2;
    }
  }
  printf( "%-*s", width, "operation" );
  for( size_t c = 0; c < cols.count; ++c ) {
    printf( "%8s%9s%10s%7s", "code", "scalar", cols[c]->simd->level.data, "x" );
  }
  printf( "\n" );
  for( size_t o = 0; o < ops.count; ++o ) {
    printf( "%-*s", width, ops[o].data );
    for( size_t c = 0; c < cols.count; ++c ) {
      const Times    &simd = **cols[c]->simd->times.find( precision );
      const double   *t    = simd.ns.find( ops[o] );
      const col::str *p    = simd.path.find( ops[o] );
      printf( "%8s", p == nullptr ? "-" : p->data );
      double        sc     = 0;
      bool          has_sc = false;
      Times *const *st     = cols[c]->scalar->times.find( precision );
      if( st != nullptr ) {
        const double *s = ( *st )->ns.find( ops[o] );
        if( s != nullptr ) {
          sc     = *s;
          has_sc = true;
        }
      }
      if( has_sc ) {
        printf( "%9.2f", sc );
      } else {
        printf( "%9s", "-" );
      }
      // The speedup only for positive times (the mixed benchmark's fitted costs can be 0 or less).
      if( t == nullptr ) {
        printf( "%10s%7s", "-", "-" );
      } else if( !has_sc || sc <= 0 || *t <= 0 ) {
        printf( "%10.2f%7s", *t, "-" );
      } else {
        printf( "%10.2f%7.2f", *t, sc / *t );
      }
    }
    printf( "\n" );
  }
}

// The notes of every file, each file once (a scalar run can be paired with several levels).
static void print_notes( mem::arena_ref a, col::slice<Pair> pairs ) {
  col::fixed_array<const Run *> runs( a, 2 * pairs.count );
  for( size_t i = 0; i < pairs.count; ++i ) {
    runs.push( pairs[i].simd );
    runs.push( pairs[i].scalar );
  }
  col::hash_map<col::str, char> done( a );
  bool                          header = false;
  for( size_t r = 0; r < runs.count; ++r ) {
    if( runs[r]->notes.count == 0 || done.contains( runs[r]->file ) ) {
      continue;
    }
    done.insert( runs[r]->file, 1 );
    if( !header ) {
      printf( "\nnotes\n" );
      header = true;
    }
    // The file's name without its folders.
    const col::str file  = runs[r]->file;
    size_t         start = file.size;
    while( start != 0 && file[start - 1] != '/' && file[start - 1] != '\\' ) {
      --start;
    }
    for( size_t n = 0; n < runs[r]->notes.count; ++n ) {
      printf( "%s (%s): %s\n", runs[r]->level.data, file.data + start, runs[r]->notes[n].data );
    }
  }
}

int main( int argc, char **argv ) {
  mem::growing_arena             arena( 1 << 20, 1 << 20, size_t( 1 ) << 32 );
  mem::arena_ref                 a     = arena;
  const char                    *title = 0;
  col::fixed_array<const char *> files( a, size_t( argc ) );
  for( int i = 1; i < argc; ++i ) {
    if( strcmp( argv[i], "--title" ) == 0 && i + 1 < argc ) {
      title = argv[++i];
    } else {
      files.push( argv[i] );
    }
  }
  if( files.count == 0 || files.count % 2 != 0 ) {
    fprintf(
      stderr, "usage: compare [--title <text>] <level file> <scalar file> "
              "[<level file> <scalar file> ...]\n"
    );
    return 2;
  }
  if( title ) {
    printf( "%s\n", title );
  }
  col::fixed_array<Pair> pairs( a, files.count / 2 );
  for( size_t i = 0; i < files.count; i += 2 ) {
    Pair p;
    p.simd = read_run( a, files[i] );
    if( p.simd == nullptr ) {
      return 1;
    }
    p.scalar = read_run( a, files[i + 1] );
    if( p.scalar == nullptr ) {
      return 1;
    }
    if( p.simd->skipped.size != 0 ) {
      printf( "%s: %s\n", p.simd->level.data, p.simd->skipped.data );
      continue;
    }
    if( p.scalar->skipped.size != 0 ) {
      printf( "%s: its scalar build was %s\n", p.simd->level.data, p.scalar->skipped.data );
      continue;
    }
    pairs.push( p );
  }
  if( pairs.count == 0 ) {
    return 0;
  }
  // Precisions and modes in the order the first level printed them.
  for( size_t i = 0; i < pairs[0].simd->precisions.count; ++i ) {
    print_precision( a, pairs[0].simd->precisions[i], view( pairs ) );
  }
  print_notes( a, view( pairs ) );
  return 0;
}
