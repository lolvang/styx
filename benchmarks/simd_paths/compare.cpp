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
#include <map>
#include <string>
#include <vector>

struct Times {
  std::vector<std::string>           ops;  // in order of appearance
  std::map<std::string, double>      ns;   // ns[op]
  std::map<std::string, std::string> path; // path[op]: the code that was timed, e.g. "sse4"
};

struct Run {
  std::string                  file;
  std::string                  level;
  std::string                  skipped;    // why the level was not timed, or empty
  std::vector<std::string>     precisions; // "float (batch)" ..., in order of appearance
  std::map<std::string, Times> times;      // times[precision]
  std::vector<std::string>     notes;      // the "note\t" lines, without the prefix
};

// Reads one line of any length into s, without its line ending. False at the end of the file.
static bool read_line( FILE *f, std::string &s ) {
  s.clear();
  char buf[512];
  while( fgets( buf, sizeof( buf ), f ) ) {
    s += buf;
    if( !s.empty() && s.back() == '\n' ) {
      break;
    }
  }
  if( s.empty() ) {
    return false;
  }
  s.erase( s.find_last_not_of( "\r\n" ) + 1 );
  return true;
}

static bool read_run( const char *file, Run &run ) {
  FILE *f = fopen( file, "r" );
  if( !f ) {
    fprintf( stderr, "can't open %s\n", file );
    return false;
  }
  run.file = file;
  std::string text;
  while( read_line( f, text ) ) {
    const char *line = text.c_str();
    if( strncmp( line, "level\t", 6 ) == 0 ) {
      const char *rest = line + 6;
      const char *tab  = strchr( rest, '\t' );
      run.level        = tab ? std::string( rest, tab ) : std::string( rest );
      run.skipped      = tab ? std::string( tab + 1 ) : std::string();
      continue;
    }
    if( strncmp( line, "note\t", 5 ) == 0 ) {
      run.notes.push_back( line + 5 );
      continue;
    }
    char   precision[32], path[32], op[64];
    double ns = 0;
    if( sscanf( line, "%31[^\t]\t%31[^\t]\t%63[^\t]\t%lf", precision, path, op, &ns ) != 4 ) {
      continue;
    }
    if( run.times.count( precision ) == 0 ) {
      run.precisions.push_back( precision );
    }
    Times &t   = run.times[precision];
    t.path[op] = path;
    if( t.ns.count( op ) == 0 ) {
      t.ops.push_back( op );
    }
    t.ns[op] = ns;
  }
  fclose( f );
  if( run.level.empty() ) {
    fprintf( stderr, "%s has no level line (not simd_paths output?)\n", file );
    return false;
  }
  return true;
}

struct Pair {
  Run simd;
  Run scalar;
};

// The scalar code's path is named after the precision: "float (batch)" -> "float".
static std::string scalar_path( const std::string &precision ) {
  return precision.substr( 0, precision.find( ' ' ) );
}

static void print_precision( const std::string &precision, const std::vector<Pair> &pairs ) {
  std::vector<const Pair *> cols;
  for( size_t i = 0; i < pairs.size(); ++i ) {
    std::map<std::string, Times>::const_iterator t = pairs[i].simd.times.find( precision );
    if( t == pairs[i].simd.times.end() ) {
      continue;
    }
    // A level gets columns when any operation runs other code than the scalar code.
    for( std::map<std::string, std::string>::const_iterator p = t->second.path.begin();
         p != t->second.path.end(); ++p ) {
      if( p->second != scalar_path( precision ) ) {
        cols.push_back( &pairs[i] );
        break;
      }
    }
  }
  if( cols.empty() ) {
    return;
  }
  printf(
    "\n%s: ns per operation of the scalar code and each level's code, and the level's speedup\n",
    precision.c_str()
  );
  // The first column as wide as the longest operation name, at least 18.
  const std::vector<std::string> &ops   = cols[0]->simd.times.at( precision ).ops;
  int                             width = 18;
  for( size_t o = 0; o < ops.size(); ++o ) {
    if( int( ops[o].size() ) + 2 > width ) {
      width = int( ops[o].size() ) + 2;
    }
  }
  printf( "%-*s", width, "operation" );
  for( size_t c = 0; c < cols.size(); ++c ) {
    printf( "%8s%9s%10s%7s", "code", "scalar", cols[c]->simd.level.c_str(), "x" );
  }
  printf( "\n" );
  for( size_t o = 0; o < ops.size(); ++o ) {
    printf( "%-*s", width, ops[o].c_str() );
    for( size_t c = 0; c < cols.size(); ++c ) {
      const Times                                       &simd = cols[c]->simd.times.at( precision );
      std::map<std::string, double>::const_iterator      t    = simd.ns.find( ops[o] );
      std::map<std::string, std::string>::const_iterator p    = simd.path.find( ops[o] );
      printf( "%8s", p == simd.path.end() ? "-" : p->second.c_str() );
      double                                       sc     = 0;
      bool                                         has_sc = false;
      std::map<std::string, Times>::const_iterator st     = cols[c]->scalar.times.find( precision );
      if( st != cols[c]->scalar.times.end() ) {
        std::map<std::string, double>::const_iterator s = st->second.ns.find( ops[o] );
        if( s != st->second.ns.end() ) {
          sc     = s->second;
          has_sc = true;
        }
      }
      if( has_sc ) {
        printf( "%9.2f", sc );
      } else {
        printf( "%9s", "-" );
      }
      // The speedup only for positive times (the mixed benchmark's fitted costs can be 0 or less).
      if( t == simd.ns.end() ) {
        printf( "%10s%7s", "-", "-" );
      } else if( !has_sc || sc <= 0 || t->second <= 0 ) {
        printf( "%10.2f%7s", t->second, "-" );
      } else {
        printf( "%10.2f%7.2f", t->second, sc / t->second );
      }
    }
    printf( "\n" );
  }
}

// The notes of every file, each file once (a scalar run can be paired with several levels).
static void print_notes( const std::vector<Pair> &pairs ) {
  std::vector<const Run *> runs;
  for( size_t i = 0; i < pairs.size(); ++i ) {
    runs.push_back( &pairs[i].simd );
    runs.push_back( &pairs[i].scalar );
  }
  std::vector<std::string> done;
  bool                     header = false;
  for( size_t r = 0; r < runs.size(); ++r ) {
    if( runs[r]->notes.empty() ) {
      continue;
    }
    bool seen = false;
    for( size_t d = 0; d < done.size(); ++d ) {
      if( done[d] == runs[r]->file ) {
        seen = true;
      }
    }
    if( seen ) {
      continue;
    }
    done.push_back( runs[r]->file );
    if( !header ) {
      printf( "\nnotes\n" );
      header = true;
    }
    std::string name  = runs[r]->file;
    size_t      slash = name.find_last_of( "/\\" );
    if( slash != std::string::npos ) {
      name = name.substr( slash + 1 );
    }
    for( size_t n = 0; n < runs[r]->notes.size(); ++n ) {
      printf( "%s (%s): %s\n", runs[r]->level.c_str(), name.c_str(), runs[r]->notes[n].c_str() );
    }
  }
}

int main( int argc, char **argv ) {
  const char               *title = 0;
  std::vector<const char *> files;
  for( int i = 1; i < argc; ++i ) {
    if( strcmp( argv[i], "--title" ) == 0 && i + 1 < argc ) {
      title = argv[++i];
    } else {
      files.push_back( argv[i] );
    }
  }
  if( files.empty() || files.size() % 2 != 0 ) {
    fprintf(
      stderr, "usage: compare [--title <text>] <level file> <scalar file> "
              "[<level file> <scalar file> ...]\n"
    );
    return 2;
  }
  if( title ) {
    printf( "%s\n", title );
  }
  std::vector<Pair> pairs;
  for( size_t i = 0; i < files.size(); i += 2 ) {
    Pair p;
    if( !read_run( files[i], p.simd ) || !read_run( files[i + 1], p.scalar ) ) {
      return 1;
    }
    if( !p.simd.skipped.empty() ) {
      printf( "%s: %s\n", p.simd.level.c_str(), p.simd.skipped.c_str() );
      continue;
    }
    if( !p.scalar.skipped.empty() ) {
      printf( "%s: its scalar build was %s\n", p.simd.level.c_str(), p.scalar.skipped.c_str() );
      continue;
    }
    pairs.push_back( p );
  }
  if( pairs.empty() ) {
    return 0;
  }
  // Precisions and modes in the order the first level printed them.
  for( size_t i = 0; i < pairs[0].simd.precisions.size(); ++i ) {
    print_precision( pairs[0].simd.precisions[i], pairs );
  }
  print_notes( pairs );
  return 0;
}
