// Puts the output of several simd_paths runs side by side.
#define _CRT_SECURE_NO_WARNINGS // fopen / sscanf on MSVC
//
//   compare [--title <text>] <results file> [<results file> ...] [--scalar <results file>]
//
// Each file holds the lines simd_paths prints (precision and mode, path, operation, ns). With
// --scalar, the scalar paths' times come only from that file, which can be built for another CPU
// than the SIMD paths' files. A path timed by more than one file (sse4 by the v3 and avx builds)
// keeps the time from the first file that has it. The title is printed first (e.g. which CPU each
// build was for).
// For each precision and mode it prints one row per operation: the time on every path, then for
// every SIMD path its speedup over the scalar path (scalar time / path time). A speedup near 1
// means the hand-written SIMD gains nothing over what the compiler makes of the scalar code.
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

struct Precision {
  std::string                                          name;
  std::string                                          scalar_path; // "float" or "double"
  std::vector<std::string>                             paths;       // in order of appearance
  std::vector<std::string>                             ops;         // in order of appearance
  std::map<std::string, std::map<std::string, double>> ns;          // ns[op][path]
};

static Precision *find_or_add( std::vector<Precision> &all, const std::string &name ) {
  for( size_t i = 0; i < all.size(); ++i ) {
    if( all[i].name == name ) {
      return &all[i];
    }
  }
  Precision p;
  p.name        = name;
  p.scalar_path = name.substr( 0, name.find( ' ' ) ); // named after the precision: "float (batch)"
  all.push_back( p );
  return &all.back();
}

static void add_unique( std::vector<std::string> &list, const std::string &s ) {
  for( size_t i = 0; i < list.size(); ++i ) {
    if( list[i] == s ) {
      return;
    }
  }
  list.push_back( s );
}

// scalar_file: 1 = the --scalar file (scalar paths only), 0 = a SIMD paths' file (scalar paths
// skipped), -1 = no --scalar file given (everything kept).
static bool read_file( const char *file, int scalar_file, std::vector<Precision> &all ) {
  FILE *f = fopen( file, "r" );
  if( !f ) {
    fprintf( stderr, "can't open %s\n", file );
    return false;
  }
  char line[256];
  while( fgets( line, sizeof( line ), f ) ) {
    char   precision[32], path[32], op[64];
    double ns = 0;
    if( sscanf( line, "%31[^\t]\t%31[^\t]\t%63[^\t]\t%lf", precision, path, op, &ns ) != 4 ) {
      continue;
    }
    Precision *p         = find_or_add( all, precision );
    bool       is_scalar = p->scalar_path == path;
    if( ( scalar_file == 1 && !is_scalar ) || ( scalar_file == 0 && is_scalar ) ) {
      continue;
    }
    add_unique( p->paths, path );
    add_unique( p->ops, op );
    if( p->ns[op].count( path ) == 0 ) {
      p->ns[op][path] = ns;
    }
  }
  fclose( f );
  return true;
}

static void print_precision( const Precision &p ) {
  std::vector<std::string> simd;
  for( size_t i = 0; i < p.paths.size(); ++i ) {
    if( p.paths[i] != p.scalar_path ) {
      simd.push_back( p.paths[i] );
    }
  }
  printf( "\n%s, ns per operation", p.name.c_str() );
  if( !simd.empty() ) {
    printf( " and speedup over %s", p.scalar_path.c_str() );
  }
  printf( "\n%-18s", "operation" );
  for( size_t i = 0; i < p.paths.size(); ++i ) {
    printf( "%9s", p.paths[i].c_str() );
  }
  for( size_t i = 0; i < simd.size(); ++i ) {
    printf( "%9s", ( simd[i] + " x" ).c_str() );
  }
  printf( "\n" );
  for( size_t o = 0; o < p.ops.size(); ++o ) {
    const std::map<std::string, double> &row = p.ns.at( p.ops[o] );
    printf( "%-18s", p.ops[o].c_str() );
    for( size_t i = 0; i < p.paths.size(); ++i ) {
      std::map<std::string, double>::const_iterator t = row.find( p.paths[i] );
      if( t == row.end() ) {
        printf( "%9s", "-" );
      } else {
        printf( "%9.2f", t->second );
      }
    }
    std::map<std::string, double>::const_iterator scalar = row.find( p.scalar_path );
    for( size_t i = 0; i < simd.size(); ++i ) {
      std::map<std::string, double>::const_iterator t = row.find( simd[i] );
      if( scalar == row.end() || t == row.end() || t->second <= 0 ) {
        printf( "%9s", "-" );
      } else {
        printf( "%9.2f", scalar->second / t->second );
      }
    }
    printf( "\n" );
  }
}

int main( int argc, char **argv ) {
  const char               *title  = 0;
  const char               *scalar = 0;
  std::vector<const char *> files;
  for( int i = 1; i < argc; ++i ) {
    if( strcmp( argv[i], "--title" ) == 0 && i + 1 < argc ) {
      title = argv[++i];
    } else if( strcmp( argv[i], "--scalar" ) == 0 && i + 1 < argc ) {
      scalar = argv[++i];
    } else {
      files.push_back( argv[i] );
    }
  }
  if( files.empty() && !scalar ) {
    fprintf(
      stderr, "usage: compare [--title <text>] <results file> [<results file> ...] "
              "[--scalar <results file>]\n"
    );
    return 2;
  }
  if( title ) {
    printf( "%s\n", title );
  }
  std::vector<Precision> all;
  if( scalar && !read_file( scalar, 1, all ) ) {
    return 1;
  }
  for( size_t i = 0; i < files.size(); ++i ) {
    if( !read_file( files[i], scalar ? 0 : -1, all ) ) {
      return 1;
    }
  }
  for( size_t i = 0; i < all.size(); ++i ) {
    print_precision( all[i] );
  }
  return 0;
}
