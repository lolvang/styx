// Prints a list for the build's -l: the title, then each name with its description, two
// arguments per entry (python zig.py explore -l). Built and run by build.zig on the host.
#include <cstdio>

int main( int argc, char **argv ) {
  if( argc > 1 ) {
    std::printf( "%s\n", argv[1] );
  }
  for( int i = 2; i + 1 < argc; i += 2 ) {
    std::printf( "  %-28s %s\n", argv[i], argv[i + 1] );
  }
  return 0;
}
