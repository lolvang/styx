// The fixed-address plan's step 5: does a region dump bring a scene back exactly, and is
// restoring it faster than building it again? The program builds a scene in a region (hulls,
// shapes, a hash map from ids to shapes, a pair list, all pointing at each other), runs a contact
// query on every pair and keeps a hash of the results in the region. It writes the region two
// ways: a dump (region::dump, only the used bytes, read back with region::restore) and an image
// (the region's bytes at their offsets, unused space left as holes) that a restore maps straight
// to the address, so pages load only when touched. Then it starts itself twice, once per way, in
// a new process with a new layout of everything else, and each child rebuilds the region, runs
// the queries again and compares the hash.
//
//   region-dump              both sizes: build, write, and run the two children
//   region-dump small        the small scene only
//   region-dump restore <f>  child: restore the dump f
//   region-dump map <f>      child: map the image f
#define STYX_INCLUDE_WINDOWS_H
#include "../../single_headers/styx.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#if defined( _WIN32 )
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#endif

using namespace styx;
using namespace styx::geometric;

namespace {
  constexpr std::uintptr_t k_address = 0x1b00'0000'0000ull; // 27 TiB, in styx's range
  constexpr std::size_t    k_block   = 64 << 10; // the image's header block: a mapping offset
  constexpr std::size_t    k_region  = std::size_t( 4 ) << 30;

  struct size_spec {
    const char *name;
    uint32      shapes; // on a cubic lattice
    uint32      hulls;  // shared by the hull shapes
    uint32      hull_points;
  };
  const size_spec k_sizes[2] = { { "small", 1000, 64, 64 }, { "large", 64000, 4096, 256 } };

  typedef col::hash_map<uint32, uint32> id_map;

  // Root 0. Everything it points at is in the region.
  struct scene {
    uint32            shape_count, hull_count, pair_count, side;
    shape            *shapes;
    const hull_data **hulls;
    uint32           *pairs;    // 2 * pair_count shape ids
    id_map           *index;    // shape id -> index in shapes
    uint64            expected; // the hash of every pair's contact
  };

  // Arenas, in the order added.
  enum { arena_objects, arena_hulls, arena_shapes, arena_map, arena_count };

  uint32 shape_id( uint32 i ) { return i * 2654435761u + 12345; }

  double ms_since( std::int64_t t0 ) {
    return double( os::ticks() - t0 ) * os::tick_seconds() * 1e3;
  }

  uint64 mix( uint64 h, uint64 v ) {
    for( int i = 0; i < 8; ++i ) {
      h ^= ( v >> ( 8 * i ) ) & 0xff;
      h *= 0x100000001b3ull;
    }
    return h;
  }
  uint64 bits( fp64 x ) {
    uint64 u;
    std::memcpy( &u, &x, 8 );
    return u;
  }

  // Every pair's contact, hashed: status, distance and normal, bit for bit. The ids go through
  // the hash map to the shapes.
  uint64 run_queries( const scene &s, mem::arena_ref scratch ) {
    uint64 h = 0xcbf29ce484222325ull;
    for( uint32 p = 0; p < s.pair_count; ++p ) {
      const uint32     *a = s.index->find( s.pairs[2 * p] );
      const uint32     *b = s.index->find( s.pairs[2 * p + 1] );
      const contact_res c = contact( s.shapes[*a], s.shapes[*b], scratch );
      h                   = mix( h, c.status );
      if( c.status != contact_separated ) {
        h = mix(
          mix( mix( mix( h, bits( c.distance ) ), bits( c.normal.x ) ), bits( c.normal.y ) ),
          bits( c.normal.z )
        );
      }
    }
    return h;
  }

  // Builds the scene in r: hulls from points in a ball, shapes on a lattice with spacing 1 and
  // some jitter (spheres, boxes, capsules and hulls, about 1 across, so neighbours often touch),
  // the map from ids, and the pairs of lattice neighbours.
  scene *build_scene( mem::region &r, const size_spec &z, mem::arena_ref scratch ) {
    mem::arena_ref   objects = r.add_arena( 1 << 16, 1 << 16, 1 << 20 );
    mem::arena_ref   hulls   = r.add_arena( 1 << 20, 1 << 20, std::size_t( 1 ) << 30 );
    mem::arena_ref   shapes  = r.add_arena( 1 << 20, 1 << 20, std::size_t( 256 ) << 20 );
    mem::arena_ref   mapmem  = r.add_arena( 1 << 20, 1 << 20, std::size_t( 256 ) << 20 );
    xor_shift::Rng64 rng( 1 );

    scene *s       = objects.push<scene>();
    s->shape_count = z.shapes;
    s->hull_count  = z.hulls;
    s->side        = 1;
    while( s->side * s->side * s->side < z.shapes ) {
      ++s->side;
    }
    s->hulls     = objects.push_array<const hull_data *>( z.hulls );
    vec3 *points = scratch.push_array<vec3>( z.hull_points );
    for( uint32 h = 0; h < z.hulls; ++h ) {
      for( uint32 k = 0; k < z.hull_points; ++k ) {
        vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        while( len_sqr( p ) > 1 ) {
          p = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        }
        points[k] = p * 0.55;
      }
      s->hulls[h] = make_hull_data( points, z.hull_points, hulls, scratch ).hull;
    }
    s->shapes = shapes.push_array<shape>( z.shapes );
    s->index =
      new( objects.push_bytes( sizeof( id_map ), alignof( id_map ) ) ) id_map( mapmem, z.shapes );
    for( uint32 i = 0; i < z.shapes; ++i ) {
      const uint32 x = i % s->side, y = ( i / s->side ) % s->side, w = i / ( s->side * s->side );
      const vec3   at(
        x + rng.drand( -0.1, 0.1 ), y + rng.drand( -0.1, 0.1 ), w + rng.drand( -0.1, 0.1 )
      );
      quat q( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
      q = norm( q );
      switch( i % 4 ) {
        case 0: {
          s->shapes[i] = make_sphere( at, rng.drand( 0.45, 0.55 ) );
        } break;
        case 1: {
          s->shapes[i] = make_box( at, q, vec3( 0.4, 0.45, 0.5 ) );
        } break;
        case 2: {
          s->shapes[i] = make_segment( at, q, 0.3, 0.3 );
        } break;
        default: {
          s->shapes[i] = make_hull( at, q, s->hulls[uint32( rng.drand() * z.hulls ) % z.hulls] );
        } break;
      }
      s->index->insert( shape_id( i ), i );
    }
    s->pairs              = shapes.push_array<uint32>( 6 * std::size_t( z.shapes ) );
    s->pair_count         = 0;
    const uint32 steps[3] = { 1, s->side, s->side * s->side };
    for( uint32 i = 0; i < z.shapes; ++i ) {
      for( int k = 0; k < 3; ++k ) {
        if( i + steps[k] < z.shapes ) {
          s->pairs[2 * s->pair_count]     = shape_id( i );
          s->pairs[2 * s->pair_count + 1] = shape_id( i + steps[k] );
          s->pair_count += 1;
        }
      }
    }
    r.set_root( 0, s );
    return s;
  }

  // ---- Files ----

  FILE *open_file( const char *path, const char *mode ) {
#if defined( _MSC_VER )
    FILE *f = nullptr;
    return fopen_s( &f, path, mode ) == 0 ? f : nullptr;
#else
    return std::fopen( path, mode );
#endif
  }
  bool write_file( void *context, const void *data, std::size_t bytes ) {
    return std::fwrite( data, 1, bytes, static_cast<FILE *>( context ) ) == bytes;
  }
  bool read_file( void *context, void *data, std::size_t bytes ) {
    return std::fread( data, 1, bytes, static_cast<FILE *>( context ) ) == bytes;
  }

  // The image: a 64 KiB block holding the dump header, then the region's bytes from its base at
  // their offsets: the head, and each arena's used bytes. The rest is left as holes (a sparse
  // file on Windows; Linux leaves holes where nothing was written). Its length is the block plus
  // the region's used bytes, so a mapping covers every arena's slice.
  bool write_image( const char *path, const mem::region &r, mem::region_layout layout ) {
    const mem::region_header *h = reinterpret_cast<const mem::region_header *>( r.base() );
    mem::region_dump_header   d = {};
    d.magic                     = mem::region_dump_magic;
    d.format                    = mem::region_dump_format;
    d.pointer_bytes             = sizeof( void * );
    d.page_size                 = os::info().page_size;
    d.styx_layout               = layout.styx;
    d.caller_layout             = layout.caller;
    d.base                      = reinterpret_cast<std::uintptr_t>( r.base() );
    d.bytes                     = r.size();
    d.head_bytes                = mem::helpers::region_head_bytes( h->arena_capacity );
    d.arena_count               = h->arena_count;
    d.arena_capacity            = h->arena_capacity;
    const mem::arena_state *s =
      mem::helpers::region_states( const_cast<mem::region_header *>( h ) );
#if defined( _WIN32 )
    HANDLE f =
      CreateFileA( path, GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr );
    if( f == INVALID_HANDLE_VALUE ) {
      return false;
    }
    DWORD got = 0;
    DeviceIoControl( f, FSCTL_SET_SPARSE, nullptr, 0, nullptr, 0, &got, nullptr );
    bool ok = true;
    struct piece {
      std::size_t offset;
      const void *data;
      std::size_t bytes;
    };
    piece pieces[1 + 1 + mem::region_root_count + 16];
    int   n     = 0;
    pieces[n++] = piece{ 0, &d, sizeof d };
    pieces[n++] = piece{ k_block, r.base(), std::size_t( d.head_bytes ) };
    for( uint32 i = 0; i < h->arena_count; ++i ) {
      pieces[n++] = piece{ k_block + std::size_t( s[i].data - r.base() ), s[i].data, s[i].pos };
    }
    for( int i = 0; ok && i < n; ++i ) {
      LARGE_INTEGER at;
      at.QuadPart      = LONGLONG( pieces[i].offset );
      ok               = SetFilePointerEx( f, at, nullptr, FILE_BEGIN ) != 0;
      std::size_t done = 0;
      while( ok && done < pieces[i].bytes ) {
        const std::size_t step =
          pieces[i].bytes - done < ( 1u << 30 ) ? pieces[i].bytes - done : ( 1u << 30 );
        ok = WriteFile(
               f, static_cast<const char *>( pieces[i].data ) + done, DWORD( step ), &got, nullptr
             ) != 0 &&
             got == step;
        done += step;
      }
    }
    LARGE_INTEGER end;
    end.QuadPart = LONGLONG( k_block + r.used() );
    ok = ok && SetFilePointerEx( f, end, nullptr, FILE_BEGIN ) != 0 && SetEndOfFile( f ) != 0;
    CloseHandle( f );
    return ok;
#else
    FILE *f = open_file( path, "wb" );
    if( f == nullptr ) {
      return false;
    }
    bool ok = std::fwrite( &d, sizeof d, 1, f ) == 1;
    ok      = ok && std::fseek( f, long( k_block ), SEEK_SET ) == 0 &&
              std::fwrite( r.base(), 1, d.head_bytes, f ) == d.head_bytes;
    for( uint32 i = 0; ok && i < h->arena_count; ++i ) {
      ok = std::fseek( f, long( k_block + std::size_t( s[i].data - r.base() ) ), SEEK_SET ) == 0 &&
           std::fwrite( s[i].data, 1, s[i].pos, f ) == s[i].pos;
    }
    ok = ok && std::fflush( f ) == 0 && ftruncate( fileno( f ), off_t( k_block + r.used() ) ) == 0;
    std::fclose( f );
    return ok;
#endif
  }

  // Maps the image's region bytes to their address, copy on write (the file isn't changed).
  // Returns the header, or null. Windows: a placeholder reservation replaced by the view
  // (VirtualAlloc2, MapViewOfFile3, looked up at run time so nothing new is linked); Linux: mmap
  // with MAP_FIXED_NOREPLACE.
  struct mapping {
    mem::region_header *header;
    std::size_t         bytes;
  };
  mapping map_image( const char *path, const mem::region_dump_header &d ) {
    void *const want = reinterpret_cast<void *>( std::uintptr_t( d.base ) );
#if defined( _WIN32 )
    typedef PVOID( WINAPI * alloc2_fn )( HANDLE, PVOID, SIZE_T, ULONG, ULONG, void *, ULONG );
    typedef PVOID( WINAPI * map3_fn )(
      HANDLE, HANDLE, PVOID, ULONG64, SIZE_T, ULONG, ULONG, void *, ULONG
    );
    HMODULE   kb     = GetModuleHandleA( "kernelbase.dll" );
    alloc2_fn alloc2 = reinterpret_cast<alloc2_fn>(
      reinterpret_cast<void *>( GetProcAddress( kb, "VirtualAlloc2" ) )
    );
    map3_fn map3 = reinterpret_cast<map3_fn>(
      reinterpret_cast<void *>( GetProcAddress( kb, "MapViewOfFile3" ) )
    );
    if( alloc2 == nullptr || map3 == nullptr ) {
      return mapping{ nullptr, 0 };
    }
    HANDLE f =
      CreateFileA( path, GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, 0, nullptr );
    if( f == INVALID_HANDLE_VALUE ) {
      return mapping{ nullptr, 0 };
    }
    LARGE_INTEGER length;
    GetFileSizeEx( f, &length );
    const std::size_t bytes = std::size_t( length.QuadPart ) - k_block;
    HANDLE            m     = CreateFileMappingA( f, nullptr, PAGE_WRITECOPY, 0, 0, nullptr );
    CloseHandle( f );
    if( m == nullptr ) {
      return mapping{ nullptr, 0 };
    }
    void *place = alloc2(
      GetCurrentProcess(), want, bytes, MEM_RESERVE | MEM_RESERVE_PLACEHOLDER, PAGE_NOACCESS,
      nullptr, 0
    );
    void *view = place == want ? map3(
                                   m, GetCurrentProcess(), want, k_block, bytes,
                                   MEM_REPLACE_PLACEHOLDER, PAGE_WRITECOPY, nullptr, 0
                                 ) :
                                 nullptr;
    CloseHandle( m ); // the view keeps the mapping alive
    if( view != want ) {
      if( place != nullptr ) {
        VirtualFree( place, 0, MEM_RELEASE );
      }
      return mapping{ nullptr, 0 };
    }
    return mapping{ static_cast<mem::region_header *>( view ), bytes };
#else
    const int fd = open( path, O_RDONLY );
    if( fd < 0 ) {
      return mapping{ nullptr, 0 };
    }
    const off_t       length = lseek( fd, 0, SEEK_END );
    const std::size_t bytes  = std::size_t( length ) - k_block;
    void             *view   = mmap(
      want, bytes, PROT_READ | PROT_WRITE, MAP_PRIVATE | 0x100000 /* MAP_FIXED_NOREPLACE */, fd,
      off_t( k_block )
    );
    close( fd );
    if( view == MAP_FAILED ) {
      return mapping{ nullptr, 0 };
    }
    if( view != want ) {
      munmap( view, bytes );
      return mapping{ nullptr, 0 };
    }
    return mapping{ static_cast<mem::region_header *>( view ), bytes };
#endif
  }
  void unmap_image( mapping m ) {
#if defined( _WIN32 )
    UnmapViewOfFile( m.header );
#else
    munmap( m.header, m.bytes );
#endif
  }

  bool own_path( char *out, std::size_t cap ) {
#if defined( _WIN32 )
    const DWORD n = GetModuleFileNameA( nullptr, out, DWORD( cap ) );
    return n != 0 && n < cap;
#else
    const ssize_t n = readlink( "/proc/self/exe", out, cap - 1 );
    if( n <= 0 ) {
      return false;
    }
    out[n] = 0;
    return true;
#endif
  }

  std::size_t file_bytes( const char *path ) {
    FILE *f = open_file( path, "rb" );
    if( f == nullptr ) {
      return 0;
    }
    std::fseek( f, 0, SEEK_END );
    const long n = std::ftell( f );
    std::fclose( f );
    return std::size_t( n );
  }

  mem::region_layout layout() {
    const mem::region_layout l = { geometric::layout_fingerprint(), 1 };
    return l;
  }

  // ---- The children ----

  // Queries twice (the first pass touches the pages, the second runs warm) and a growth check:
  // 200,000 more ids in the map, which grows its arena past what was committed at the dump.
  int check_scene( const char *how, scene *s, double load_ms ) {
    mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 );
    std::int64_t       t0    = os::ticks();
    const uint64       h1    = run_queries( *s, scratch );
    const double       first = ms_since( t0 );
    t0                       = os::ticks();
    const uint64 h2          = run_queries( *s, scratch );
    const double warm        = ms_since( t0 );
    std::printf(
      "  %-8s load %8.2f ms, queries %8.2f ms first, %8.2f ms warm; results %s\n", how, load_ms,
      first, warm, h1 == s->expected && h2 == s->expected ? "identical" : "DIFFER"
    );
    return h1 == s->expected && h2 == s->expected ? 0 : 1;
  }

  int child_restore( const char *path ) {
    std::int64_t t0 = os::ticks();
    FILE        *f  = open_file( path, "rb" );
    if( f == nullptr ) {
      std::printf( "  restore: can't open %s\n", path );
      return 2;
    }
    mem::restored_region back = mem::region::restore( read_file, f, layout() );
    std::fclose( f );
    const double load = ms_since( t0 );
    if( back.status != mem::region_restored ) {
      std::printf( "  restore: failed with status %u\n", unsigned( back.status ) );
      return 3;
    }
    scene            *s      = static_cast<scene *>( back.r.root( 0 ) );
    int               e      = check_scene( "restore", s, load );
    const std::size_t before = s->index->count;
    for( uint32 i = 0; i < 200000; ++i ) {
      s->index->insert( 0x80000000u + i, i );
    }
    std::printf(
      "  restore: the map grew past its dumped commit, from %zu to %zu entries\n", before,
      s->index->count
    );
    return e;
  }

  int child_map( const char *path ) {
    std::int64_t t0 = os::ticks();
    FILE        *f  = open_file( path, "rb" );
    if( f == nullptr ) {
      std::printf( "  map: can't open %s\n", path );
      return 2;
    }
    mem::region_dump_header d;
    const bool              got = std::fread( &d, sizeof d, 1, f ) == 1;
    std::fclose( f );
    if( !got || d.magic != mem::region_dump_magic || d.styx_layout != layout().styx ) {
      std::printf( "  map: not an image of this layout\n" );
      return 3;
    }
    mapping m = map_image( path, d );
    if( m.header == nullptr || !mem::helpers::region_head_sane( m.header, d ) ) {
      std::printf( "  map: mapping failed or the head doesn't add up\n" );
      return 4;
    }
    mem::arena_state *states = mem::helpers::region_states( m.header );
    for( uint32 i = 0; i < m.header->arena_count; ++i ) {
      states[i].link = mem::arena_link{ nullptr, nullptr, nullptr };
    }
    const double load = ms_since( t0 );
    scene       *s    = static_cast<scene *>( m.header->roots[0] );
    int          e    = check_scene( "map", s, load );
    // Growth: a push past the dumped committed end asks the OS to commit pages that are already
    // part of the view.
    mem::arena_ref    map_arena( states[arena_map] );
    const std::size_t past = states[arena_map].end - states[arena_map].pos + 4096;
    void             *p    = map_arena.try_push_bytes( past, 1 );
    std::printf(
      "  map: a push past the committed end %s\n",
      p != nullptr ? "worked" : "was refused (the OS won't commit inside a view)"
    );
    unmap_image( m );
    return e;
  }

  // ---- The parent ----

  int run_size( const size_spec &z, const char *self ) {
    char dump_path[4200], image_path[4200];
    // Next to the program: the build output, whatever directory it runs in.
    std::snprintf( dump_path, sizeof dump_path, "%s.%s.dump", self, z.name );
    std::snprintf( image_path, sizeof image_path, "%s.%s.image", self, z.name );
    std::printf(
      "%s: %u shapes, %u hulls of %u points\n", z.name, z.shapes, z.hulls, z.hull_points
    );
    {
      mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 );
      mem::region        r(
        mem::place_at{ reinterpret_cast<void *>( k_address ) }, k_region, arena_count
      );
      std::int64_t t0      = os::ticks();
      scene       *s       = build_scene( r, z, scratch );
      const double build   = ms_since( t0 );
      t0                   = os::ticks();
      s->expected          = run_queries( *s, scratch );
      const double queries = ms_since( t0 );
      std::printf(
        "  build    %8.2f ms (hulls, shapes, map, pairs), queries %8.2f ms, %u pairs\n", build,
        queries, s->pair_count
      );
      t0                    = os::ticks();
      FILE *f               = open_file( dump_path, "wb" );
      bool  ok              = f != nullptr && r.dump( write_file, f, layout() );
      ok                    = f != nullptr && std::fclose( f ) == 0 && ok;
      const double dump_ms  = ms_since( t0 );
      t0                    = os::ticks();
      ok                    = ok && write_image( image_path, r, layout() );
      const double image_ms = ms_since( t0 );
      if( !ok ) {
        std::printf( "  writing the files failed\n" );
        return 1;
      }
      std::printf(
        "  dump     %8.2f ms, %.1f MiB; image %8.2f ms, %.1f MiB long (holes included); region "
        "uses %.1f MiB of %.1f MiB reserved\n",
        dump_ms, file_bytes( dump_path ) / 1048576.0, image_ms,
        file_bytes( image_path ) / 1048576.0, r.used() / 1048576.0, r.size() / 1048576.0
      );
    }
    char command[9000];
    int  e = 0;
    std::fflush( stdout ); // the children print to the same stream
#if defined( _WIN32 )
    std::snprintf( command, sizeof command, "\"\"%s\" restore \"%s\"\"", self, dump_path );
#else
    std::snprintf( command, sizeof command, "\"%s\" restore \"%s\"", self, dump_path );
#endif
    e |= std::system( command );
#if defined( _WIN32 )
    std::snprintf( command, sizeof command, "\"\"%s\" map \"%s\"\"", self, image_path );
#else
    std::snprintf( command, sizeof command, "\"%s\" map \"%s\"", self, image_path );
#endif
    e |= std::system( command );
    std::remove( dump_path );
    std::remove( image_path );
    return e != 0;
  }
} // namespace

int main( int argc, char **argv ) {
  if( argc == 3 && std::strcmp( argv[1], "restore" ) == 0 ) {
    return child_restore( argv[2] );
  }
  if( argc == 3 && std::strcmp( argv[1], "map" ) == 0 ) {
    return child_map( argv[2] );
  }
  char self[4096];
  if( !own_path( self, sizeof self ) ) {
    std::printf( "can't find this program's path\n" );
    return 2;
  }
  const bool only_small = argc > 1 && std::strcmp( argv[1], "small" ) == 0;
  int        e          = run_size( k_sizes[0], self );
  if( !only_small ) {
    e |= run_size( k_sizes[1], self );
  }
  return e;
}
