#pragma once
#include <cmath>

#include "../algo/algo.h"

namespace styx {
  namespace geometric {
    namespace helpers {
      inline bool has_hull( shape_type type ) {
        return type == shape_hull || type == shape_polygon_hull || type == shape_hullf ||
               type == shape_polygon_hullf;
      }

      // Where a hull core's data lies: every kind of hull is one pointer.
      inline uint64 hull_address( const shape_core &core ) {
        const void *data = nullptr;
        std::memcpy( &data, &core.params, sizeof data );
        return uint64( reinterpret_cast<std::uintptr_t>( data ) );
      }

      // What stands in the bytes for the type of a core, of a combined shape.
      constexpr uint32 combined_type = 0xFFFFFFFFu;

      inline uint64 address_of( const combined_shape *c ) {
        return uint64( reinterpret_cast<std::uintptr_t>( c ) );
      }
      inline uint64 address_of( const named_hull &h ) {
        return h.combined != nullptr ? address_of( h.combined ) : hull_address( h.core );
      }

      struct by_hull_data {
        bool before( const named_hull &a, const named_hull &b ) const {
          return address_of( a ) < address_of( b );
        }
      };
      struct by_hull_name {
        bool before( const named_hull &a, const named_hull &b ) const { return a.name < b.name; }
      };

      // The entry for what lies at the address, or with the name; nullptr for none.
      inline const named_hull *find_data( const hulls_by_data &hulls, uint64 address ) {
        usize low = 0, high = hulls.items.count; // the first that isn't before it
        while( low < high ) {
          const usize middle = low + ( high - low ) / 2;
          if( address_of( hulls.items.data[middle] ) < address ) {
            low = middle + 1;
          } else {
            high = middle;
          }
        }
        const bool found =
          low < hulls.items.count && address_of( hulls.items.data[low] ) == address;
        return found ? hulls.items.data + low : nullptr;
      }
      inline const named_hull *find_name( const hulls_by_name &hulls, uint64 name ) {
        usize low = 0, high = hulls.items.count;
        while( low < high ) {
          const usize middle = low + ( high - low ) / 2;
          if( hulls.items.data[middle].name < name ) {
            low = middle + 1;
          } else {
            high = middle;
          }
        }
        const bool found = low < hulls.items.count && hulls.items.data[low].name == name;
        return found ? hulls.items.data + low : nullptr;
      }

      inline col::slice<named_hull> copy_hulls(
        col::slice<const named_hull> hulls, mem::arena_ref arena
      ) {
        const col::slice<named_hull> r{ arena.push_array<named_hull>( hulls.count ), hulls.count };
        for( usize i = 0; i < hulls.count; ++i ) {
          r.data[i] = hulls.data[i];
        }
        return r;
      }
    } // namespace helpers

    inline hulls_by_data sort_by_data( col::slice<const named_hull> hulls, mem::arena_ref arena ) {
      const col::slice<named_hull> r = helpers::copy_hulls( hulls, arena );
      algo::quick_sort( r.data, r.count, helpers::by_hull_data() );
      return hulls_by_data{ r };
    }

    inline hulls_by_name sort_by_name( col::slice<const named_hull> hulls, mem::arena_ref arena ) {
      const col::slice<named_hull> r = helpers::copy_hulls( hulls, arena );
      algo::quick_sort( r.data, r.count, helpers::by_hull_name() );
      return hulls_by_name{ r };
    }

    inline bool write_core(
      mem::byte_stream &s, const shape_core &core, const hulls_by_data &hulls
    ) {
      uint32 type   = core.type;
      fp64   radius = core.radius;
      if( !helpers::has_hull( core.type ) ) {
        mem::pass( s, type );
        mem::pass( s, radius );
        for( fp64 v : core.params.values ) {
          mem::pass( s, v );
        }
        return true;
      }
      const named_hull *at = helpers::find_data( hulls, helpers::hull_address( core ) );
      if( at == nullptr ) {
        write_core( s, make_point( vec3( 0, 0, 0 ) ).core, hulls );
        return false;
      }
      uint64 name = at->name;
      mem::pass( s, type );
      mem::pass( s, radius );
      mem::pass( s, name );
      return true;
    }

    inline bool write_combined(
      mem::byte_stream &s, const combined_shape *combined, const hulls_by_data &hulls
    ) {
      const named_hull *at = helpers::find_data( hulls, helpers::address_of( combined ) );
      if( at == nullptr ) {
        write_core( s, make_point( vec3( 0, 0, 0 ) ).core, hulls );
        return false;
      }
      uint32 type = helpers::combined_type;
      uint64 name = at->name;
      mem::pass( s, type );
      mem::pass( s, name );
      return true;
    }

    inline read_core_res read_core( mem::byte_stream &s, const hulls_by_name &hulls ) {
      read_core_res r{ read_core_damaged, make_point( vec3( 0, 0, 0 ) ).core };
      uint32        type   = 0;
      fp64          radius = 0;
      mem::pass( s, type );
      if( type == helpers::combined_type ) {
        uint64 name = 0;
        mem::pass( s, name );
        if( !s.ended ) {
          const named_hull *at    = helpers::find_name( hulls, name );
          const bool        known = at != nullptr && at->combined != nullptr;
          r.status                = known ? read_core_ok : read_core_unknown;
          r.combined              = known ? at->combined : nullptr;
        }
        return r;
      }
      mem::pass( s, radius );
      if( s.ended || type > shape_polygon_hullf || !std::isfinite( radius ) || radius < 0 ) {
        return r;
      }
      shape_core core;
      core.type   = shape_type( type );
      core.radius = radius;
      core.params = shape_params{};
      if( !helpers::has_hull( core.type ) ) {
        bool sound = true;
        for( fp64 &v : core.params.values ) {
          mem::pass( s, v );
          sound = sound && std::isfinite( v );
        }
        if( !s.ended && sound ) {
          r = read_core_res{ read_core_ok, core };
        }
        return r;
      }
      uint64 name = 0;
      mem::pass( s, name );
      if( s.ended ) {
        return r;
      }
      r.status                = read_core_unknown;
      const named_hull *known = helpers::find_name( hulls, name );
      if( known != nullptr && known->combined == nullptr && known->core.type == core.type ) {
        core.params = known->core.params;
        r           = read_core_res{ read_core_ok, core };
      }
      return r;
    }

    inline void pass( mem::byte_stream &s, vec3 &v ) {
      fp64 at[3] = { v.x, v.y, v.z };
      for( fp64 &x : at ) {
        mem::pass( s, x );
      }
      v = vec3( at[0], at[1], at[2] );
    }

    inline void pass( mem::byte_stream &s, quat &q ) {
      fp64 at[4] = { q.x, q.y, q.z, q.w };
      for( fp64 &x : at ) {
        mem::pass( s, x );
      }
      q = quat( at[0], at[1], at[2], at[3] );
    }

    inline void pass( mem::byte_stream &s, mat3 &m ) {
      fp64 at[3][3];
      for( uint32 r = 0; r < 3; ++r ) {
        for( uint32 c = 0; c < 3; ++c ) {
          at[r][c] = m( r, c );
          mem::pass( s, at[r][c] );
        }
      }
      m = mat3(
        at[0][0], at[0][1], at[0][2], at[1][0], at[1][1], at[1][2], at[2][0], at[2][1], at[2][2]
      );
    }
  } // namespace geometric
} // namespace styx
