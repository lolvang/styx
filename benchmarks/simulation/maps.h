// The map simulations, entity-map and name-map: included by simulation.cpp after its runner.
//
// Entities in a hash map, the way game and simulation code keeps them: col::hash_map against
// std::unordered_map in one program, so both compilers show where styx's map stands. The maps are
// the measurement; the vector work per entity (pos += vel * dt) is the least that uses every
// lookup's result.
//
// entity-map: entities keyed by random 64-bit ids. Rows per size: build maps from empty (many
// maps of the size per run; the std maps' nodes are freed untimed), find by id and move the
// entity (a quarter of the entities per frame, in random order), iterate and move every entity,
// and iterate again after a random quarter were erased.
//
// name-map: entities keyed by names of 6-20 characters of [a-z0-9_], as a scene or a config is
// looked up by name. The queries are copies of the names elsewhere in memory, so every hit
// compares bytes. Rows per size: build, find hits, find misses (other names of the same lengths).
// The std maps run with the same hash as col::hash_map (str_slice's hash()), which isolates the
// map, and with std::hash, which is what std code gets.
//
// The std maps use the standard allocator; each col::hash_map lives in a growing arena of its own.
// Every kind of map runs the same updates in the same order per entity, so their entities must
// end bitwise equal; a note says so when they don't.
#pragma once

template <class T> struct Entity {
  typename T::V3 pos;
  typename T::V3 vel;
};

// splitmix64, for keys, names and orders.
struct Mix {
  std::uint64_t s;
  std::uint64_t next() {
    std::uint64_t z = ( s += 0x9E3779B97F4A7C15ull );
    z               = ( z ^ ( z >> 30 ) ) * 0xBF58476D1CE4E5B9ull;
    z               = ( z ^ ( z >> 27 ) ) * 0x94D049BB133111EBull;
    return z ^ ( z >> 31 );
  }
  std::size_t below( std::size_t n ) { return std::size_t( next() % n ); }
};

template <class X> static col::slice<X> arena_array( mem::arena_ref a, std::size_t n ) {
  return col::slice<X>{ a.push_array<X>( n ), n };
}

// 0..n-1, shuffled.
static col::slice<std::uint32_t> shuffled( mem::arena_ref a, std::size_t n, Mix &m ) {
  col::slice<std::uint32_t> v = arena_array<std::uint32_t>( a, n );
  for( std::size_t i = 0; i < n; ++i ) {
    v[i] = std::uint32_t( i );
  }
  for( std::size_t i = n; i > 1; --i ) {
    const std::size_t   j = m.below( i );
    const std::uint32_t t = v[i - 1];
    v[i - 1]              = v[j];
    v[j]                  = t;
  }
  return v;
}

struct same_hash_u64 {
  std::size_t operator()( std::uint64_t k ) const { return col::key_hash<std::uint64_t>::of( k ); }
};
struct same_hash_sv {
  std::size_t operator()( std::string_view k ) const {
    return col::hash( col::str_slice( k.data(), k.size() ) );
  }
};

// The same operations on both kinds of map.
template <class K, class E> static E *find_in( col::hash_map<K, E> &m, const K &k ) {
  return m.find( k );
}
template <class K, class E, class H>
static E *find_in( std::unordered_map<K, E, H> &m, const K &k ) {
  typename std::unordered_map<K, E, H>::iterator it = m.find( k );
  return it == m.end() ? nullptr : &it->second;
}
template <class K, class E>
static void insert_in( col::hash_map<K, E> &m, const K &k, const E &e ) {
  m.insert( k, e );
}
template <class K, class E, class H>
static void insert_in( std::unordered_map<K, E, H> &m, const K &k, const E &e ) {
  m.emplace( k, e );
}
template <class K, class E> static void erase_in( col::hash_map<K, E> &m, const K &k ) {
  m.erase( k );
}
template <class K, class E, class H>
static void erase_in( std::unordered_map<K, E, H> &m, const K &k ) {
  m.erase( k );
}

// The timed loops, out of line so each kind of map is compiled on its own.

template <class T, class M, class K>
SIM_NOINLINE void kit_build_maps(
  M *maps, std::size_t count, col::slice<K> keys, col::slice<Entity<T>> start
) {
  for( std::size_t b = 0; b < count; ++b ) {
    SIM_NO_VECTORIZE
    for( std::size_t i = 0; i < keys.count; ++i ) {
      insert_in( maps[b], keys[i], start[i] );
    }
    SIM_CLOBBER();
  }
}

// `frames` frames of `per_frame` lookups each, in the order `order` gives (cycling), each moving
// the entity found.
template <class T, class M, class K>
SIM_NOINLINE void kit_find_frames(
  M &m, col::slice<K> keys, col::slice<std::uint32_t> order, std::size_t frames,
  std::size_t per_frame, typename T::S dt
) {
  std::size_t o = 0;
  for( std::size_t f = 0; f < frames; ++f ) {
    SIM_NO_VECTORIZE
    for( std::size_t j = 0; j < per_frame; ++j ) {
      Entity<T> *e = find_in( m, keys[order[o]] );
      e->pos       = e->pos + e->vel * dt;
      o            = o + 1 == order.count ? 0 : o + 1;
    }
    SIM_CLOBBER();
  }
}

// The same with keys that aren't there: the misses are counted.
template <class T, class M, class K>
SIM_NOINLINE std::size_t kit_miss_frames(
  M &m, col::slice<K> keys, std::size_t frames, std::size_t per_frame
) {
  std::size_t o = 0, found = 0;
  for( std::size_t f = 0; f < frames; ++f ) {
    SIM_NO_VECTORIZE
    for( std::size_t j = 0; j < per_frame; ++j ) {
      found += find_in( m, keys[o] ) != nullptr;
      o = o + 1 == keys.count ? 0 : o + 1;
    }
    SIM_CLOBBER();
  }
  return found;
}

template <class T, class K>
SIM_NOINLINE void kit_iterate_frames(
  col::hash_map<K, Entity<T>> &m, std::size_t frames, typename T::S dt
) {
  for( std::size_t f = 0; f < frames; ++f ) {
    // No SIM_NO_VECTORIZE: MSVC's pragma takes no range-for, and a map walk can't be vectorised.
    for( typename col::hash_map<K, Entity<T>>::entry &e : m ) {
      e.value.pos = e.value.pos + e.value.vel * dt;
    }
    SIM_CLOBBER();
  }
}
template <class T, class K, class H>
SIM_NOINLINE void kit_iterate_frames(
  std::unordered_map<K, Entity<T>, H> &m, std::size_t frames, typename T::S dt
) {
  for( std::size_t f = 0; f < frames; ++f ) {
    // No SIM_NO_VECTORIZE: MSVC's pragma takes no range-for, and a map walk can't be vectorised.
    for( std::pair<const K, Entity<T>> &e : m ) {
      e.second.pos = e.second.pos + e.second.vel * dt;
    }
    SIM_CLOBBER();
  }
}

// Sets the entities of `keys` (picked by `which`) back to their start.
template <class T, class M, class K>
static void reset_entities(
  M &m, col::slice<K> keys, col::slice<Entity<T>> start, col::slice<std::uint32_t> which
) {
  for( std::size_t i = 0; i < which.count; ++i ) {
    *find_in( m, keys[which[i]] ) = start[which[i]];
  }
}

// Whether two maps' entities of `keys` (picked by `which`) are bitwise equal.
template <class T, class A, class KA, class B, class KB>
static bool same_entities(
  A &a, col::slice<KA> ka, B &b, col::slice<KB> kb, col::slice<std::uint32_t> which
) {
  for( std::size_t i = 0; i < which.count; ++i ) {
    const Entity<T> *x = find_in( a, ka[which[i]] );
    const Entity<T> *y = find_in( b, kb[which[i]] );
    if( x == nullptr || y == nullptr || std::memcmp( x, y, sizeof( Entity<T> ) ) != 0 ) {
      return false;
    }
  }
  return true;
}

// `count` maps of kind M made in the arena (std maps need their destructors run: free_maps).
template <class M> static M *make_maps( mem::arena_ref a, std::size_t count ) {
  M *m = static_cast<M *>( a.push_bytes( sizeof( M ) * count, alignof( M ) ) );
  for( std::size_t b = 0; b < count; ++b ) {
    new( m + b ) M();
  }
  return m;
}
template <class M> static void free_maps( M *m, std::size_t count ) {
  for( std::size_t b = 0; b < count; ++b ) {
    m[b].~M();
  }
}

// Times building `count` maps of every key, for both kinds of map: one row each.
template <class T, class C, class S, class KC, class KS>
static void build_rows(
  Runner &r, const char *what, std::size_t count, col::slice<KC> kc, col::slice<KS> ks,
  col::slice<Entity<T>> start, const char *std_name
) {
  char row[128];
  // col: a fresh arena for each run, the maps made in it untimed.
  mem::growing_arena arena( 1 << 20, 1 << 20, std::size_t( 1 ) << 36 );
  C                 *cm = nullptr;
  std::snprintf( row, sizeof row, "%s: build, hash_map", what );
  r.time(
    row, "vec3", double( count ) * kc.count,
    [&] {
      arena.reset();
      cm = static_cast<C *>( arena.push_bytes( sizeof( C ) * count, alignof( C ) ) );
      for( std::size_t b = 0; b < count; ++b ) {
        new( cm + b ) C( arena );
      }
    },
    [&] { kit_build_maps<T>( cm, count, kc, start ); }
  );
  mem::growing_arena holder( 1 << 16, 1 << 16, std::size_t( 1 ) << 30 );
  S                 *sm = nullptr;
  std::snprintf( row, sizeof row, "%s: build, %s", what, std_name );
  r.time(
    row, "vec3", double( count ) * kc.count,
    [&] {
      if( sm != nullptr ) {
        free_maps( sm, count );
      }
      holder.reset();
      sm = make_maps<S>( holder, count );
    },
    [&] { kit_build_maps<T>( sm, count, ks, start ); }
  );
  free_maps( sm, count );
}

// ---- entity-map

static const std::size_t EM_BUILD_UNITS = std::size_t( 1 ) << 20; // inserts per build run
static const std::size_t EM_FIND_UNITS  = std::size_t( 1 ) << 22; // lookups per find run
static const std::size_t EM_ITER_UNITS  = std::size_t( 1 ) << 24; // entities per iterate run

template <class T> static void entity_map_size( Runner &r, std::size_t n ) {
  typedef typename T::S                                               S;
  typedef typename T::V3                                              V3;
  typedef col::hash_map<std::uint64_t, Entity<T>>                     ColMap;
  typedef std::unordered_map<std::uint64_t, Entity<T>, same_hash_u64> StdMap;

  mem::growing_arena        data( 1 << 20, 1 << 20, std::size_t( 1 ) << 32 );
  Mix                       m{ 0x5eedull + n };
  Rng                       g;
  col::slice<std::uint64_t> ids   = arena_array<std::uint64_t>( data, n );
  col::slice<Entity<T>>     start = arena_array<Entity<T>>( data, n );
  for( std::size_t i = 0; i < n; ++i ) {
    ids[i]       = m.next();
    start[i].pos = V3( S( g.any() ), S( g.any() ), S( g.any() ) );
    start[i].vel = V3( S( g.any() ), S( g.any() ), S( g.any() ) );
  }
  const col::slice<std::uint32_t> order = shuffled( data, n, m ); // the lookups, cycling
  const col::slice<std::uint32_t> gone  = shuffled( data, n, m ); // erased: the first quarter
  const col::slice<std::uint32_t> all   = shuffled( data, n, m );
  const col::slice<std::uint32_t> kept  = { gone.data + n / 4, n - n / 4 };
  const S                         dt    = S( 1.0 / 1024 );
  char                            what[48], row[128];
  std::snprintf( what, sizeof what, "%zu entities", n );

  build_rows<T, ColMap, StdMap>(
    r, what, EM_BUILD_UNITS / n, ids, ids, start, "std::unordered_map"
  );

  mem::growing_arena arena( 1 << 20, 1 << 20, std::size_t( 1 ) << 32 );
  ColMap             cm( arena );
  StdMap             sm;
  for( std::size_t i = 0; i < n; ++i ) {
    cm.insert( ids[i], start[i] );
    sm.emplace( ids[i], start[i] );
  }

  const std::size_t per_frame = n / 4;
  const std::size_t frames    = EM_FIND_UNITS / per_frame;
  std::snprintf( row, sizeof row, "%s: find, hash_map", what );
  r.time(
    row, "vec3", double( frames ) * per_frame, [&] { reset_entities( cm, ids, start, all ); },
    [&] { kit_find_frames<T>( cm, ids, order, frames, per_frame, dt ); }
  );
  std::snprintf( row, sizeof row, "%s: find, std::unordered_map", what );
  r.time(
    row, "vec3", double( frames ) * per_frame, [&] { reset_entities( sm, ids, start, all ); },
    [&] { kit_find_frames<T>( sm, ids, order, frames, per_frame, dt ); }
  );
  bool same = same_entities<T>( cm, ids, sm, ids, all );

  const std::size_t iters = EM_ITER_UNITS / n;
  std::snprintf( row, sizeof row, "%s: iterate, hash_map", what );
  r.time(
    row, "vec3", double( iters ) * n, [&] { reset_entities( cm, ids, start, all ); },
    [&] { kit_iterate_frames<T>( cm, iters, dt ); }
  );
  std::snprintf( row, sizeof row, "%s: iterate, std::unordered_map", what );
  r.time(
    row, "vec3", double( iters ) * n, [&] { reset_entities( sm, ids, start, all ); },
    [&] { kit_iterate_frames<T>( sm, iters, dt ); }
  );
  same = same && same_entities<T>( cm, ids, sm, ids, all );

  for( std::size_t i = 0; i < n / 4; ++i ) {
    erase_in( cm, ids[gone[i]] );
    erase_in( sm, ids[gone[i]] );
  }
  std::snprintf( row, sizeof row, "%s: iterate, 1/4 erased, hash_map", what );
  r.time(
    row, "vec3", double( iters ) * kept.count, [&] { reset_entities( cm, ids, start, kept ); },
    [&] { kit_iterate_frames<T>( cm, iters, dt ); }
  );
  std::snprintf( row, sizeof row, "%s: iterate, 1/4 erased, std::unordered_map", what );
  r.time(
    row, "vec3", double( iters ) * kept.count, [&] { reset_entities( sm, ids, start, kept ); },
    [&] { kit_iterate_frames<T>( sm, iters, dt ); }
  );
  same = same && same_entities<T>( cm, ids, sm, ids, kept );
  if( !same ) {
    std::printf( "note\t%s %s: %s: the maps' entities differ\n", r.precision, r.sim, what );
  }
}

template <class T> static void entity_map( BenchBlock &, Runner &r ) {
  entity_map_size<T>( r, 4096 );
  entity_map_size<T>( r, 262144 );
}

// ---- name-map

static const std::size_t NM_BUILD_UNITS = std::size_t( 1 ) << 20; // inserts per build run
static const std::size_t NM_FIND_UNITS  = std::size_t( 1 ) << 21; // lookups per find run

// A name of 6-20 characters of [a-z0-9_].
static col::str random_name( mem::arena_ref a, Mix &m ) {
  static const char   chars[] = "abcdefghijklmnopqrstuvwxyz0123456789_";
  col::string_builder b( a );
  const std::size_t   len = 6 + m.below( 15 );
  for( std::size_t i = 0; i < len; ++i ) {
    b.append( chars[m.below( 37 )] );
  }
  return b.finish();
}

template <class T> static void name_map_size( Runner &r, std::size_t n ) {
  typedef typename T::S                                                 S;
  typedef typename T::V3                                                V3;
  typedef col::hash_map<col::str_slice, Entity<T>>                      ColMap;
  typedef std::unordered_map<std::string_view, Entity<T>, same_hash_sv> SameMap;
  typedef std::unordered_map<std::string_view, Entity<T>>               HashMap;

  mem::growing_arena data( 1 << 20, 1 << 20, std::size_t( 1 ) << 32 );
  mem::growing_arena queries( 1 << 20, 1 << 20, std::size_t( 1 ) << 32 ); // apart from the names
  Mix                m{ 0x4e4dull + n };
  Rng                g;
  // n distinct names, then n other names that aren't among them.
  col::hash_map<col::str_slice, char> seen( data );
  col::slice<col::str_slice>          names  = arena_array<col::str_slice>( data, n );
  col::slice<col::str_slice>          misses = arena_array<col::str_slice>( queries, n );
  for( std::size_t i = 0; i < 2 * n; ) {
    const col::str s = random_name( i < n ? mem::arena_ref( data ) : mem::arena_ref( queries ), m );
    if( seen.insert( s, 1 ).inserted ) {
      ( i < n ? names[i] : misses[i - n] ) = s;
      ++i;
    }
  }
  col::slice<Entity<T>> start = arena_array<Entity<T>>( data, n );
  for( std::size_t i = 0; i < n; ++i ) {
    start[i].pos = V3( S( g.any() ), S( g.any() ), S( g.any() ) );
    start[i].vel = V3( S( g.any() ), S( g.any() ), S( g.any() ) );
  }
  // The hits: a copy of every name in the queries arena, at the name's own index.
  col::slice<col::str_slice> hits = arena_array<col::str_slice>( queries, n );
  for( std::size_t i = 0; i < n; ++i ) {
    hits[i] = col::copy( queries, names[i] );
  }
  // The same as string_views, for the std maps.
  col::slice<std::string_view> sv_names  = arena_array<std::string_view>( data, n );
  col::slice<std::string_view> sv_hits   = arena_array<std::string_view>( queries, n );
  col::slice<std::string_view> sv_misses = arena_array<std::string_view>( queries, n );
  for( std::size_t i = 0; i < n; ++i ) {
    sv_names[i]  = std::string_view( names[i].data, names[i].size );
    sv_hits[i]   = std::string_view( hits[i].data, hits[i].size );
    sv_misses[i] = std::string_view( misses[i].data, misses[i].size );
  }
  const col::slice<std::uint32_t> order = shuffled( data, n, m );
  const col::slice<std::uint32_t> all   = shuffled( data, n, m );
  const S                         dt    = S( 1.0 / 1024 );
  char                            what[48], row[128];
  std::snprintf( what, sizeof what, "%zu names", n );

  build_rows<T, ColMap, SameMap>(
    r, what, NM_BUILD_UNITS / n, names, sv_names, start, "std::unordered_map, same hash"
  );
  {
    // std::hash: the col row once more would repeat, so only the std row.
    char               w2[64];
    mem::growing_arena holder( 1 << 16, 1 << 16, std::size_t( 1 ) << 30 );
    const std::size_t  count = NM_BUILD_UNITS / n;
    HashMap           *hm    = nullptr;
    std::snprintf( w2, sizeof w2, "%s: build, std::unordered_map, std::hash", what );
    r.time(
      w2, "vec3", double( count ) * n,
      [&] {
        if( hm != nullptr ) {
          free_maps( hm, count );
        }
        holder.reset();
        hm = make_maps<HashMap>( holder, count );
      },
      [&] { kit_build_maps<T>( hm, count, sv_names, start ); }
    );
    free_maps( hm, count );
  }

  mem::growing_arena arena( 1 << 20, 1 << 20, std::size_t( 1 ) << 32 );
  ColMap             cm( arena );
  SameMap            sm;
  HashMap            hm;
  for( std::size_t i = 0; i < n; ++i ) {
    cm.insert( names[i], start[i] );
    sm.emplace( sv_names[i], start[i] );
    hm.emplace( sv_names[i], start[i] );
  }

  const std::size_t frames = NM_FIND_UNITS / n;
  std::snprintf( row, sizeof row, "%s: find hit, hash_map", what );
  r.time(
    row, "vec3", double( frames ) * n, [&] { reset_entities( cm, names, start, all ); },
    [&] { kit_find_frames<T>( cm, hits, order, frames, n, dt ); }
  );
  std::snprintf( row, sizeof row, "%s: find hit, std::unordered_map, same hash", what );
  r.time(
    row, "vec3", double( frames ) * n, [&] { reset_entities( sm, sv_names, start, all ); },
    [&] { kit_find_frames<T>( sm, sv_hits, order, frames, n, dt ); }
  );
  std::snprintf( row, sizeof row, "%s: find hit, std::unordered_map, std::hash", what );
  r.time(
    row, "vec3", double( frames ) * n, [&] { reset_entities( hm, sv_names, start, all ); },
    [&] { kit_find_frames<T>( hm, sv_hits, order, frames, n, dt ); }
  );
  const bool same = same_entities<T>( cm, names, sm, sv_names, all ) &&
                    same_entities<T>( cm, names, hm, sv_names, all );

  std::size_t found = 0;
  std::snprintf( row, sizeof row, "%s: find miss, hash_map", what );
  r.time(
    row, "vec3", double( frames ) * n, [&] {},
    [&] { found += kit_miss_frames<T>( cm, misses, frames, n ); }
  );
  std::snprintf( row, sizeof row, "%s: find miss, std::unordered_map, same hash", what );
  r.time(
    row, "vec3", double( frames ) * n, [&] {},
    [&] { found += kit_miss_frames<T>( sm, sv_misses, frames, n ); }
  );
  std::snprintf( row, sizeof row, "%s: find miss, std::unordered_map, std::hash", what );
  r.time(
    row, "vec3", double( frames ) * n, [&] {},
    [&] { found += kit_miss_frames<T>( hm, sv_misses, frames, n ); }
  );
  if( !same || found != 0 ) {
    std::printf(
      "note\t%s %s: %s: the maps' entities differ or a miss was found\n", r.precision, r.sim, what
    );
  }
}

template <class T> static void name_map( BenchBlock &, Runner &r ) {
  name_map_size<T>( r, 1024 );
  name_map_size<T>( r, 65536 );
}
