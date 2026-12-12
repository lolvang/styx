// Strings on a styx arena against std::string, timed in one executable: a slice (pointer +
// length, chars only), an immutable finished string (str), and a string builder that appends into
// an arena, on workloads modelled on styx's own benchmark code.
//
// The builder's growth variants (all append into one growing_arena unless said otherwise):
//   top_double    grows in place when its buffer is still the arena's last allocation, else
//                 copies to a new block of twice the capacity (min 32 bytes)
//   top_exact     grows in place by exactly the missing bytes when on top (no slack), else copies
//                 with doubling as top_double
//   copy_double   always copies to a new block of twice the capacity (min 32 bytes)
//   own_arena     a growing_arena of its own: always in place, doubling, no check whether on top
//   cat_once      sized once: sums the pieces' lengths, pushes once and copies (like Abseil's
//                 StrCat); integers are first formatted into a small buffer per piece
// "On top" is found without an arena of our own: after each push the builder records the
// arena's pos(); when pos() still equals it at the next grow, nothing was pushed since, and a
// push of the extra bytes with alignment 1 returns the bytes right after the buffer (checked).
// Finishing: str without a closing zero, or "+zero" with one (c_str-ready). Every arena variant
// copies with std::memcpy; "top_double mem::copy" is top_double appending with styx's mem::copy.
// "col::string_builder" is the library's builder (literal ", " separator, an inline copy), and
// "col::string_builder slice" the same with the separator as a str_slice (a run-time copy).
//
// Against: std::string (+= / append, reserve then +=, operator+ chains, std::to_string),
// std::ostringstream, snprintf, std::to_chars.
//
// Workloads:
//   join          N names (6-20 chars) joined with ", " (chains.cpp's bad_names), N = 10, 300,
//                 100000; also two lists built in turn on one arena (neither stays on top)
//   lines         1000 generated source lines of 11 pieces with two integers, each its own
//                 finished string (mixed/generate.cpp)
//   ints, doubles 10000 numbers, each followed by a space, appended to one string; doubles as
//                 "%.3f"
//   fields        tab-separated lines split into fields, compared to known names, find, trim,
//                 starts_with (simd_paths/compare.cpp): slice vs std::string_view vs std::string
//   hash          FNV-1a 64 over a slice vs std::hash<std::string> and std::hash<std::string_view>
//
// Each method runs enough operations for a sample of at least 2 ms (Windows' clock ticks every
// 100 ns); the time is the fastest of 7 samples, and every group runs twice.
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <iomanip>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::mem;

volatile std::uint64_t g_sink;

// --- slice and str --------------------------------------------------------------------------

struct slice {
  const char *data;
  std::size_t len;
};

// A finished string: immutable; data[len] is 0 only if it was finished with a zero.
struct str {
  const char *data;
  std::size_t len;
};

inline slice sl( const char *z ) { return slice{ z, std::strlen( z ) }; }

inline bool eq( slice a, slice b ) {
  return a.len == b.len && std::memcmp( a.data, b.data, a.len ) == 0;
}

// Index of the first c, or s.len.
inline std::size_t find( slice s, char c ) {
  const void *p = std::memchr( s.data, c, s.len );
  return p != nullptr ? std::size_t( static_cast<const char *>( p ) - s.data ) : s.len;
}

inline bool starts_with( slice s, slice prefix ) {
  return s.len >= prefix.len && std::memcmp( s.data, prefix.data, prefix.len ) == 0;
}

inline slice trim( slice s ) {
  std::size_t b = 0;
  std::size_t e = s.len;
  while( b < e && ( s.data[b] == ' ' || s.data[b] == '\t' ) ) {
    ++b;
  }
  while( e > b && ( s.data[e - 1] == ' ' || s.data[e - 1] == '\t' ) ) {
    --e;
  }
  return slice{ s.data + b, e - b };
}

struct cut_res {
  slice head;
  slice tail;
  bool  found;
};

inline cut_res cut( slice s, char c ) {
  const std::size_t i = find( s, c );
  if( i == s.len ) {
    return cut_res{ s, slice{ s.data + s.len, 0 }, false };
  }
  return cut_res{ slice{ s.data, i }, slice{ s.data + i + 1, s.len - i - 1 }, true };
}

// --- number formatting ----------------------------------------------------------------------

char          k_digits[200]; // "00" "01" ... "99"
std::uint64_t k_pow10[20];

void init_tables() {
  for( int i = 0; i < 100; ++i ) {
    k_digits[2 * i]     = char( '0' + i / 10 );
    k_digits[2 * i + 1] = char( '0' + i % 10 );
  }
  std::uint64_t p = 1;
  for( int i = 0; i < 20; ++i ) {
    k_pow10[i] = p;
    p *= 10;
  }
}

inline std::size_t digit_count( std::uint64_t v ) {
  std::size_t n = 1;
  while( n < 20 && v >= k_pow10[n] ) {
    ++n;
  }
  return n;
}

// Writes v's digits at p; returns how many.
inline std::size_t format_uint( char *p, std::uint64_t v ) {
  const std::size_t n = digit_count( v );
  char             *e = p + n;
  while( v >= 100 ) {
    const std::size_t r = std::size_t( v % 100 );
    v /= 100;
    e -= 2;
    e[0] = k_digits[2 * r];
    e[1] = k_digits[2 * r + 1];
  }
  if( v >= 10 ) {
    e -= 2;
    e[0] = k_digits[2 * v];
    e[1] = k_digits[2 * v + 1];
  } else {
    e[-1] = char( '0' + v );
  }
  return n;
}

inline std::size_t format_int( char *p, std::int64_t v ) {
  if( v < 0 ) {
    p[0] = '-';
    return 1 + format_uint( p + 1, 0 - std::uint64_t( v ) );
  }
  return format_uint( p, std::uint64_t( v ) );
}

// "%.3f" for |v| < 1e15, by rounding v * 1000 to an integer: can differ from printf in the last
// digit where v * 1000 rounds differently from the exact decimal value.
inline std::size_t format_fixed3( char *p, double v ) {
  std::size_t n = 0;
  if( v < 0 ) {
    p[n++] = '-';
    v      = -v;
  }
  const std::uint64_t scaled = std::uint64_t( std::int64_t( v * 1000.0 + 0.5 ) );
  n += format_uint( p + n, scaled / 1000 );
  const std::size_t f = std::size_t( scaled % 1000 );
  p[n]                = '.';
  p[n + 1]            = char( '0' + f / 100 );
  p[n + 2]            = k_digits[2 * ( f % 100 )];
  p[n + 3]            = k_digits[2 * ( f % 100 ) + 1];
  return n + 4;
}

// --- the builder ----------------------------------------------------------------------------

enum grow_kind { top_double, top_exact, copy_double, own_arena };

[[noreturn]] void not_contiguous() {
  std::fprintf( stderr, "builder: an in-place grow was not contiguous\n" );
  std::abort();
}

// StyxCopy: appends copy with styx's mem::copy instead of std::memcpy.
template <grow_kind G, bool StyxCopy = false> class builder {
  public:
  explicit builder( arena_ref a ) : a_( a ) {}

  void append( slice s ) {
    if( len_ + s.len > cap_ ) {
      grow( s.len );
    }
    if constexpr( StyxCopy ) {
      mem::copy( buf_ + len_, s.data, s.len );
    } else {
      std::memcpy( buf_ + len_, s.data, s.len );
    }
    len_ += s.len;
  }
  void append( char c ) {
    if( len_ == cap_ ) {
      grow( 1 );
    }
    buf_[len_++] = c;
  }
  // At least n writable bytes after the content; commit( k ) then adds k of them.
  char *tail( std::size_t n ) {
    if( len_ + n > cap_ ) {
      grow( n );
    }
    return buf_ + len_;
  }
  void        commit( std::size_t n ) { len_ += n; }
  void        append_int( std::int64_t v ) { commit( format_int( tail( 20 ), v ) ); }
  void        append_fixed3( double v ) { commit( format_fixed3( tail( 32 ), v ) ); }
  std::size_t size() const { return len_; }

  template <bool Zero> str finish() {
    if constexpr( Zero ) {
      if( len_ == cap_ ) {
        grow( 1 );
      }
      buf_[len_] = 0;
    }
    const str r{ buf_, len_ };
    buf_ = nullptr;
    len_ = 0;
    cap_ = 0;
    return r;
  }

  private:
  NOINL void grow( std::size_t n );

  // Extends the buffer by `extra` bytes in place: only when nothing was pushed since its last
  // push, so the arena's next byte is buf_ + cap_.
  void extend( std::size_t extra ) {
    char *p = static_cast<char *>( a_.push_bytes( extra, 1 ) );
    if( p != buf_ + cap_ ) {
      not_contiguous();
    }
    cap_ += extra;
    top_ = a_.pos();
  }

  arena_ref   a_;
  char       *buf_ = nullptr;
  std::size_t len_ = 0;
  std::size_t cap_ = 0;
  std::size_t top_ = 0; // the arena's pos() right after this buffer's last push
};

template <grow_kind G, bool StyxCopy> void builder<G, StyxCopy>::grow( std::size_t n ) {
  const std::size_t need = len_ + n;
  if constexpr( G == top_exact ) {
    if( buf_ != nullptr && a_.pos() == top_ ) {
      extend( need - cap_ );
      return;
    }
  }
  std::size_t cap = cap_ * 2;
  if( cap < need ) {
    cap = need;
  }
  if constexpr( G == top_exact ) {
    if( buf_ == nullptr ) {
      cap = need; // no slack: later appends extend in place
    }
  } else {
    if( cap < 32 ) {
      cap = 32;
    }
  }
  if constexpr( G == top_double ) {
    if( buf_ != nullptr && a_.pos() == top_ ) {
      extend( cap - cap_ );
      return;
    }
  }
  if constexpr( G == own_arena ) {
    if( buf_ != nullptr ) {
      extend( cap - cap_ );
      return;
    }
  }
  char *p = static_cast<char *>( a_.push_bytes( cap, 1 ) );
  if( len_ != 0 ) {
    std::memcpy( p, buf_, len_ );
  }
  buf_ = p;
  cap_ = cap;
  top_ = a_.pos();
}

// --- sized once (cat) -----------------------------------------------------------------------

// A piece of a cat: a slice, or an integer formatted into its own buffer (like Abseil's
// AlphaNum). Holds no pointer into itself, so it may be copied.
struct piece {
  const char *p;
  std::size_t len;
  char        buf[24];

  piece( slice s ) : p( s.data ), len( s.len ) {}
  piece( const char *z ) : p( z ), len( std::strlen( z ) ) {}
  piece( std::int64_t v ) : p( nullptr ), len( format_int( buf, v ) ) {}
  const char *data() const { return p != nullptr ? p : buf; }
};

template <bool Zero> str cat( arena_ref a, std::initializer_list<piece> parts ) {
  std::size_t total = 0;
  for( const piece *x = parts.begin(); x != parts.end(); ++x ) {
    total += x->len;
  }
  char       *d  = static_cast<char *>( a.push_bytes( total + ( Zero ? 1 : 0 ), 1 ) );
  std::size_t at = 0;
  for( const piece *x = parts.begin(); x != parts.end(); ++x ) {
    std::memcpy( d + at, x->data(), x->len );
    at += x->len;
  }
  if constexpr( Zero ) {
    d[total] = 0;
  }
  return str{ d, total };
}

// n slices joined with sep, sized once.
str cat_join( arena_ref a, const slice *s, std::size_t n, slice sep ) {
  std::size_t total = n == 0 ? 0 : ( n - 1 ) * sep.len;
  for( std::size_t i = 0; i < n; ++i ) {
    total += s[i].len;
  }
  char       *d  = static_cast<char *>( a.push_bytes( total, 1 ) );
  std::size_t at = 0;
  for( std::size_t i = 0; i < n; ++i ) {
    if( i != 0 ) {
      std::memcpy( d + at, sep.data, sep.len );
      at += sep.len;
    }
    std::memcpy( d + at, s[i].data, s[i].len );
    at += s[i].len;
  }
  return str{ d, total };
}

// --- shared state ---------------------------------------------------------------------------

std::uint64_t g_rng = 0x9E3779B97F4A7C15ull;

std::uint64_t next_rand() { // splitmix64
  std::uint64_t z = ( g_rng += 0x9E3779B97F4A7C15ull );
  z               = ( z ^ ( z >> 30 ) ) * 0xBF58476D1CE4E5B9ull;
  z               = ( z ^ ( z >> 27 ) ) * 0x94D049BB133111EBull;
  return z ^ ( z >> 31 );
}

std::size_t rand_below( std::size_t n ) { return std::size_t( next_rand() % n ); }

struct arenas {
  growing_arena main;
  growing_arena own1;
  growing_arena own2;
  arenas()
  : main( 64u << 20, 1u << 20, std::size_t( 1 ) << 31 ), own1( 16u << 20, 1u << 20, 1u << 30 ),
    own2( 16u << 20, 1u << 20, 1u << 30 ) {}
  std::size_t used() { return main.pos() + own1.pos() + own2.pos(); }
  void        reset() {
    main.reset();
    own1.reset();
    own2.reset();
  }
};

// What every method leaves behind for the table and the check.
struct result {
  slice         out;         // the output (the last line for lines), compared between methods
  std::size_t   out_bytes;   // bytes of finished strings, without closing zeros
  std::size_t   arena_bytes; // arena bytes in use after the operation (0: no arena)
  std::uint64_t sum;         // a checksum, compared between methods
};

// The names that join and lines use: zero-terminated in one buffer.
struct name_list {
  std::vector<char>         chars;
  std::vector<slice>        s;
  std::vector<const char *> z;

  explicit name_list( std::size_t n ) {
    std::vector<std::size_t> lens( n );
    std::size_t              total = 0;
    for( std::size_t i = 0; i < n; ++i ) {
      lens[i] = 6 + rand_below( 15 );
      total += lens[i] + 1;
    }
    chars.resize( total );
    std::size_t at = 0;
    for( std::size_t i = 0; i < n; ++i ) {
      char *p = chars.data() + at;
      for( std::size_t k = 0; k < lens[i]; ++k ) {
        const std::size_t r = rand_below( 28 );
        p[k]                = r < 26 ? char( 'a' + r ) : ( r == 26 ? '_' : char( '0' + k % 10 ) );
      }
      p[lens[i]] = 0;
      at += lens[i] + 1;
    }
    at = 0;
    for( std::size_t i = 0; i < n; ++i ) {
      s.push_back( slice{ chars.data() + at, lens[i] } );
      z.push_back( chars.data() + at );
      at += lens[i] + 1;
    }
  }
};

// --- timing ---------------------------------------------------------------------------------

template <class C> struct method {
  const char *name;
  void ( *op )( C & );
  bool check; // compare its output with the first method's
};

using clock_type = std::chrono::steady_clock;

template <class C> double time_ops( void ( *op )( C & ), C &c, std::size_t k ) {
  const clock_type::time_point t0 = clock_type::now();
  for( std::size_t i = 0; i < k; ++i ) {
    op( c );
  }
  const clock_type::time_point t1 = clock_type::now();
  return std::chrono::duration<double, std::nano>( t1 - t0 ).count();
}

// ns per operation: the fastest of 7 samples of at least 2 ms each.
template <class C> double ns_per_op( void ( *op )( C & ), C &c ) {
  const double target = 2e6;
  std::size_t  k      = 1;
  double       ns     = time_ops( op, c, k );
  while( ns < target ) {
    const double scale = ns < 1000.0 ? 64.0 : 1.2 * target / ns;
    k                  = std::size_t( double( k ) * ( scale < 2.0 ? 2.0 : scale ) );
    ns                 = time_ops( op, c, k );
  }
  double best = ns;
  for( int r = 0; r < 7; ++r ) {
    const double t = time_ops( op, c, k );
    best           = t < best ? t : best;
  }
  return best / double( k );
}

// Runs every method twice; prints ns per unit, ns per output byte and the arena's bytes per
// output byte. `units` is how many units (names, lines, numbers, ...) one operation handles.
template <class C>
void run_group(
  const char *title, const method<C> *m, int count, C &c, const result &r, double units
) {
  double        ns[2][24];
  std::size_t   out_bytes[24];
  std::size_t   arena_bytes[24];
  std::string   ref;
  std::size_t   ref_bytes = 0;
  std::uint64_t ref_sum   = 0;
  std::string   notes;
  for( int run = 0; run < 2; ++run ) {
    for( int i = 0; i < count; ++i ) {
      ns[run][i] = ns_per_op( m[i].op, c ) / units;
      if( run != 0 ) {
        continue;
      }
      out_bytes[i]   = r.out_bytes;
      arena_bytes[i] = r.arena_bytes;
      if( i == 0 ) {
        ref.assign( r.out.data, r.out.len );
        ref_bytes = r.out_bytes;
        ref_sum   = r.sum;
      } else if( m[i].check ) {
        if(
          r.out.len != ref.size() || std::memcmp( r.out.data, ref.data(), ref.size() ) != 0 ||
          r.out_bytes != ref_bytes || r.sum != ref_sum
        ) {
          notes +=
            std::string( "check: " ) + m[i].name + "'s output differs from " + m[0].name + "'s\n";
        }
      }
    }
  }
  std::printf( "\n%s\n\n", title );
  std::printf( "| method | run 1 ns | run 2 ns | ns/byte | x %s | arena/output |\n", m[0].name );
  std::printf( "|---|---:|---:|---:|---:|---:|\n" );
  for( int i = 0; i < count; ++i ) {
    const double best     = ns[0][i] < ns[1][i] ? ns[0][i] : ns[1][i];
    const double per_unit = double( out_bytes[i] ) / units;
    char         waste[32];
    if( arena_bytes[i] == 0 ) {
      std::snprintf( waste, sizeof waste, "-" );
    } else {
      std::snprintf(
        waste, sizeof waste, "%.2f", double( arena_bytes[i] ) / double( out_bytes[i] )
      );
    }
    std::printf(
      "| %s | %.2f | %.2f | %.3f | %.2f | %s |\n", m[i].name, ns[0][i], ns[1][i],
      per_unit > 0 ? best / per_unit : 0.0, ns[0][i] / ns[0][0], waste
    );
  }
  if( !notes.empty() ) {
    std::printf( "\n%s", notes.c_str() );
  }
}

// --- 1. join --------------------------------------------------------------------------------

struct join_ctx {
  arenas          &a;
  const name_list &names;
  std::size_t      n;
  std::string      s, s2;
  result           r;
};

const slice k_sep = { ", ", 2 };

template <grow_kind G, bool StyxCopy = false> NOINL void kit_join_builder( join_ctx &c ) {
  c.a.reset();
  arena_ref            ar = G == own_arena ? arena_ref( c.a.own1 ) : arena_ref( c.a.main );
  builder<G, StyxCopy> b( ar );
  for( std::size_t i = 0; i < c.n; ++i ) {
    if( i != 0 ) {
      b.append( k_sep );
    }
    b.append( c.names.s[i] );
  }
  const str out = b.template finish<false>();
  c.r           = result{ slice{ out.data, out.len }, out.len, c.a.used(), 0 };
  g_sink        = std::uint64_t( out.len );
}

// Literal: the separator goes through string_builder's char-array append; otherwise as a
// str_slice, whose length the copy only sees at run time (except with clang and gcc's
// __builtin_constant_p after inlining).
template <bool Literal> NOINL void kit_join_col( join_ctx &c ) {
  c.a.reset();
  col::string_builder  b( c.a.main );
  const col::str_slice sep( ", ", 2 );
  for( std::size_t i = 0; i < c.n; ++i ) {
    if( i != 0 ) {
      if constexpr( Literal ) {
        b.append( ", " );
      } else {
        b.append( sep );
      }
    }
    b.append( col::str_slice( c.names.s[i].data, c.names.s[i].len ) );
  }
  const col::str_slice out = b.contents();
  c.r                      = result{ slice{ out.data, out.size }, out.size, c.a.used(), 0 };
  g_sink                   = std::uint64_t( out.size );
}

NOINL void kit_join_cat( join_ctx &c ) {
  c.a.reset();
  const str out = cat_join( c.a.main, c.names.s.data(), c.n, k_sep );
  c.r           = result{ slice{ out.data, out.len }, out.len, c.a.used(), 0 };
  g_sink        = std::uint64_t( out.len );
}

// chains.cpp's line.
NOINL void kit_join_std_plus( join_ctx &c ) {
  std::string s;
  for( std::size_t i = 0; i < c.n; ++i ) {
    s += std::string( s.empty() ? "" : ", " ) + c.names.z[i];
  }
  c.s    = std::move( s );
  c.r    = result{ slice{ c.s.data(), c.s.size() }, c.s.size(), 0, 0 };
  g_sink = std::uint64_t( c.s.size() );
}

NOINL void kit_join_std_append( join_ctx &c ) {
  std::string s;
  for( std::size_t i = 0; i < c.n; ++i ) {
    if( i != 0 ) {
      s.append( ", ", 2 );
    }
    s.append( c.names.s[i].data, c.names.s[i].len );
  }
  c.s    = std::move( s );
  c.r    = result{ slice{ c.s.data(), c.s.size() }, c.s.size(), 0, 0 };
  g_sink = std::uint64_t( c.s.size() );
}

NOINL void kit_join_std_reserve( join_ctx &c ) {
  std::size_t total = c.n == 0 ? 0 : 2 * ( c.n - 1 );
  for( std::size_t i = 0; i < c.n; ++i ) {
    total += c.names.s[i].len;
  }
  std::string s;
  s.reserve( total );
  for( std::size_t i = 0; i < c.n; ++i ) {
    if( i != 0 ) {
      s.append( ", ", 2 );
    }
    s.append( c.names.s[i].data, c.names.s[i].len );
  }
  c.s    = std::move( s );
  c.r    = result{ slice{ c.s.data(), c.s.size() }, c.s.size(), 0, 0 };
  g_sink = std::uint64_t( c.s.size() );
}

// Two lists in turn on one arena (even names to the first, odd to the second), as chains builds
// bad_names and unmeasured side by side. own_arena gives each list its own arena.
template <grow_kind G> NOINL void kit_join2_builder( join_ctx &c ) {
  c.a.reset();
  arena_ref  a1 = G == own_arena ? arena_ref( c.a.own1 ) : arena_ref( c.a.main );
  arena_ref  a2 = G == own_arena ? arena_ref( c.a.own2 ) : arena_ref( c.a.main );
  builder<G> b1( a1 );
  builder<G> b2( a2 );
  for( std::size_t i = 0; i < c.n; ++i ) {
    builder<G> &b = ( i & 1 ) != 0 ? b2 : b1;
    if( i > 1 ) {
      b.append( k_sep );
    }
    b.append( c.names.s[i] );
  }
  const str o1 = b1.template finish<false>();
  const str o2 = b2.template finish<false>();
  c.r          = result{ slice{ o1.data, o1.len }, o1.len + o2.len, c.a.used(), o2.len };
  g_sink       = std::uint64_t( o1.len + o2.len );
}

NOINL void kit_join2_std_append( join_ctx &c ) {
  std::string s1, s2;
  for( std::size_t i = 0; i < c.n; ++i ) {
    std::string &s = ( i & 1 ) != 0 ? s2 : s1;
    if( i > 1 ) {
      s.append( ", ", 2 );
    }
    s.append( c.names.s[i].data, c.names.s[i].len );
  }
  c.s    = std::move( s1 );
  c.s2   = std::move( s2 );
  c.r    = result{ slice{ c.s.data(), c.s.size() }, c.s.size() + c.s2.size(), 0, c.s2.size() };
  g_sink = std::uint64_t( c.s.size() );
}

void run_join( arenas &a, const name_list &names, std::size_t n ) {
  join_ctx c{ a, names, n, std::string(), std::string(), result{} };
  // clang-format off
  const method<join_ctx> one[] = {
    { "top_double", kit_join_builder<top_double>, true },
    { "top_double mem::copy", kit_join_builder<top_double, true>, true },
    { "col::string_builder", kit_join_col<true>, true },
    { "col::string_builder slice", kit_join_col<false>, true },
    { "top_exact", kit_join_builder<top_exact>, true },
    { "copy_double", kit_join_builder<copy_double>, true },
    { "own_arena", kit_join_builder<own_arena>, true },
    { "cat_once", kit_join_cat, true },
    { "std_plus", kit_join_std_plus, true },
    { "std_append", kit_join_std_append, true },
    { "std_reserve", kit_join_std_reserve, true },
  };
  const method<join_ctx> two[] = {
    { "top_double", kit_join2_builder<top_double>, true },
    { "top_exact", kit_join2_builder<top_exact>, true },
    { "copy_double", kit_join2_builder<copy_double>, true },
    { "own_arena", kit_join2_builder<own_arena>, true },
    { "std_append", kit_join2_std_append, true },
  };
  // clang-format on
  char title[160];
  std::snprintf( title, sizeof title, "Join %zu names with \", \": ns per name", n );
  run_group( title, one, int( sizeof one / sizeof one[0] ), c, c.r, double( n ) );
  std::snprintf( title, sizeof title, "Two lists in turn, %zu names in all: ns per name", n );
  run_group( title, two, int( sizeof two / sizeof two[0] ), c, c.r, double( n ) );
}

// --- 2. generated source lines --------------------------------------------------------------

const std::size_t k_lines = 1000;

struct line_ctx {
  arenas                  &a;
  const name_list         &names;
  const char              *types[4];
  const char              *pools[4];
  std::vector<str>         out;
  std::vector<std::string> std_out;
  result                   r;
};

inline std::int64_t line_int1( std::size_t i ) { return std::int64_t( i * 7919 % 100000 ); }
inline std::int64_t line_int2( std::size_t i ) { return std::int64_t( i % 64 ); }

void line_done( line_ctx &c, std::size_t bytes ) {
  const str last = c.out[k_lines - 1];
  c.r            = result{ slice{ last.data, last.len }, bytes, c.a.used(), 0 };
  g_sink         = std::uint64_t( bytes );
}

void std_line_done( line_ctx &c, std::size_t bytes ) {
  const std::string &last = c.std_out[k_lines - 1];
  c.r                     = result{ slice{ last.data(), last.size() }, bytes, 0, 0 };
  g_sink                  = std::uint64_t( bytes );
}

// const <type> <name> = in.<pool>[<int1>][<int2>];
template <grow_kind G, bool Zero, bool StyxCopy = false>
NOINL void kit_lines_builder( line_ctx &c ) {
  c.a.reset();
  arena_ref   ar    = G == own_arena ? arena_ref( c.a.own1 ) : arena_ref( c.a.main );
  std::size_t bytes = 0;
  for( std::size_t i = 0; i < k_lines; ++i ) {
    builder<G, StyxCopy> b( ar );
    b.append( slice{ "const ", 6 } );
    b.append( sl( c.types[i & 3] ) );
    b.append( ' ' );
    b.append( c.names.s[i] );
    b.append( slice{ " = in.", 6 } );
    b.append( sl( c.pools[( i >> 2 ) & 3] ) );
    b.append( '[' );
    b.append_int( line_int1( i ) );
    b.append( slice{ "][", 2 } );
    b.append_int( line_int2( i ) );
    b.append( slice{ "];", 2 } );
    c.out[i] = b.template finish<Zero>();
    bytes += c.out[i].len;
  }
  line_done( c, bytes );
}

template <bool Zero> NOINL void kit_lines_cat( line_ctx &c ) {
  c.a.reset();
  std::size_t bytes = 0;
  for( std::size_t i = 0; i < k_lines; ++i ) {
    c.out[i] = cat<Zero>(
      c.a.main, { "const ", c.types[i & 3], " ", c.names.s[i], " = in.", c.pools[( i >> 2 ) & 3],
                  "[", line_int1( i ), "][", line_int2( i ), "];" }
    );
    bytes += c.out[i].len;
  }
  line_done( c, bytes );
}

// snprintf into a stack buffer, then copied into the arena with a closing zero.
NOINL void kit_lines_snprintf( line_ctx &c ) {
  c.a.reset();
  std::size_t bytes = 0;
  for( std::size_t i = 0; i < k_lines; ++i ) {
    char      buf[128];
    const int n = std::snprintf(
      buf, sizeof buf, "const %s %s = in.%s[%lld][%lld];", c.types[i & 3], c.names.z[i],
      c.pools[( i >> 2 ) & 3], (long long)line_int1( i ), (long long)line_int2( i )
    );
    char *d = static_cast<char *>( c.a.main.push_bytes( std::size_t( n ) + 1, 1 ) );
    std::memcpy( d, buf, std::size_t( n ) + 1 );
    c.out[i] = str{ d, std::size_t( n ) };
    bytes += std::size_t( n );
  }
  line_done( c, bytes );
}

// generate.cpp's way: an operator+ chain with std::to_string.
NOINL void kit_lines_std_plus( line_ctx &c ) {
  c.std_out.clear();
  std::size_t bytes = 0;
  for( std::size_t i = 0; i < k_lines; ++i ) {
    c.std_out.push_back(
      std::string( "const " ) + c.types[i & 3] + " " + c.names.z[i] + " = in." +
      c.pools[( i >> 2 ) & 3] + "[" + std::to_string( line_int1( i ) ) + "][" +
      std::to_string( line_int2( i ) ) + "];"
    );
    bytes += c.std_out.back().size();
  }
  std_line_done( c, bytes );
}

inline void append_int( std::string &s, std::int64_t v ) {
  char                       buf[24];
  const std::to_chars_result r = std::to_chars( buf, buf + sizeof buf, v );
  s.append( buf, std::size_t( r.ptr - buf ) );
}

template <bool Reserve> NOINL void kit_lines_std_append( line_ctx &c ) {
  c.std_out.clear();
  std::size_t bytes = 0;
  for( std::size_t i = 0; i < k_lines; ++i ) {
    std::string s;
    if constexpr( Reserve ) {
      s.reserve( 64 );
    }
    s += "const ";
    s += c.types[i & 3];
    s += ' ';
    s.append( c.names.s[i].data, c.names.s[i].len );
    s += " = in.";
    s += c.pools[( i >> 2 ) & 3];
    s += '[';
    append_int( s, line_int1( i ) );
    s += "][";
    append_int( s, line_int2( i ) );
    s += "];";
    bytes += s.size();
    c.std_out.push_back( std::move( s ) );
  }
  std_line_done( c, bytes );
}

void run_lines( arenas &a, const name_list &names ) {
  line_ctx c{
    a,
    names,
    { "float", "double", "vec3", "mat4" },
    { "a", "pos", "vel", "weights" },
    std::vector<str>( k_lines ),
    std::vector<std::string>(),
    result{}
  };
  c.std_out.reserve( k_lines );
  // clang-format off
  const method<line_ctx> m[] = {
    { "top_double", kit_lines_builder<top_double, false>, true },
    { "top_double mem::copy", kit_lines_builder<top_double, false, true>, true },
    { "top_double+zero", kit_lines_builder<top_double, true>, true },
    { "top_exact", kit_lines_builder<top_exact, false>, true },
    { "top_exact+zero", kit_lines_builder<top_exact, true>, true },
    { "copy_double", kit_lines_builder<copy_double, false>, true },
    { "own_arena", kit_lines_builder<own_arena, false>, true },
    { "cat_once", kit_lines_cat<false>, true },
    { "cat_once+zero", kit_lines_cat<true>, true },
    { "snprintf+copy", kit_lines_snprintf, true },
    { "std_plus", kit_lines_std_plus, true },
    { "std_append", kit_lines_std_append<false>, true },
    { "std_reserve", kit_lines_std_append<true>, true },
  };
  // clang-format on
  run_group(
    "1000 generated source lines, 11 pieces each with two integers: ns per line", m,
    int( sizeof m / sizeof m[0] ), c, c.r, double( k_lines )
  );
}

// --- 3. numbers -----------------------------------------------------------------------------

const std::size_t k_numbers = 10000;

struct num_ctx {
  arenas                   &a;
  std::vector<std::int64_t> ints;
  std::vector<double>       doubles;
  std::string               s;
  result                    r;
};

void num_done( num_ctx &c, str out ) {
  c.r    = result{ slice{ out.data, out.len }, out.len, c.a.used(), 0 };
  g_sink = std::uint64_t( out.len );
}

void num_std_done( num_ctx &c ) {
  c.r    = result{ slice{ c.s.data(), c.s.size() }, c.s.size(), 0, 0 };
  g_sink = std::uint64_t( c.s.size() );
}

NOINL void kit_ints_hand( num_ctx &c ) {
  c.a.reset();
  builder<top_double> b( c.a.main );
  for( std::size_t i = 0; i < k_numbers; ++i ) {
    b.append_int( c.ints[i] );
    b.append( ' ' );
  }
  num_done( c, b.finish<false>() );
}

NOINL void kit_ints_to_chars( num_ctx &c ) {
  c.a.reset();
  builder<top_double> b( c.a.main );
  for( std::size_t i = 0; i < k_numbers; ++i ) {
    char                      *p = b.tail( 24 );
    const std::to_chars_result t = std::to_chars( p, p + 24, c.ints[i] );
    b.commit( std::size_t( t.ptr - p ) );
    b.append( ' ' );
  }
  num_done( c, b.finish<false>() );
}

NOINL void kit_ints_snprintf( num_ctx &c ) {
  c.a.reset();
  builder<top_double> b( c.a.main );
  for( std::size_t i = 0; i < k_numbers; ++i ) {
    char     *p = b.tail( 32 );
    const int n = std::snprintf( p, 32, "%lld", (long long)c.ints[i] );
    b.commit( std::size_t( n ) );
    b.append( ' ' );
  }
  num_done( c, b.finish<false>() );
}

NOINL void kit_ints_std_to_string( num_ctx &c ) {
  std::string s;
  for( std::size_t i = 0; i < k_numbers; ++i ) {
    s += std::to_string( c.ints[i] );
    s += ' ';
  }
  c.s = std::move( s );
  num_std_done( c );
}

NOINL void kit_ints_std_to_chars( num_ctx &c ) {
  std::string s;
  for( std::size_t i = 0; i < k_numbers; ++i ) {
    append_int( s, c.ints[i] );
    s += ' ';
  }
  c.s = std::move( s );
  num_std_done( c );
}

NOINL void kit_ints_ostringstream( num_ctx &c ) {
  std::ostringstream os;
  for( std::size_t i = 0; i < k_numbers; ++i ) {
    os << c.ints[i] << ' ';
  }
  c.s = os.str();
  num_std_done( c );
}

NOINL void kit_doubles_hand( num_ctx &c ) {
  c.a.reset();
  builder<top_double> b( c.a.main );
  for( std::size_t i = 0; i < k_numbers; ++i ) {
    b.append_fixed3( c.doubles[i] );
    b.append( ' ' );
  }
  num_done( c, b.finish<false>() );
}

NOINL void kit_doubles_to_chars( num_ctx &c ) {
  c.a.reset();
  builder<top_double> b( c.a.main );
  for( std::size_t i = 0; i < k_numbers; ++i ) {
    char                      *p = b.tail( 32 );
    const std::to_chars_result t =
      std::to_chars( p, p + 32, c.doubles[i], std::chars_format::fixed, 3 );
    b.commit( std::size_t( t.ptr - p ) );
    b.append( ' ' );
  }
  num_done( c, b.finish<false>() );
}

NOINL void kit_doubles_snprintf( num_ctx &c ) {
  c.a.reset();
  builder<top_double> b( c.a.main );
  for( std::size_t i = 0; i < k_numbers; ++i ) {
    char     *p = b.tail( 32 );
    const int n = std::snprintf( p, 32, "%.3f", c.doubles[i] );
    b.commit( std::size_t( n ) );
    b.append( ' ' );
  }
  num_done( c, b.finish<false>() );
}

// std::to_string( double ) is "%f": 6 decimals, so its output is longer and not compared.
NOINL void kit_doubles_std_to_string( num_ctx &c ) {
  std::string s;
  for( std::size_t i = 0; i < k_numbers; ++i ) {
    s += std::to_string( c.doubles[i] );
    s += ' ';
  }
  c.s = std::move( s );
  num_std_done( c );
}

NOINL void kit_doubles_std_to_chars( num_ctx &c ) {
  std::string s;
  for( std::size_t i = 0; i < k_numbers; ++i ) {
    char                       buf[32];
    const std::to_chars_result t =
      std::to_chars( buf, buf + sizeof buf, c.doubles[i], std::chars_format::fixed, 3 );
    s.append( buf, std::size_t( t.ptr - buf ) );
    s += ' ';
  }
  c.s = std::move( s );
  num_std_done( c );
}

NOINL void kit_doubles_ostringstream( num_ctx &c ) {
  std::ostringstream os;
  os << std::fixed << std::setprecision( 3 );
  for( std::size_t i = 0; i < k_numbers; ++i ) {
    os << c.doubles[i] << ' ';
  }
  c.s = os.str();
  num_std_done( c );
}

// How many of the hand formatter's doubles differ from snprintf's "%.3f".
std::size_t fixed3_mismatches( const std::vector<double> &v ) {
  std::size_t bad = 0;
  for( std::size_t i = 0; i < v.size(); ++i ) {
    char      a[40];
    char      b[40];
    const int n = std::snprintf( a, sizeof a, "%.3f", v[i] );
    if(
      format_fixed3( b, v[i] ) != std::size_t( n ) || std::memcmp( a, b, std::size_t( n ) ) != 0
    ) {
      ++bad;
    }
  }
  return bad;
}

void run_numbers( arenas &a ) {
  num_ctx c{ a, std::vector<std::int64_t>(), std::vector<double>(), std::string(), result{} };
  for( std::size_t i = 0; i < k_numbers; ++i ) {
    // 1 to 10 digits, a quarter negative
    const std::int64_t v = std::int64_t( next_rand() % k_pow10[1 + rand_below( 10 )] );
    c.ints.push_back( rand_below( 4 ) == 0 ? -v : v );
    // 0.001 to 1e6, a quarter negative
    const double d =
      double( next_rand() >> 11 ) / 9007199254740992.0 * double( k_pow10[rand_below( 7 )] );
    c.doubles.push_back( rand_below( 4 ) == 0 ? -d : d );
  }
  // clang-format off
  const method<num_ctx> ints[] = {
    { "builder_hand", kit_ints_hand, true },
    { "builder_to_chars", kit_ints_to_chars, true },
    { "builder_snprintf", kit_ints_snprintf, true },
    { "std_to_string", kit_ints_std_to_string, true },
    { "std_to_chars", kit_ints_std_to_chars, true },
    { "ostringstream", kit_ints_ostringstream, true },
  };
  const method<num_ctx> doubles[] = {
    { "builder_snprintf", kit_doubles_snprintf, true },
    { "builder_to_chars", kit_doubles_to_chars, true },
    { "builder_hand", kit_doubles_hand, true },
    { "std_to_string %f", kit_doubles_std_to_string, false },
    { "std_to_chars", kit_doubles_std_to_chars, true },
    { "ostringstream", kit_doubles_ostringstream, true },
  };
  // clang-format on
  run_group(
    "10000 integers (1-10 digits, a quarter negative), each and a space appended to one "
    "string: ns per number",
    ints, int( sizeof ints / sizeof ints[0] ), c, c.r, double( k_numbers )
  );
  run_group(
    "10000 doubles as \"%.3f\" (0 to 1e6, a quarter negative), each and a space appended to one "
    "string: ns per number",
    doubles, int( sizeof doubles / sizeof doubles[0] ), c, c.r, double( k_numbers )
  );
  std::printf(
    "\nbuilder_hand's doubles that differ from snprintf's \"%%.3f\": %zu of %zu\n",
    fixed3_mismatches( c.doubles ), k_numbers
  );
}

// --- 4. fields ------------------------------------------------------------------------------

const std::size_t k_field_lines = 2000;
const int         k_ops         = 24;

struct field_ctx {
  std::vector<char>             text;
  std::vector<slice>            lines;
  std::vector<std::string_view> sv_lines;
  std::vector<std::string>      std_lines;
  slice                         precisions[2];
  slice                         paths[4];
  slice                         ops[k_ops];
  std::string_view              sv_precisions[2];
  std::string_view              sv_paths[4];
  std::string_view              sv_ops[k_ops];
  std::string                   std_precisions[2];
  std::string                   std_paths[4];
  std::string                   std_ops[k_ops];
  std::size_t                   bytes; // input bytes, for ns per byte
  result                        r;
};

const char *const k_precision_names[2] = { "float", "double" };
const char *const k_path_names[4]      = { "scalar", "sse", "avx", "avx512" };
// clang-format off
const char *const k_op_names[k_ops]    = {
  "vec3_add",     "vec3_sub",       "vec3_dot",      "vec3_cross",    "vec3_len",
  "vec3_norm",    "vec4_dot",       "vec4_norm",     "mat4_mul",      "mat4_inverse",
  "mat4_det",     "mat4_transpose", "mat3_mul_vec",  "quat_mul",      "quat_rotate",
  "quat_slerp",   "vec3_lerp",      "mat2_add",      "sin_cos",       "vec3_min",
  "vec3_max",     "mat4_mul_vec",   "vec3_reflect",  "quat_normalize"
};
// clang-format on

// Per line: the precision's index, the path's index, the op's index (k_ops if unknown), whether
// it starts with "vec3_", and the trimmed time field's length and position of its '.'.
inline std::uint64_t line_sum(
  int prec, int path, int op, bool vec3, std::size_t len, std::size_t dot
) {
  return std::uint64_t( prec ) + 2 * std::uint64_t( path ) + 8 * std::uint64_t( op ) +
         ( vec3 ? 256 : 0 ) + 512 * std::uint64_t( len ) + 16384 * std::uint64_t( dot );
}

NOINL void kit_fields_slice( field_ctx &c ) {
  const slice   vec3 = { "vec3_", 5 };
  std::uint64_t sum  = 0;
  for( std::size_t l = 0; l < c.lines.size(); ++l ) {
    const cut_res f0   = cut( c.lines[l], '\t' );
    const cut_res f1   = cut( f0.tail, '\t' );
    const cut_res f2   = cut( f1.tail, '\t' );
    int           prec = -1;
    for( int i = 0; i < 2; ++i ) {
      if( eq( f0.head, c.precisions[i] ) ) {
        prec = i;
      }
    }
    int path = -1;
    for( int i = 0; i < 4; ++i ) {
      if( eq( f1.head, c.paths[i] ) ) {
        path = i;
      }
    }
    int op = k_ops;
    for( int i = 0; i < k_ops; ++i ) {
      if( eq( f2.head, c.ops[i] ) ) {
        op = i;
        break;
      }
    }
    const slice ns = trim( f2.tail );
    sum += line_sum( prec, path, op, starts_with( f2.head, vec3 ), ns.len, find( ns, '.' ) );
  }
  c.r    = result{ slice{ nullptr, 0 }, c.bytes, 0, sum };
  g_sink = sum;
}

NOINL void kit_fields_string_view( field_ctx &c ) {
  std::uint64_t sum = 0;
  for( std::size_t l = 0; l < c.sv_lines.size(); ++l ) {
    const std::string_view line = c.sv_lines[l];
    const std::size_t      t0   = line.find( '\t' );
    const std::size_t      t1   = line.find( '\t', t0 + 1 );
    const std::size_t      t2   = line.find( '\t', t1 + 1 );
    const std::string_view f0   = line.substr( 0, t0 );
    const std::string_view f1   = line.substr( t0 + 1, t1 - t0 - 1 );
    const std::string_view f2   = line.substr( t1 + 1, t2 - t1 - 1 );
    std::string_view       f3   = line.substr( t2 + 1 );
    int                    prec = -1;
    for( int i = 0; i < 2; ++i ) {
      if( f0 == c.sv_precisions[i] ) {
        prec = i;
      }
    }
    int path = -1;
    for( int i = 0; i < 4; ++i ) {
      if( f1 == c.sv_paths[i] ) {
        path = i;
      }
    }
    int op = k_ops;
    for( int i = 0; i < k_ops; ++i ) {
      if( f2 == c.sv_ops[i] ) {
        op = i;
        break;
      }
    }
    const std::size_t b = f3.find_first_not_of( " \t" );
    if( b == std::string_view::npos ) {
      f3 = std::string_view();
    } else {
      f3 = f3.substr( b, f3.find_last_not_of( " \t" ) - b + 1 );
    }
    std::size_t dot = f3.find( '.' );
    if( dot == std::string_view::npos ) {
      dot = f3.size();
    }
    const bool vec3 = f2.size() >= 5 && f2.compare( 0, 5, "vec3_" ) == 0;
    sum += line_sum( prec, path, op, vec3, f3.size(), dot );
  }
  c.r    = result{ slice{ nullptr, 0 }, c.bytes, 0, sum };
  g_sink = sum;
}

NOINL void kit_fields_std_string( field_ctx &c ) {
  std::uint64_t sum = 0;
  for( std::size_t l = 0; l < c.std_lines.size(); ++l ) {
    const std::string &line = c.std_lines[l];
    const std::size_t  t0   = line.find( '\t' );
    const std::size_t  t1   = line.find( '\t', t0 + 1 );
    const std::size_t  t2   = line.find( '\t', t1 + 1 );
    const std::string  f0   = line.substr( 0, t0 );
    const std::string  f1   = line.substr( t0 + 1, t1 - t0 - 1 );
    const std::string  f2   = line.substr( t1 + 1, t2 - t1 - 1 );
    std::string        f3   = line.substr( t2 + 1 );
    int                prec = -1;
    for( int i = 0; i < 2; ++i ) {
      if( f0 == c.std_precisions[i] ) {
        prec = i;
      }
    }
    int path = -1;
    for( int i = 0; i < 4; ++i ) {
      if( f1 == c.std_paths[i] ) {
        path = i;
      }
    }
    int op = k_ops;
    for( int i = 0; i < k_ops; ++i ) {
      if( f2 == c.std_ops[i] ) {
        op = i;
        break;
      }
    }
    const std::size_t b = f3.find_first_not_of( " \t" );
    if( b == std::string::npos ) {
      f3.clear();
    } else {
      f3 = f3.substr( b, f3.find_last_not_of( " \t" ) - b + 1 );
    }
    std::size_t dot = f3.find( '.' );
    if( dot == std::string::npos ) {
      dot = f3.size();
    }
    const bool vec3 = f2.compare( 0, 5, "vec3_" ) == 0;
    sum += line_sum( prec, path, op, vec3, f3.size(), dot );
  }
  c.r    = result{ slice{ nullptr, 0 }, c.bytes, 0, sum };
  g_sink = sum;
}

void run_fields() {
  field_ctx c;
  for( int i = 0; i < 2; ++i ) {
    c.precisions[i]     = sl( k_precision_names[i] );
    c.sv_precisions[i]  = k_precision_names[i];
    c.std_precisions[i] = k_precision_names[i];
  }
  for( int i = 0; i < 4; ++i ) {
    c.paths[i]     = sl( k_path_names[i] );
    c.sv_paths[i]  = k_path_names[i];
    c.std_paths[i] = k_path_names[i];
  }
  for( int i = 0; i < k_ops; ++i ) {
    c.ops[i]     = sl( k_op_names[i] );
    c.sv_ops[i]  = k_op_names[i];
    c.std_ops[i] = k_op_names[i];
  }
  // "<precision>\t<path>\t<op>\t<spaces><ns><spaces>", a tenth with an unknown op
  std::string              text;
  std::vector<std::size_t> starts;
  for( std::size_t l = 0; l < k_field_lines; ++l ) {
    starts.push_back( text.size() );
    text += k_precision_names[rand_below( 2 )];
    text += '\t';
    text += k_path_names[rand_below( 4 )];
    text += '\t';
    text += rand_below( 10 ) == 0 ? "unknown_op" : k_op_names[rand_below( k_ops )];
    text += '\t';
    text.append( rand_below( 3 ), ' ' );
    char      buf[32];
    const int n =
      std::snprintf( buf, sizeof buf, "%.3f", double( rand_below( 1000000 ) ) / 1000.0 );
    text.append( buf, std::size_t( n ) );
    text.append( rand_below( 3 ), ' ' );
  }
  starts.push_back( text.size() );
  c.text.assign( text.begin(), text.end() );
  std::size_t bytes = 0;
  for( std::size_t l = 0; l < k_field_lines; ++l ) {
    const std::size_t len = starts[l + 1] - starts[l];
    c.lines.push_back( slice{ c.text.data() + starts[l], len } );
    c.sv_lines.push_back( std::string_view( c.text.data() + starts[l], len ) );
    c.std_lines.push_back( std::string( c.text.data() + starts[l], len ) );
    bytes += len;
  }
  c.bytes = bytes;
  // clang-format off
  const method<field_ctx> m[] = {
    { "slice", kit_fields_slice, true },
    { "string_view", kit_fields_string_view, true },
    { "std_string", kit_fields_std_string, true },
  };
  // clang-format on
  char title[200];
  std::snprintf(
    title, sizeof title,
    "%zu tab-separated lines (%.1f bytes each): split into 4 fields, look up 3 of them among "
    "known names, starts_with, trim, find: ns per line",
    k_field_lines, double( bytes ) / double( k_field_lines )
  );
  run_group( title, m, int( sizeof m / sizeof m[0] ), c, c.r, double( k_field_lines ) );
}

// --- 5. hashing -----------------------------------------------------------------------------

inline std::uint64_t fnv1a64( slice s ) {
  std::uint64_t h = 14695981039346656037ull;
  for( std::size_t i = 0; i < s.len; ++i ) {
    h ^= std::uint64_t( static_cast<unsigned char>( s.data[i] ) );
    h *= 1099511628211ull;
  }
  return h;
}

struct hash_ctx {
  std::vector<char>             text;
  std::vector<slice>            keys;
  std::vector<std::string_view> sv_keys;
  std::vector<std::string>      std_keys;
  result                        r;
};

NOINL void kit_hash_fnv_slice( hash_ctx &c ) {
  std::uint64_t sum = 0;
  for( std::size_t i = 0; i < c.keys.size(); ++i ) {
    sum += fnv1a64( c.keys[i] );
  }
  c.r.sum = sum;
  g_sink  = sum;
}

NOINL void kit_hash_std_string( hash_ctx &c ) {
  std::uint64_t sum = 0;
  for( std::size_t i = 0; i < c.std_keys.size(); ++i ) {
    sum += std::uint64_t( std::hash<std::string>()( c.std_keys[i] ) );
  }
  c.r.sum = sum;
  g_sink  = sum;
}

NOINL void kit_hash_std_string_view( hash_ctx &c ) {
  std::uint64_t sum = 0;
  for( std::size_t i = 0; i < c.sv_keys.size(); ++i ) {
    sum += std::uint64_t( std::hash<std::string_view>()( c.sv_keys[i] ) );
  }
  c.r.sum = sum;
  g_sink  = sum;
}

void run_hash( std::size_t len ) {
  hash_ctx          c;
  const std::size_t count = len < 64 ? 4096 : ( 256u << 10 ) / len;
  c.text.resize( count * len );
  for( std::size_t i = 0; i < c.text.size(); ++i ) {
    c.text[i] = char( 'a' + rand_below( 26 ) );
  }
  for( std::size_t i = 0; i < count; ++i ) {
    const char *p = c.text.data() + i * len;
    c.keys.push_back( slice{ p, len } );
    c.sv_keys.push_back( std::string_view( p, len ) );
    c.std_keys.push_back( std::string( p, len ) );
  }
  c.r = result{ slice{ nullptr, 0 }, count * len, 0, 0 };
  // clang-format off
  const method<hash_ctx> m[] = {
    { "fnv1a64_slice", kit_hash_fnv_slice, false },
    { "std_hash_string", kit_hash_std_string, false },
    { "std_hash_string_view", kit_hash_std_string_view, false },
  };
  // clang-format on
  char title[160];
  std::snprintf( title, sizeof title, "Hash %zu keys of %zu bytes: ns per key", count, len );
  run_group( title, m, int( sizeof m / sizeof m[0] ), c, c.r, double( count ) );
}

int main() {
  init_tables();
  std::printf(
    "ns = ns per unit named in each title (name, line, number, key), fastest sample, two runs;\n"
    "lower is better. ns/byte = the better run's ns / output bytes per unit (finished strings\n"
    "without closing zeros; fields: input bytes; hash: key bytes), lower is better. x <first> =\n"
    "ns / the first method's ns (run 1), below 1 = faster. arena/output = arena bytes in use\n"
    "after one operation / output bytes, 1.00 = no waste, - = no arena.\n"
  );
  arenas          a;
  const name_list names( 100000 );
  run_join( a, names, 10 );
  run_join( a, names, 300 );
  run_join( a, names, 100000 );
  run_lines( a, names );
  run_numbers( a );
  run_fields();
  run_hash( 8 );
  run_hash( 24 );
  run_hash( 100 );
  run_hash( 1000 );
  return 0;
}
