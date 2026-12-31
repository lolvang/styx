namespace styx {
  namespace thr {
    inline pool::pool( mem::arena_ref arena, const pool_options &o )
    : outside{ this, 0, arena }, options( o ),
      threads( o.threads != 0 ? o.threads : os::cpu_count() ), before{}, bell( 0 ), slots_used( 0 ),
      awake( 0 ), ending( false ), sleepers( 0 ), to_wake( 0 ), dozing( 0 ), slots_taken( 0 ) {
      threads = threads < 64 ? threads : 64; // a bit each in `dozing`
      lines = helpers::zeroed_lines<helpers::line>( usize( threads ) * helpers::slot_room, arena );
      slots = helpers::zeroed_lines<helpers::slot>( helpers::slot_room, arena );
      mail  = helpers::zeroed_lines<helpers::box>( threads, arena );
      helpers::box *queues =
        helpers::zeroed_lines<helpers::box>( usize( threads ) * helpers::queue_room, arena );
      helpers::branch *stacks =
        helpers::zeroed_lines<helpers::branch>( usize( threads ) * helpers::stack_room, arena );
      seats     = helpers::zeroed_lines<helpers::seat>( threads, arena );
      scratches = static_cast<mem::growing_arena *>(
        arena.push_bytes( threads * sizeof( mem::growing_arena ), alignof( mem::growing_arena ) )
      );
      worker *workers =
        static_cast<worker *>( arena.push_bytes( threads * sizeof( worker ), alignof( worker ) ) );
      for( uint32 i = 0; i < threads; ++i ) {
        new( scratches + i ) mem::growing_arena( 1 << 16, 1 << 16, options.scratch_room );
        new( workers + i ) worker{ this, i, mem::arena_ref( scratches[i] ) };
        seats[i].queue = queues + usize( i ) * helpers::queue_room;
        seats[i].stack = stacks + usize( i ) * helpers::stack_room;
      }
      outside.scratch   = mem::arena_ref( scratches[0] );
      const uint32 room = threads;
      uint32       own  = helpers::start_threads( *this, workers );
      while( own + 1 < threads ) { // the OS has no more: with as many as it had
        threads = own + 1;
        own     = helpers::start_threads( *this, workers );
      }
      for( uint32 i = threads; i < room; ++i ) {
        scratches[i].~growing_arena();
        seats[i].~seat();
      }
      // Last, as on Linux the new threads would be tied with it.
      if( options.own_cores ) {
        before = os::stay_on( os::core_cpus( 0 ) );
      }
    }

    inline pool::~pool() {
      os::stay_on( before );
      helpers::end_threads( *this, threads - 1 );
      for( uint32 i = 0; i < threads; ++i ) {
        scratches[i].~growing_arena();
        seats[i].~seat();
      }
    }

    template <class D>
    void run_pieces(
      worker &me, piece_fn fn, const D &data, uint32 count, uint32 grain, uint32 most_threads
    ) {
      static_assert(
        sizeof( D ) <= message_room && std::is_trivially_copyable<D>::value,
        "data is copied into each thread's line: give a pointer to something larger"
      );
      grain = helpers::grain_for( count, grain, me.of->threads );
      helpers::work w =
        helpers::open_group( me, fn, &data, sizeof( D ), count, grain, most_threads, true );
      helpers::wait_for( me, w );
    }

    inline void keep_awake( pool &p, bool on ) {
      if( !on ) {
        p.awake.fetch_sub( 1, std::memory_order_seq_cst );
        return;
      }
      p.awake.fetch_add( 1, std::memory_order_seq_cst );
      helpers::wake( p, p.threads );
    }

    inline void fetch( const void *p, usize bytes ) {
      const uintptr first = reinterpret_cast<uintptr>( p ) / 64 * 64;
      for( uintptr at = first; at < reinterpret_cast<uintptr>( p ) + bytes; at += 64 ) {
#if defined( __clang__ ) || defined( __GNUC__ )
        __builtin_prefetch( reinterpret_cast<const void *>( at ) );
#elif defined( _M_ARM64 )
        __prefetch( reinterpret_cast<const void *>( at ) );
#elif defined( _MSC_VER )
        _mm_prefetch( reinterpret_cast<const char *>( at ), _MM_HINT_T0 );
#else
#error "styx: no prefetch for this compiler; add it to threads/pool.inl"
#endif
      }
    }
  } // namespace thr
} // namespace styx
