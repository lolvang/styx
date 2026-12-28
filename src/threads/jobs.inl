namespace styx {
  namespace thr {
    template <class R, class A>
    job<R> start(
      worker &me, R ( *fn )( const A &, worker & ), const typename given<A>::type &args,
      mem::arena_ref arena
    ) {
      static_assert( std::is_trivially_destructible<A>::value, "arenas run no destructors" );
      typedef helpers::one_call<R, A> with_args;
      helpers::work                  *w      = arena.push_array<helpers::work>( 1 );
      R                              *result = helpers::room_for<R>( 1, arena );
      if constexpr(
        sizeof( with_args ) <= message_room && alignof( with_args ) <= 8 &&
        std::is_trivially_copyable<A>::value
      ) {
        const with_args c = { fn, result, args };
        *w                = helpers::open_single( me, with_args::piece, &c, sizeof( c ) );
      } else {
        typedef helpers::many_call<R, A> call;
        const A   *copy = new( arena.push_bytes( sizeof( A ), alignof( A ) ) ) A( args );
        const call c    = { fn, nullptr, copy, result };
        *w              = helpers::open_single( me, call::piece, &c, sizeof( c ) );
      }
      return helpers::job_of<R>( w, result );
    }

    template <class R, class A>
    jobs<R> start_all(
      worker &me, R ( *fn )( const A &, worker & ), typename given<col::slice<const A>>::type args,
      mem::arena_ref arena, uint32 grain, typename given<fetch_fn<A>>::type ahead
    ) {
      typedef helpers::many_call<R, A> call;
      const uint32                     count = uint32( args.count );
      helpers::work                   *w     = arena.push_array<helpers::work>( 1 );
      const call c = { fn, ahead, args.data, helpers::room_for<R>( count, arena ) };
      if( count == 1 ) {
        *w = helpers::open_single( me, call::piece, &c, sizeof( c ) );
      } else {
        grain = helpers::grain_for( count, grain, me.of->threads );
        *w    = helpers::open_group( me, call::piece, &c, sizeof( c ), count, grain, ~0u, false );
      }
      if constexpr( std::is_void<R>::value ) {
        return jobs<R>{ w, count };
      } else {
        return jobs<R>{ w, c.results, count };
      }
    }

    template <class R> R &wait( worker &me, const job<R> &j ) {
      helpers::wait_for( me, *j.w );
      return *j.result;
    }
    template <class R> col::slice<R> wait( worker &me, const jobs<R> &js ) {
      helpers::wait_for( me, *js.w );
      return col::slice<R>{ js.results, js.count };
    }
    inline void wait( worker &me, const job<void> &j ) { helpers::wait_for( me, *j.w ); }
    inline void wait( worker &me, const jobs<void> &js ) { helpers::wait_for( me, *js.w ); }
    template <class... J> void wait_all( worker &me, const J &...js ) {
      ( helpers::wait_for( me, *js.w ), ... );
    }

    template <class J> bool is_done( worker &me, const J &j ) { return helpers::over( me, *j.w ); }

    template <class R, class A>
    two<R> both(
      worker &me, R ( *fn )( const A &, worker & ), const typename given<A>::type &a,
      const typename given<A>::type &b
    ) {
      static_assert( std::is_trivially_destructible<R>::value, "as for the other jobs" );
      typedef helpers::both_call<R, A> call;
      call                             c;
      c.fn               = fn;
      c.b                = &b;
      const bool  pushed = helpers::push_branch( me, call::run, &c );
      const usize mark   = me.scratch.pos();
      const R     first  = fn( a, me );
      me.scratch.pop( me.scratch.pos() - mark );
      helpers::end_both( me, c, pushed );
      return two<R>{ first, *reinterpret_cast<R *>( c.result ) };
    }
    template <class A>
    void both(
      worker &me, void ( *fn )( const A &, worker & ), const typename given<A>::type &a,
      const typename given<A>::type &b
    ) {
      typedef helpers::both_call<void, A> call;
      call                                c      = { fn, &b };
      const bool                          pushed = helpers::push_branch( me, call::run, &c );
      const usize                         mark   = me.scratch.pos();
      fn( a, me );
      me.scratch.pop( me.scratch.pos() - mark );
      helpers::end_both( me, c, pushed );
    }

    template <class R, class A>
    col::slice<R> run_all(
      worker &me, R ( *fn )( const A &, worker & ), typename given<col::slice<const A>>::type args,
      mem::arena_ref arena, uint32 grain, typename given<fetch_fn<A>>::type ahead
    ) {
      typedef helpers::many_call<R, A> call;
      const uint32                     count = uint32( args.count );
      const call c = { fn, ahead, args.data, helpers::room_for<R>( count, arena ) };
      run_pieces( me, call::piece, c, count, helpers::grain_for( count, grain, me.of->threads ) );
      return col::slice<R>{ c.results, count };
    }
    template <class A>
    void run_all(
      worker                                   &me, void ( *fn )( const A &, worker & ),
      typename given<col::slice<const A>>::type args, uint32 grain,
      typename given<fetch_fn<A>>::type ahead
    ) {
      typedef helpers::many_call<void, A> call;
      const uint32                        count = uint32( args.count );
      const call                          c     = { fn, ahead, args.data, nullptr };
      run_pieces( me, call::piece, c, count, helpers::grain_for( count, grain, me.of->threads ) );
    }
  } // namespace thr
} // namespace styx
