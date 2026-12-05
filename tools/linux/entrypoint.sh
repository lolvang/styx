#!/bin/sh
# Copies the read-only checkout in /src to /work, leaving out .git and the build output, then runs
# the given command there (e.g. zig build test-all). .zig-cache and build/ in /work are kept between
# runs (when /work is a volume), so only what changed is rebuilt.
set -e
rsync -a --delete --exclude .git --exclude .zig-cache --exclude zig-out --exclude build /src/ /work/
cd /work
exec "$@"
