#!/bin/sh
# Copies the read-only checkout in /src to /work, leaving out .git and the build output, then runs
# the given command there (e.g. python3 build.py test-all). build/ in /work is kept between
# runs (when /work is a volume), so only what changed is rebuilt.
set -e
rsync -a --delete --exclude .git --exclude build /src/ /work/
cd /work
exec "$@"
