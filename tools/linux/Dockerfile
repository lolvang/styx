# The clang build on Linux: Debian with zig and Python. linux.py regenerates the single headers before it runs.
# tools/linux/linux.py builds this image and runs build.py in it; see its docstring.
FROM debian:bookworm-slim

ARG ZIG_VERSION=0.17.1
RUN apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl python3 xz-utils rsync \
 && rm -rf /var/lib/apt/lists/*
RUN curl -fsSL "https://ziglang.org/download/${ZIG_VERSION}/zig-x86_64-linux-${ZIG_VERSION}.tar.xz" -o /tmp/zig.tar.xz \
 && mkdir -p /opt/zig \
 && tar -xJf /tmp/zig.tar.xz -C /opt/zig --strip-components=1 \
 && rm /tmp/zig.tar.xz \
 && ln -s /opt/zig/zig /usr/local/bin/zig

# sed strips CRs in case the script was checked out with CRLF line endings.
COPY entrypoint.sh /usr/local/bin/styx-entrypoint
RUN sed -i 's/\r$//' /usr/local/bin/styx-entrypoint && chmod +x /usr/local/bin/styx-entrypoint
WORKDIR /work
ENTRYPOINT ["styx-entrypoint"]
