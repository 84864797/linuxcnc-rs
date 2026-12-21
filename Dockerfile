FROM debian:bookworm AS builder
ENV DEBIAN_FRONTEND=noninteractive LC_ALL=C.UTF-8 DEB_BUILD_OPTIONS=parallel=2
RUN apt-get update && apt-get install -y --no-install-recommends git ca-certificates python3 dpkg-dev lsb-release build-essential fakeroot dh-python debhelper devscripts && useradd -m build
WORKDIR /home/build
COPY --chown=build:build . /home/build/linuxcnc-rs/
USER build
WORKDIR /home/build/linuxcnc-rs
RUN tar --transform="s,^\.,linuxcnc-rs," -czf /tmp/linuxcnc-rs-source.tar.gz . && ./debian/configure no-docs
USER root
RUN apt-get update && apt-get -y --no-install-recommends build-dep ./
USER build
RUN bash packaging/linuxcnc-rs/package.sh && mkdir ../out && cp ../linuxcnc-rs_*.deb ../store-benchmark.json ../out/ && cp /tmp/linuxcnc-rs-source.tar.gz ../out/linuxcnc-rs-source.tar.gz
FROM debian:bookworm AS verify
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get -y --no-install-recommends install linuxcnc-uspace
COPY --from=builder /home/build/out/linuxcnc-rs_*.deb /tmp/
COPY --from=builder /home/build/linuxcnc-rs/packaging/linuxcnc-rs/coinstall.sh /tmp/
RUN bash /tmp/coinstall.sh /tmp/linuxcnc-rs_*.deb
FROM scratch
COPY --from=builder /home/build/out/ /
COPY --from=verify /tmp/coinstall.txt /

