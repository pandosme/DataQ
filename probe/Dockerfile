ARG ARCH=aarch64
ARG VERSION=12.11.0
FROM docker.io/axisecp/acap-native-sdk:${VERSION}-${ARCH}-ubuntu24.04
COPY probe /opt/app
COPY LICENSE /opt/app/LICENSE
WORKDIR /opt/app
ARG MANIFEST=manifest.json
RUN . /opt/axis/acapsdk/environment-setup* && acap-build . -m "$MANIFEST" --disable-manifest-validation