ARG ARCH=armv7hf
ARG VERSION=12.11.0
ARG UBUNTU_VERSION=24.04
ARG REPO=docker.io/axisecp
ARG SDK=acap-native-sdk
ARG CIVETWEB_VERSION=v1.16

FROM ${REPO}/${SDK}:${VERSION}-${ARCH}-ubuntu24.04
ARG CIVETWEB_VERSION
WORKDIR /opt/build
RUN git clone --depth 1 --branch ${CIVETWEB_VERSION} https://github.com/civetweb/civetweb.git
WORKDIR /opt/build/civetweb
RUN . /opt/axis/acapsdk/environment-setup* && make lib NO_SSL=1

# Building the ACAP application
WORKDIR /opt/app
COPY ./app /opt/app/
RUN . /opt/axis/acapsdk/environment-setup* && acap-build . \
	-a 'settings/settings.json' \
	-a 'settings/events.json' \
	-a 'settings/subscriptions.json' \
	-a 'settings/mqtt.json'

