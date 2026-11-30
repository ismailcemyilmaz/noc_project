#!/bin/sh

# Copyright (c) 2026 IRISA (CNRS/INRIA).
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in the
#    documentation and/or other materials provided with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
# Author: Gianluca Corsini
#
# Modified for this project: skip loading if the image is already present
# (derived from tk3lab-load, tk3lab r-1.3).

SCRIPT=${0##*/}

usage() {
    echo ""
    echo "Usage: ${SCRIPT} <image.tar[.gz|.xz]>"
    echo ""
    echo "Load a tk3lab Docker image from a tar archive."
    echo ""
    echo "The archive may be compressed (gzip, xz, etc.)."
    echo ""
    echo "If a checksum file (.sha256) is present in the same directory,"
    echo "it will be verified before loading."
    echo ""
    echo "Arguments:"
    echo "  <image>"
    echo "      Path to image archive file."
    echo ""
    echo "Options:"
    echo "  -h, --help"
    echo "      Show this help message."
    echo ""
    echo "Examples:"
    echo "  ${SCRIPT} tk3lab-ionic-1.2.tar"
    echo ""
    echo "  ${SCRIPT} tk3lab-ionic-1.2.tar.gz"
    echo ""
    echo "  ${SCRIPT} ./amd64/tk3lab-ionic-1.2.tar.gz"
    echo ""
    exit 1
}

# Parse arguments
while [ $# -gt 0 ]; do
    case $1 in
        -h|--help)
            usage
            ;;
        -*|--*)
            echo "Invalid option $1"
            usage
            ;;
        *)
            break
            ;;
    esac
done

# Check positional argument
if [ $# -lt 1 ]; then
    echo "Error: missing IMAGE argument"
    usage
fi

# normalize path: avoids issues when running from different dirs
IMAGE_FILE="$(realpath "$1")"

# Check file exists
if [ ! -f "${IMAGE_FILE}" ]; then
    echo "Error: file not found: ${IMAGE_FILE}"
    exit 1
fi

# Skip if already loaded: tk3lab-<gazebo>-<version>.tar[.gz|.xz] -> art/tk3lab:<gazebo>-<version>
EXPECTED_TAG=$(basename "${IMAGE_FILE}" | sed -n 's/^tk3lab-\(.*\)\.tar\(\..*\)\{0,1\}$/\1/p')
if [ -n "${EXPECTED_TAG}" ] && \
   docker image inspect "art/tk3lab:${EXPECTED_TAG}" >/dev/null 2>&1; then
    echo "Image art/tk3lab:${EXPECTED_TAG} is already loaded (skipping)."
    echo ""
    echo "Run with:"
    echo "  sh run_container.sh"
    exit 0
fi

IMAGE_DIR="$(dirname "${IMAGE_FILE}")"
IMAGE_NAME_FILE="$(basename "${IMAGE_FILE}")"

CHECKSUM_FILE="${IMAGE_NAME_FILE}.sha256"

if [ -f "${IMAGE_DIR}/${CHECKSUM_FILE}" ]; then
    echo "Verifying checksum..."
    (
        cd "${IMAGE_DIR}" || exit 1
        sha256sum -c "${CHECKSUM_FILE}"
    )
    echo "Checksum OK"
else
    echo "No checksum file found (skipping)"
fi

echo ""
echo "Loading image from: ${IMAGE_FILE}"

# docker image load prints on success "Loaded image: <imagename>"
LOAD_OUTPUT=$(docker image load < "${IMAGE_FILE}")
echo "${LOAD_OUTPUT}"

# Extract image name
IMAGE_NAME=$(echo "${LOAD_OUTPUT}" | sed -n 's/^Loaded image: //p')

# Extract image metadata: run image and get output of tk3lab-info command
OUTPUT=$(docker run --rm --entrypoint "" "${IMAGE_NAME}" \
            sh -c tk3lab-info 2>/dev/null || true)
# xargs removes leading spaces, example: " 0.1" → "0.1"
VERSION=$(echo "$OUTPUT" | grep "Version:" | cut -d':' -f2 | xargs)
ARCH=$(echo "$OUTPUT" | grep "Architecture:" | cut -d':' -f2 | xargs)
GAZEBO=$(echo "$OUTPUT" | grep "Gazebo release:" | cut -d':' -f2 | xargs)

if [ -z "$VERSION" ] || [ -z "$ARCH" ] || [ -z "$GAZEBO" ]; then
    echo "Error: failed to parse metadata from loaded image ${IMAGE_NAME}"
    exit 1
else
    echo ""
    echo "Image loaded: ${IMAGE_NAME}"
    echo "VERSION=${VERSION}"
    echo "ARCH=${ARCH}"
    echo "GAZEBO=${GAZEBO}"
    echo ""
    echo "Run with:"
    echo "  sh run_container.sh -g ${GAZEBO} -v ${VERSION}"
fi

echo ""
echo "Done."