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
# Modified for this project: workspace = folder of this script
# (derived from tk3lab-run, tk3lab r-1.3).

SCRIPT=${0##*/} # remove the longest prefix ending with / from $0

usage() {
    echo ""
    echo "Usage: ${SCRIPT} [options]"
    echo ""
    echo "Run a tk3lab Docker container."
    echo ""
    echo "The container image is selected as:"
    echo "  art/tk3lab:<gazebo>-<version>"
    echo ""
    echo "Defaults:"
    echo "  gazebo: ionic"
    echo "  version: ${TK3LAB_VERSION:-0.2}"
    echo "  user: current user"
    echo ""
    echo "Options:"
    echo ""
    echo "  Selection:"
    echo "    -g, --gazebo <ionic|classic>"
    echo "        Select Gazebo simulator release."
    echo ""
    echo "    -v, --version <version>"
    echo "        Select image version."
    echo ""
    echo "  Runtime:"
    echo "    -u, --user <user>"
    echo "        User inside the container."
    echo ""
    echo "    -p, --password"
    echo "        Enable VNC password prompt."
    echo ""
    echo "  General:"
    echo "    -l, --list"
    echo "        List available tk3lab images."
    echo ""
    echo "    -h, --help"
    echo "        Show this help message."
    echo ""
    echo "Examples:"
    echo "  ${SCRIPT}"
    echo "      Run default container."
    echo ""
    echo "  ${SCRIPT} -g classic"
    echo "      Run Gazebo Classic."
    echo ""
    echo "  ${SCRIPT} -v 1.2"
    echo "      Run a specific version."
    echo ""
    echo "  ${SCRIPT} -l"
    echo "      List available images."
    echo ""
    exit 1
}

list_images() {
    echo ""
    echo "Available tk3lab images:"
    echo ""

    IMAGES=$(docker image ls --format "{{.Repository}} {{.Tag}}" \
        | awk '$1 == "art/tk3lab" {print $2}')

    if [ -z "$IMAGES" ]; then
        echo "  (none found)"
        echo ""
        echo "Hint: load an image first using:"
        echo "  sh load_image.sh <image.tar.gz>"
        echo ""
        return
    fi

    echo "$IMAGES" | sort | sed 's/^/  /'
    echo ""
}

# Parse command line arguments
while [ $# -gt 0 ]; do
    case $1 in
        # Selection arguments
        -g|--gazebo)
            [ $# -lt 2 ] && usage
            GZSIM=$2
            case ${GZSIM} in
                ionic|classic)
                    shift 2
                    ;;
                *)
                    echo "Invalid target Gazebo simulator release: ${GZSIM}"
                    usage
                    ;;
            esac
            ;;
        -v|--version)
            [ $# -lt 2 ] && usage
            VERSION=$2
            shift 2
            ;;
        # Runtime arguments
        -u|--user)
            [ $# -lt 2 ] && usage
            DOCKER_USER=$2
            shift 2
            ;;
        -p|--password)
            ASK_PASSWORD="yes"
            shift
            ;;
        # General arguments
        -h|--help)
            usage
            ;;
        -l|--list)
            list_images
            exit 0
            ;;
        *)
            echo "Invalid option: $1"
            usage
            ;;
    esac
done

# defaults
DOCKER_USER=${DOCKER_USER:-$(id -un)}
ASK_PASSWORD=${ASK_PASSWORD:-no}
GZSIM=${GZSIM:-ionic}
VERSION=${VERSION:-"0.2"}

IMAGE_BASE="art/tk3lab"
IMAGE_NAME="${IMAGE_BASE}:${GZSIM}-${VERSION}"

if ! docker image inspect "${IMAGE_NAME}" >/dev/null 2>&1; then
    echo "Error: image not found: ${IMAGE_NAME}"
    echo ""
    list_images
    exit 1
fi

# workspace = absolute folder of this script (the clone of this repository)
TK3WS_DIR="$(cd "$(dirname "$0")" && pwd -P)"

echo "Shared workspace: ${TK3WS_DIR}"
mkdir -p "${TK3WS_DIR}"

echo "Running image: ${IMAGE_NAME}"

docker run \
    --rm \
    --shm-size=1024m \
    -p 6080:80 \
    --security-opt seccomp=unconfined \
    -it \
    -h telekyb3 \
    -e USER="${DOCKER_USER}" \
    -e HOST_UID=$(id -u) \
    -e HOST_GID=$(id -g) \
    -e ASK_PASSWORD="${ASK_PASSWORD}" \
    --mount type=bind,src="${TK3WS_DIR}",dst=/shared-workspace \
    --name tk3lab \
    "${IMAGE_NAME}"
