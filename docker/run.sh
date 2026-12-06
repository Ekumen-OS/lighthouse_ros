#!/bin/bash

# Copyright 2026 Ekumen, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Bring up a docker container for development.
# Use `--build` to build the image before starting the container.

set -o errexit
cd "$(dirname "$(readlink -f "$0")")"

[[ ! -z "${WITHIN_DEV}" ]] && echo "Already in the development environment!" && exit 1
HELP="Usage: $(basename "$0") [-b|--build] [--ros-distro <distro>] [-- <command>]"

set +o errexit
VALID_ARGS=$(OPTERR=1 getopt -o bh --long build,help,ros-distro: -- "$@")
RET_CODE=$?
set -o errexit

if [[ $RET_CODE -eq 1 ]]; then
    echo $HELP
    exit 1;
fi
if [[ $RET_CODE -ne 0 ]]; then
    >&2 echo "Unexpected getopt error"
    exit 1;
fi

BUILD=false
ROS_DISTRO=jazzy
DOCKER_CMD=()

eval set -- "$VALID_ARGS"
while [[ "$1" != "" ]]; do
    case "$1" in
    -b | --build)
        BUILD=true
        shift
        ;;
    -h | --help)
        echo $HELP
        exit 0
        ;;
    --ros-distro)
        ROS_DISTRO=$2
        shift 2
        ;;
    --) # start of positional arguments
        shift
        # Capture remaining arguments as the command to execute
        DOCKER_CMD=("$@")
        break
        ;;
    *)
        >&2 echo "Unrecognized positional argument: $1"
        echo $HELP
        exit 1
        ;;
    esac
done

if [[ ! "$ROS_DISTRO" =~ ^[a-z][a-z0-9_]*$ ]]; then
    >&2 echo "Invalid ROS distribution: $ROS_DISTRO"
    exit 1
fi
export ROS_DISTRO

# Note: The `--build` flag was added to docker compose run after
# https://github.com/docker/compose/releases/tag/v2.13.0.
# We have this for convenience and compatibility with previous versions.
# Otherwise, we could just forward the script arguments to the run verb.
[[ "$BUILD" = true ]] && docker compose build lighthouse_ros-dev

USERID=$(id -u) GROUPID=$(id -g) docker compose run --rm lighthouse_ros-dev "${DOCKER_CMD[@]}"
exit $?
