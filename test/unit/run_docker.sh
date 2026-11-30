#!/usr/bin/env bash
# Run the plain-unittest suite of this folder in a network-isolated ROS Noetic
# container (no ROS master or rostest needed; the driver's parameters and
# publishers are faked by the tests).
#
#   docker build -t nmea-navsat-driver-test test/unit   # once, needs network
#   test/unit/run_docker.sh [unittest targets, e.g. test_parser.TestZda]
#
# Without Docker, on a machine with ROS Noetic and nmea_msgs:
#   cd test/unit && python3 -m unittest -v
# Env: IMAGE (default nmea-navsat-driver-test).
set -eu
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
IMAGE=${IMAGE:-nmea-navsat-driver-test}

exec docker run --rm --network none -v "$REPO:/pkg:ro" -e PYTHONDONTWRITEBYTECODE=1 "$IMAGE" \
    bash -c 'source /opt/ros/noetic/setup.bash && cd /pkg/test/unit && python3 -m unittest -v "$@"' \
    run_docker "$@"
