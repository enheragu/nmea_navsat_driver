# Image for the plain-unittest suite in this folder: ROS Noetic plus the
# driver's run-time dependencies that ros:noetic-perception lacks.
# Built once (needs network); the tests themselves run with --network none:
#   docker build -t nmea-navsat-driver-test test/unit
FROM ros:noetic-perception
RUN apt-get update \
 && apt-get install -y --no-install-recommends ros-noetic-nmea-msgs python3-serial \
 && rm -rf /var/lib/apt/lists/*
