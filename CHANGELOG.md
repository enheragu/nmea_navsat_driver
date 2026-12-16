# Changelog of the Husky fork

This repository is a fork of [ros-drivers/nmea_navsat_driver](https://github.com/ros-drivers/nmea_navsat_driver), based on upstream 0.6.1 plus the unreleased upstream commits up to 2022-06-19. Upstream changes up to 0.6.1 are in [CHANGELOG.rst](CHANGELOG.rst), kept as upstream wrote it; this file lists only the changes of the fork.

Note: the version is defined in the `<version>` tag of [package.xml](package.xml).

Versioning note: semantic versioning, continuing the upstream ROS 1 numbering (which ended at 0.6.1). Minor releases mark visible feature jumps; patch releases cover bugfixes and maintenance updates, including docs/help polish that does not change behavior. Renamed topics or parameters count as breaking changes. Versions prior to 1.0.0 were reconstructed from the git history, each pinned to the last commit of its version.

## Unreleased
- Feature: RTK corrections. A new node gets them from the free service of the IGN whenever there is internet, and the serial driver writes them to the receiver. It needs a user and password on the robot and does nothing without them. At start the driver connects the TS100's serial port to its GNSS module; by default the receiver only listens to its radio.
- Feature: raw satellite data and the receiver's own errors, once per second. With the raw data the RTK positions can be computed afterwards, also without internet during the outing.
- Bugfix: positions were dated 47 ms late: every sentence of a burst now carries the time of its first byte.
- Bugfix: a fix with satellite corrections (SBAS, quality 2) declared an error of 10 cm; its default is now 2 m.
- Bugfix: the velocity from VTG sentences pointed in a wrong direction (degrees used as radians).

## [1.0.0](https://github.com/enheragu/nmea_navsat_driver/tree/v1.0.0) - 2026-11-30
- Feature: GNSS time. The time reference carries the receiver's UTC date and time from ZDA (or RMC), only with a fix and a real date, so it measures the error of the host clock; it used to carry the host's own time.
- Feature: fix quality. Every GGA is also published as a GGA message (satellites, HDOP, correction age), also without fix.
- Feature: raw NMEA. Every line read is published with the same stamp as the messages made from it, so the sentences can be logged with the dataset.
- Bugfix: GGA took the time of day from the host clock, the RMC year was the host's year, impossible dates were accepted and a time without fraction made the sentence fail.
- Bugfix: GSV satellite azimuths were published as the robot heading; the heading comes again only from the course over ground (and HDT).
- Bugfix: a GSV without satellites or a sentence with out-of-range values stopped the driver, and the package did not build without catkin_virtualenv.

## [0.9.0](https://github.com/enheragu/nmea_navsat_driver/commit/c93fbba) - 2024-11-21
- Breaking: the Husky launch file publishes the fix, heading and velocity under `gnss/`.
- Feature: the heading from the course over ground is only updated while the robot moves, and the last one is kept while it stands still.

## [0.8.0](https://github.com/enheragu/nmea_navsat_driver/commit/6071daf) - 2023-01-25
- Feature: heading published from the true course, since the receiver is on a moving robot, and GSV sentences with heading accepted by the parser.

## [0.7.0](https://github.com/enheragu/nmea_navsat_driver/commit/fa00c10) - 2022-07-29
- Feature: the fix status is logged, in color and only when it changes.
- Feature: launch file with the serial port taken from an environment variable and the baud rate of the Husky receiver.
- Upstream: includes the unreleased upstream fix for a rare start-up failure when a sentence has a time but no date.
