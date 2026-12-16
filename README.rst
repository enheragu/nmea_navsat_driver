nmea_navsat_driver
==================

ROS driver to parse NMEA strings and publish standard ROS NavSat message types. Does not require the GPSD daemon to be running.

API
---

This package has no released Code API.

The ROS API documentation and other information can be found at http://ros.org/wiki/nmea_navsat_driver

Husky fork: GNSS time, fix quality and raw NMEA
-----------------------------------------------

On the Husky the Harxon TS100 antenna (``/dev/ttyS0``, 115200 baud) sends GGA,
RMC, ZDA, GSA and GSV at 1 Hz to ``nmea_serial_driver``
(``launch/nmea_serial_driver.launch``, ``useRMC: false``,
``use_GNSS_time: false``). Out of the box the TS100 sends only GGA, which has
no date: enable RMC, ZDA (UTC date and time) and GSA, GSV (satellites) once
with ``python/ts100_enable_time_logs.py`` of
`test_utils <https://github.com/enheragu/test_utils>`_ (usage in its
``python/README.md``; the configuration is saved in the receiver).

All ``header.stamp`` values are the host time at which the first byte of the
burst of that second was read (the dataset aligns everything on host/PTP time).

Topics as remapped by the launch file:

* ``gnss/fix`` (``sensor_msgs/NavSatFix``), ``gnss/vel``, ``gnss/heading``
  (RMC course over ground): as before; GSV satellite azimuths are no longer
  published as heading.
* ``gnss/fix_quality`` (``nmea_msgs/Gpgga``): every GGA, also without fix:
  ``gps_qual``, ``num_sats``, ``hdop``, ``diff_age`` (whole seconds, 0 without
  corrections), which ``NavSatFix`` lacks.
* ``gnss/nmea_sentence`` (``nmea_msgs/Sentence``): every non-empty ASCII line
  read (whitespace stripped), also the ones the driver rejects and the raw
  satellite data (``#RANGECMPA``, ``#BESTPOSA``; ``doc/rtk.rst``), with the same
  stamp the driver gives the messages made from it. Opt out with ``~publish_nmea_sentence: false``
  (launch arg of the same name).
* ``time_reference`` (``sensor_msgs/TimeReference``, not remapped):
  ``time_ref`` = the receiver's UTC date and time from ZDA, or from RMC when
  no ZDA comes, whatever ``useRMC`` is (never from GGA, which has no date).
  Published only while the receiver reports a fix and the date-time is
  plausible; never NaN, nothing indoors. The rules and their reasons are in
  ``doc/gnss_time.rst``.

Time flow::

  TS100 --serial--> nmea_serial_driver --time_reference--> gnss_time_to_chrony.py --SOCK--> chronyd
        (UTC in ZDA/RMC)      (stamp = start of burst)        (husky_manager)          (refclock GNSS)

chrony uses this time to step a wrong boot clock when no NTP is reachable
(husky_manager ``config/chrony/gnss_refclock.conf``). What
``time_ref - header.stamp`` means, the chrony socket path and the parser fixes
of this fork are in ``doc/gnss_time.rst``. Logging the raw NMEA and
``time_reference`` with the dataset (for offline correction) is done by the
acquisition code, not here.

RTK corrections: ``ntrip_client`` gets them from the IGN and
``nmea_serial_driver`` writes them to the receiver (``gnss/rtcm``). It waits
until the robot has credentials, a fix and internet: ``doc/rtk.rst``.

Tests (plain unittest, no ROS master): ``test/unit``, run with
``catkin_make run_tests`` or ``test/unit/run_docker.sh`` (``test/README.rst``).
