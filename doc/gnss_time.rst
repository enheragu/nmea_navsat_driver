GNSS time (Husky fork)
======================

How ``nmea_serial_driver`` turns the receiver's NMEA sentences into
``time_reference``, and why. The topics and the launch file are described in
the README.

Which sentence carries the time
-------------------------------

* **GGA is not used.** It has the time of day but no date, so the parser has
  to take the date from the host clock. On the Husky the host clock can be
  more than two years off at boot (dead RTC battery), which is exactly what
  the GNSS time must correct. Before this fork the parser also lost the GGA
  time of day (the result of ``datetime.replace()`` was discarded), so the
  time came from the host clock as well.
* **ZDA** has the full UTC date with a four-digit year and is preferred.
* **RMC** has the date with a two-digit year. The parser keeps the two digits
  from the sentence and takes only the century from the host clock (the year
  closest to the host's year), so a host clock a few years off still gives
  the right year (before this fork the year was the host's). RMC is
  the fallback: its time is published only when no valid ZDA arrived for
  2.5 s (one missing ZDA at 1 Hz is tolerated). This is independent of
  ``~useRMC``, which still selects where the fix comes from. Until the first
  valid ZDA, RMC is used, so the first epoch may be published twice.

The TS100 sends only GGA by default; RMC, ZDA, GSA and GSV are enabled once
with ``python/ts100_enable_time_logs.py`` of test_utils.

When a time is published
------------------------

``time_reference`` gets a message for a ZDA or RMC sentence only if:

* ``~use_GNSS_time`` is false (otherwise the topic is not advertised);
* the receiver reports a fix: the last GGA had quality > 0 or the last RMC
  had status ``A``. Before its first fix a receiver may report the time of its
  own, unsynchronised clock;
* all date and time fields are present and form a real date-time (the parser
  returns NaN otherwise, e.g. for 31 November or an empty field);
* the time lies in [2020-01-01, 2100-01-01). Receivers send dates before 2020
  before they know the time or after a GPS week-number rollover. From 2100 on
  the RMC century is ambiguous, and from 2106 ``rospy.Time`` (unsigned 32-bit
  seconds) cannot hold the time: a serialization error would end the node.

Indoors the TS100 sends empty sentences (``$GPZDA,,,,,,*48``,
``$GPRMC,,V,,,,,,,,,,N*53``), so nothing is published there, and a published
time is never NaN.

What ``time_ref - header.stamp`` means
--------------------------------------

``header.stamp`` is the host time at which the serial node read the first byte
of the burst: the receiver sends all the lines of an epoch together, once per
second, and the launch file sets ``~burst_gap`` so that all of them get the
same stamp. The raw sentences on ``nmea_sentence`` and every message made from
them (NavSatFix, Gpgga, TimeReference) carry it, so they can be matched
offline. ``time_ref`` is the UTC time the sentence reports. The difference is
therefore the correction of the host clock (positive when the host is behind)
minus the reception latency.

Dating each line by itself (``~burst_gap`` 0, as before) made the fix late: on
2026-12-16 the GGA came 47 ms after the first line of its burst, and against
the LiDAR odometry the RTK positions were 65 ms late in all. The 18 ms left
are the latency of the burst itself, which chrony does not know either
(``offset``, below).

``nmea_sentence`` is published by the serial node, not by ``RosNMEADriver``,
because ``nmea_topic_driver`` feeds the driver from ``nmea_sentence`` itself.

The consumer: chrony
--------------------

husky_manager's ``gnss_time_to_chrony.py`` sends each ``time_reference`` to
chronyd through a SOCK reference clock at ``/run/chrony.ttyS0.sock``. The
path is not free: the AppArmor profile of chronyd on Ubuntu
(``/etc/apparmor.d/usr.sbin.chronyd``) only allows ``/run/chrony.tty*.sock``
outside ``/run/chrony/``; with another path ``bind()`` is denied and chronyd
exits, NTP included. The refclock options (its delay, so NTP wins whenever it
is reachable, and the offset that will hold the measured reception latency)
are explained in husky_manager's ``config/chrony/gnss_refclock.conf``.

Other changes of the fork
-------------------------

* ``fix_quality`` publishes every GGA as ``nmea_msgs/Gpgga`` (quality,
  satellites used, HDOP, age of differential corrections), which
  ``NavSatFix`` lacks. Counts the receiver sends as negative or infinite are
  0: they do not fit the unsigned fields and would end the node.
* GSV satellite azimuths are no longer published as the robot heading; the
  heading comes from the RMC course over ground (and HDT).
* Parser: sentences with fewer fields than their type (``$GPGSV,1,1,00*79``)
  raised ``IndexError`` and stopped the serial node; they are now ignored.
  RMC without fractional seconds raised ``ValueError``, and non-existent dates
  were accepted; both now give NaN.
