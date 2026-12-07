RTK corrections (Husky fork)
============================

With corrections the receiver gives centimetres instead of metres::

  IGN caster --internet--> ntrip_client --gnss/rtcm--> nmea_serial_driver --serial--> TS100
             <--GGA every 10 s--       <--gnss/nmea_sentence--           <--NMEA--

``launch/nmea_serial_driver.launch`` starts both nodes (``ntrip:=false``
leaves the client out).

**Not tried on the robot yet**: whether the TS100 takes the corrections on the
port that sends the NMEA. Its data sheet lists a second RS-232 port for them;
if that one is needed, set ``rtcm_port``.

Service and account
-------------------

The corrections are those of the SPTR, the real-time positioning service of
the Spanish IGN (``ergnss-tr.ign.es:2101``): free, with an account from
http://ergnss.ign.es/gnuserportal/. Positions come out in ETRS89. The default
mountpoint is ``VRS3M`` (network solution, RTCM 3.2 MSM); if the receiver does
not take MSM messages, ``ntrip_mountpoint:=VRS3`` sends RTCM 3.1 (GPS and
GLONASS).

The account goes in a file of the robot, never in a repository, a launch file
or a ROS parameter (the parameters of a session can end up in its metadata)::

  mkdir -p ~/.config/husky                          # as administrator
  (umask 077; nano ~/.config/husky/ntrip.yaml)

  user: "..."
  password: "..."

The launch file gives its whole path (``ntrip_credentials``), because
``sensors.service`` runs as root. The client reads the file again at each
attempt: no restart is needed after writing or changing it.

NTRIP sends the password unencrypted: use one that is not used elsewhere.

The IGN may suspend accounts for abusive use, so the client keeps a single
connection, only while there is a fix; it waits 10 min before trying rejected
credentials again and up to 5 min when connections bring no corrections. The
corrections belong to the networks that produce them: do not publish
``gnss/rtcm`` with a dataset without citing them.

State
-----

``gnss/ntrip_status`` (``std_msgs/String``, latched) and the log show each
change: ``off`` (no credentials), ``waiting for a GNSS fix``, ``no connection``
(no internet), ``rejected by the caster``, ``connection lost``, ``receiving
corrections``. Whether the receiver uses them is in ``gnss/fix_quality``:
``gps_qual`` 4 is RTK fixed (centimetres), 5 RTK float (decimetres), and
``diff_age`` is the age of the corrections.

Only whole RTCM 3 frames with a good CRC are written to the receiver, because
its serial port also takes configuration commands.
