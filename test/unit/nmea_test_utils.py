"""Helpers for the plain-unittest suite (no ROS master, no rostest): sentences,
host clock and a RosNMEADriver with faked parameters and publishers.

Importing this module puts this checkout's src/ first on sys.path, so the
tests exercise the working copy even where nmea_navsat_driver is installed.
"""
import calendar
import contextlib
import datetime
import os
import sys
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src'))


def nmea(body):
    """Return the sentence '$<body>*<checksum>' for a body such as 'GPZDA,...'."""
    checksum = 0
    for c in body:
        checksum ^= ord(c)
    return '$%s*%02X' % (body, checksum)


# Outdoors with a fix, and what the TS100 sends indoors without satellites.
GGA_FIX = nmea('GPGGA,101530.00,3816.2340,N,00041.5630,W,1,09,0.9,95.4,M,51.2,M,,')
GGA_EMPTY = '$GPGGA,,,,,,0,,,,,,,,,*4A'
RMC_EMPTY = '$GPRMC,,V,,,,,,,,,,N*53'
ZDA_EMPTY = '$GPZDA,,,,,,*48'
GSA_EMPTY = '$GPGSA,A,1,,,,,,,,,,,,,,,*1E'
GSV_EMPTY = '$GPGSV,1,1,00*79'

# The Husky's clock when the RTC battery is dead (systemd build date).
WRONG_HOST = datetime.datetime(2024, 6, 17, 10, 0, 0)


def rmc(hhmmss, ddmmyy, status='A'):
    return nmea('GPRMC,%s,%s,3816.2340,N,00041.5630,W,0.02,,%s,,,A' % (hhmmss, status, ddmmyy))


def zda(hhmmss, dd, mm, yyyy):
    return nmea('GPZDA,%s,%s,%s,%s,00,00' % (hhmmss, dd, mm, yyyy))


def utc(*args):
    """UNIX seconds of a UTC date-time given as (year, month, day[, hour, minute, second])."""
    return calendar.timegm(datetime.datetime(*args).timetuple())


@contextlib.contextmanager
def host_clock(now):
    """Make the parser see `now` (a naive UTC datetime) as the host clock."""
    class HostDatetime(datetime.datetime):
        @classmethod
        def utcnow(cls):
            return now

    class HostDate(datetime.date):
        @classmethod
        def today(cls):
            return now.date()

    with mock.patch('datetime.datetime', HostDatetime), mock.patch('datetime.date', HostDate):
        yield


class FakePublisher(object):
    """Stands in for rospy.Publisher: keeps what is published."""

    def __init__(self, name, data_class, **kwargs):
        self.name = name
        self.data_class = data_class
        self.published = []

    def publish(self, msg):
        self.published.append(msg)


def make_driver(**params):
    """Return (RosNMEADriver, {topic: FakePublisher}) with private parameters `params`, no master."""
    from libnmea_navsat_driver.driver import RosNMEADriver
    private = {'~' + name: value for name, value in params.items()}
    publishers = {}

    def publisher(name, data_class, **kwargs):
        publishers[name] = FakePublisher(name, data_class, **kwargs)
        return publishers[name]

    with mock.patch('rospy.get_param', lambda name, default=None: private.get(name, default)), \
            mock.patch('rospy.Publisher', publisher):
        return RosNMEADriver(), publishers
