"""nmea_serial_driver node tests without a ROS master or a serial device."""
import itertools
import unittest
from unittest import mock

import rospy
import serial
from std_msgs.msg import UInt8MultiArray

from nmea_test_utils import GGA_FIX, GSV_EMPTY, FakePublisher, nmea, utc, zda

from libnmea_navsat_driver.nodes import nmea_serial_driver

FRAME = 'gps_link'
HOST_T0 = utc(2024, 6, 17, 10, 0, 0)


def run_node(lines, rtcm=(), written=None, broken=(), **params):
    """Run the node's main() over the given device lines; return {topic: FakePublisher}.

    Before each line the next item of rtcm reaches the rtcm subscriber; written collects (port, bytes). Ports in
    broken fail to open; the bytes b'fails' fail to be written.
    """
    rtcm = list(rtcm)
    written = [] if written is None else written
    subscribers = {}
    pending = [line.encode('ascii') + b'\r\n' if isinstance(line, str) else line for line in lines]
    private = dict({'~frame_id': FRAME}, **{'~' + name: value for name, value in params.items()})
    stamps = (rospy.Time.from_sec(HOST_T0 + 0.01 * i) for i in itertools.count())
    publishers = {}

    class FakeSerial(object):
        def __init__(self, port=None, **kwargs):
            self.port = port
            if port in broken:
                raise serial.SerialException('cannot open %s' % port)

        def readline(self):
            if rtcm and 'rtcm' in subscribers:
                subscribers['rtcm'](UInt8MultiArray(data=rtcm.pop(0)))
            return pending.pop(0)

        def write(self, data):
            if data == b'fails':
                raise serial.SerialTimeoutException('Write timeout')
            written.append((self.port, data))

        def close(self):
            pass

    def publisher(name, data_class, **kwargs):
        publishers[name] = FakePublisher(name, data_class, **kwargs)
        return publishers[name]

    with mock.patch('serial.Serial', FakeSerial), mock.patch('rospy.init_node'), \
            mock.patch('rospy.search_param', return_value=None), \
            mock.patch('rospy.get_param', lambda name, default=None: private.get(name, default)), \
            mock.patch('rospy.Publisher', publisher), \
            mock.patch('rospy.Subscriber', lambda name, cls, cb, **kwargs: subscribers.update({name: cb})), \
            mock.patch('rospy.get_rostime', lambda: next(stamps)), \
            mock.patch('rospy.logwarn_throttle'), \
            mock.patch('rospy.is_shutdown', lambda: not pending):
        nmea_serial_driver.main()
    return publishers


class TestRawSentences(unittest.TestCase):

    ZDA = zda('101530.00', '27', '11', '2026')

    def test_every_line_with_its_stamp(self):
        bad_checksum = self.ZDA[:-2] + '00'
        pubs = run_node([GGA_FIX, self.ZDA, bad_checksum, b'', b'\xff\xfe'])
        raw = pubs['nmea_sentence'].published
        self.assertEqual([m.sentence for m in raw], [GGA_FIX, self.ZDA, bad_checksum])
        self.assertEqual([m.header.frame_id for m in raw], [FRAME] * 3)
        self.assertEqual([m.header.stamp for m in raw],
                         [rospy.Time.from_sec(HOST_T0 + 0.01 * i) for i in range(3)])
        # what the driver publishes from a line carries the stamp of that line
        [time_ref] = pubs['time_reference'].published
        self.assertEqual(time_ref.header.stamp, raw[1].header.stamp)
        self.assertEqual(pubs['fix'].published[0].header.stamp, raw[0].header.stamp)

    def test_opt_out(self):
        pubs = run_node([GGA_FIX, self.ZDA], publish_nmea_sentence=False)
        self.assertNotIn('nmea_sentence', pubs)
        self.assertEqual(len(pubs['time_reference'].published), 1)

    def test_gsv_without_satellites_does_not_stop_the_node(self):
        pubs = run_node([GSV_EMPTY, GGA_FIX, nmea('GPGSV,1,1,00,0'), GGA_FIX])
        self.assertEqual(len(pubs['fix'].published), 2)
        self.assertEqual(len(pubs['nmea_sentence'].published), 4)


class TestCorrections(unittest.TestCase):

    def test_written_to_the_nmea_port(self):
        written = []
        pubs = run_node([GGA_FIX, GGA_FIX], rtcm=[b'\xd3one', b'\xd3two'], written=written, port='/dev/nmea')
        self.assertEqual(written, [('/dev/nmea', b'\xd3one'), ('/dev/nmea', b'\xd3two')])
        self.assertEqual(len(pubs['fix'].published), 2)

    def test_written_to_their_own_port(self):
        written = []
        run_node([GGA_FIX], rtcm=[b'\xd3one'], written=written, port='/dev/nmea', rtcm_port='/dev/rtcm')
        self.assertEqual(written, [('/dev/rtcm', b'\xd3one')])

    def test_failures_do_not_stop_the_nmea(self):
        written = []
        pubs = run_node([GGA_FIX, GGA_FIX], rtcm=[b'fails', b'\xd3two'], written=written, port='/dev/nmea')
        self.assertEqual((len(pubs['fix'].published), written), (2, [('/dev/nmea', b'\xd3two')]))
        pubs = run_node([GGA_FIX, GGA_FIX], rtcm=[b'\xd3one'], written=written, port='/dev/nmea',
                        rtcm_port='/dev/rtcm', broken=['/dev/rtcm'])
        self.assertEqual((len(pubs['fix'].published), len(written)), (2, 1))


if __name__ == '__main__':
    unittest.main()
