"""RosNMEADriver tests without a ROS master: time_reference from ZDA/RMC, fix_quality."""
import io
import math
import unittest

import rospy

from nmea_test_utils import (GGA_EMPTY, GGA_FIX, GSA_EMPTY, GSV_EMPTY, RMC_EMPTY, WRONG_HOST, ZDA_EMPTY,
                             host_clock, make_driver, nmea, rmc, utc, zda)

FRAME = 'gps_link'
# Host clock at reception: wrong (RTC reset), as when the robot boots without network.
HOST_T0 = utc(2024, 6, 17, 10, 0, 0)
GGA_NO_FIX = nmea('GPGGA,101530.00,3816.2340,N,00041.5630,W,0,04,9.9,95.4,M,51.2,M,,')


class DriverTestCase(unittest.TestCase):

    def setUp(self):
        self.driver, self.pubs = make_driver(time_ref_source='gps')

    def feed(self, sentence, host_t):
        """Give a sentence received at host time host_t (s) to the driver."""
        with host_clock(WRONG_HOST):
            return self.driver.add_sentence(sentence, FRAME, timestamp=rospy.Time.from_sec(host_t))

    def time_refs(self):
        return self.pubs['time_reference'].published


class TestTimeReference(DriverTestCase):

    def test_indoor_without_satellites(self):
        for i, sentence in enumerate([GGA_EMPTY, RMC_EMPTY, ZDA_EMPTY, GSA_EMPTY, GSV_EMPTY]):
            self.feed(sentence, HOST_T0 + i * 0.01)
        self.assertEqual(self.time_refs(), [])
        self.assertEqual(len(self.pubs['fix'].published), 1)

    def test_zda_with_fix(self):
        self.feed(GGA_FIX, HOST_T0)
        self.feed(zda('101530.00', '27', '11', '2026'), HOST_T0 + 0.05)
        [msg] = self.time_refs()
        self.assertEqual(msg.time_ref, rospy.Time(utc(2026, 11, 27, 10, 15, 30)))
        self.assertEqual(msg.header.stamp, rospy.Time.from_sec(HOST_T0 + 0.05))
        self.assertEqual(msg.header.frame_id, FRAME)
        self.assertEqual(msg.source, 'gps')

    def test_zda_needs_a_fix(self):
        self.feed(GGA_NO_FIX, HOST_T0)
        self.feed(zda('101530.00', '27', '11', '2026'), HOST_T0 + 0.05)
        self.assertEqual(self.time_refs(), [])
        self.feed(GGA_FIX, HOST_T0 + 1)
        self.feed(zda('101531.00', '27', '11', '2026'), HOST_T0 + 1.05)
        self.assertEqual(len(self.time_refs()), 1)
        self.feed(GGA_NO_FIX, HOST_T0 + 2)
        self.feed(zda('101532.00', '27', '11', '2026'), HOST_T0 + 2.05)
        self.assertEqual(len(self.time_refs()), 1)

    def test_rmc_without_zda(self):
        """RMC (status A) gives the time even with useRMC false; year from the sentence."""
        self.feed(GGA_FIX, HOST_T0)
        self.feed(rmc('101530.50', '271126'), HOST_T0 + 0.02)
        [msg] = self.time_refs()
        self.assertEqual(msg.time_ref, rospy.Time(utc(2026, 11, 27, 10, 15, 30), 500000000))
        self.assertEqual(msg.header.stamp, rospy.Time.from_sec(HOST_T0 + 0.02))

    def test_rmc_with_use_rmc(self):
        self.driver, self.pubs = make_driver(useRMC=True)
        self.feed(rmc('101530.50', '271126'), HOST_T0)
        [msg] = self.time_refs()
        self.assertEqual(msg.time_ref, rospy.Time(utc(2026, 11, 27, 10, 15, 30), 500000000))
        self.assertEqual(msg.source, FRAME)  # no ~time_ref_source

    def test_rmc_void(self):
        self.feed(GGA_FIX, HOST_T0)
        self.feed(rmc('101530.00', '271126', status='V'), HOST_T0 + 0.02)
        self.feed(zda('101530.00', '27', '11', '2026'), HOST_T0 + 0.05)
        self.assertEqual(self.time_refs(), [])

    def test_zda_preferred_rmc_fallback(self):
        """Each epoch GGA, RMC, ZDA; ZDA stops after epoch 4."""
        for k in range(8):
            t, hhmmss = HOST_T0 + k, '1015%02d.00' % (30 + k)
            self.feed(GGA_FIX, t)
            self.feed(rmc(hhmmss, '271126'), t + 0.01)
            if k <= 4:
                self.feed(zda(hhmmss, '27', '11', '2026'), t + 0.02)
        stamps = [round(m.header.stamp.to_sec() - HOST_T0, 2) for m in self.time_refs()]
        # epoch 0: RMC (no ZDA yet) and ZDA; 1-4: ZDA only; 5-6: within ZDA_TIMEOUT_S; 7: RMC
        self.assertEqual(stamps, [0.01, 0.02, 1.02, 2.02, 3.02, 4.02, 7.01])
        for m in self.time_refs():
            self.assertAlmostEqual(m.time_ref.to_sec() - m.header.stamp.to_sec(),
                                   utc(2026, 11, 27, 10, 15, 30) - HOST_T0, delta=0.03)

    def test_midnight_and_year_rollover(self):
        self.feed(GGA_FIX, HOST_T0)
        self.feed(zda('235959.00', '31', '12', '2026'), HOST_T0 + 0.05)
        self.feed(zda('000000.00', '01', '01', '2027'), HOST_T0 + 1.05)
        self.assertEqual([m.time_ref for m in self.time_refs()],
                         [rospy.Time(utc(2026, 12, 31, 23, 59, 59)), rospy.Time(utc(2027, 1, 1))])

    def test_implausible_date(self):
        self.feed(GGA_FIX, HOST_T0)
        self.feed(zda('101530.00', '12', '04', '2007'), HOST_T0 + 0.05)  # GPS week rollover
        self.feed(zda('235959.00', '31', '12', '2019'), HOST_T0 + 1.05)
        self.assertEqual(self.time_refs(), [])
        self.feed(zda('000000.00', '01', '01', '2100'), HOST_T0 + 2.05)
        self.feed(zda('000000.00', '01', '01', '2106'), HOST_T0 + 3.05)  # beyond rospy.Time
        self.assertEqual(self.time_refs(), [])
        self.feed(zda('000000.00', '01', '01', '2020'), HOST_T0 + 4.05)
        self.feed(zda('235959.00', '31', '12', '2099'), HOST_T0 + 5.05)
        self.assertEqual(len(self.time_refs()), 2)

    def test_invalid_checksum(self):
        self.feed(GGA_FIX, HOST_T0)
        sentence = zda('101530.00', '27', '11', '2026')
        # add_sentence returns False when it rejects a sentence (None otherwise)
        self.assertIs(self.feed(sentence[:-2] + '00', HOST_T0 + 0.05), False)
        self.assertIs(self.feed(sentence.replace('2026', '2027'), HOST_T0 + 0.06), False)
        self.assertEqual(self.time_refs(), [])

    def test_host_clock_stepped(self):
        """A host clock step (e.g. chrony correcting it) neither stops ZDA nor blocks the RMC fallback."""
        self.feed(GGA_FIX, HOST_T0)
        self.feed(zda('101530.00', '27', '11', '2026'), HOST_T0 + 0.05)
        stepped = utc(2026, 11, 27, 10, 15, 31)
        self.feed(GGA_FIX, stepped)
        self.feed(zda('101531.00', '27', '11', '2026'), stepped + 0.05)
        self.feed(GGA_FIX, HOST_T0 + 2)  # stepped back, and ZDA gone
        self.feed(rmc('101532.00', '271126'), HOST_T0 + 2.01)
        self.assertEqual([m.header.stamp for m in self.time_refs()],
                         [rospy.Time.from_sec(t) for t in (HOST_T0 + 0.05, stepped + 0.05, HOST_T0 + 2.01)])

    def test_use_gnss_time(self):
        self.driver, self.pubs = make_driver(use_GNSS_time=True)
        self.assertNotIn('time_reference', self.pubs)
        self.feed(GGA_FIX, HOST_T0)
        self.feed(rmc('101530.00', '271126'), HOST_T0 + 0.02)
        self.feed(zda('101530.00', '27', '11', '2026'), HOST_T0 + 0.05)

    def test_gga_alone_gives_no_time(self):
        """GGA has no date (parser takes it from the host clock): never a time reference."""
        self.feed(GGA_FIX, HOST_T0)
        self.feed(GGA_FIX, HOST_T0 + 1)
        self.assertEqual(self.time_refs(), [])



class TestFixQuality(DriverTestCase):

    def fix_quality(self):
        return self.pubs['fix_quality'].published

    def test_fix(self):
        self.feed(GGA_FIX, HOST_T0)
        [msg] = self.fix_quality()
        self.assertEqual(msg.header.stamp, rospy.Time.from_sec(HOST_T0))
        self.assertEqual(msg.header.frame_id, FRAME)
        self.assertEqual(msg.message_id, 'GPGGA')
        self.assertAlmostEqual(msg.utc_seconds, 10 * 3600 + 15 * 60 + 30)
        self.assertEqual((msg.gps_qual, msg.num_sats), (1, 9))
        self.assertAlmostEqual(msg.hdop, 0.9)
        self.assertAlmostEqual(msg.lat, 38 + 16.2340 / 60)
        self.assertEqual((msg.lat_dir, msg.lon_dir), ('N', 'W'))
        self.assertAlmostEqual(msg.alt, 95.4)
        self.assertAlmostEqual(msg.undulation, 51.2)
        self.assertEqual((msg.altitude_units, msg.undulation_units), ('M', 'M'))
        self.assertEqual((msg.diff_age, msg.station_id), (0, ''))
        self.assertEqual(len(self.pubs['fix'].published), 1)

    def test_differential(self):
        self.feed(nmea('GPGGA,101530.00,3816.2340,N,00041.5630,W,4,14,0.6,95.4,M,51.2,M,1.6,0012'), HOST_T0)
        [msg] = self.fix_quality()
        self.assertEqual((msg.gps_qual, msg.num_sats, msg.diff_age, msg.station_id), (4, 14, 2, '0012'))

    def test_indoor_without_satellites(self):
        self.feed(GGA_EMPTY, HOST_T0)
        [msg] = self.fix_quality()
        self.assertEqual((msg.gps_qual, msg.num_sats, msg.diff_age), (0, 0, 0))
        self.assertTrue(math.isnan(msg.hdop) and math.isnan(msg.lat) and math.isnan(msg.utc_seconds))
        msg.serialize(io.BytesIO())  # NaN and empty fields are valid message contents

    def test_satellite_corrections_are_not_centimetres(self):
        self.feed(nmea('GPGGA,101530.00,3816.2340,N,00041.5630,W,2,14,1.0,95.4,M,51.2,M,,'), HOST_T0)
        [fix] = self.pubs['fix'].published
        self.assertAlmostEqual(math.sqrt(fix.position_covariance[0]), 2.0)

    def test_errors_given_by_the_receiver(self):
        gga = nmea('GPGGA,101530.00,3816.2340,N,00041.5630,W,4,14,0.6,95.4,M,51.2,M,1.0,0012')
        self.feed(gga, HOST_T0)
        self.feed(nmea('GPGST,101530.00,1.2,0.02,0.01,30.0,0.012,0.015,0.031'), HOST_T0)
        self.feed(gga, HOST_T0)
        self.feed(nmea('GPGST,,,,,,,,'), HOST_T0)
        self.feed(gga, HOST_T0)
        errors = [[math.sqrt(fix.position_covariance[i]) for i in (0, 4, 8)] for fix in self.pubs['fix'].published]
        default = [0.6 * 0.02, 0.6 * 0.02, 4 * 0.6 * 0.02]
        for got, expected in zip(errors, [default, [0.015, 0.012, 0.031], default]):  # east, north, up
            self.assertEqual([round(e, 4) for e in got], [round(e, 4) for e in expected])

    def test_counts_that_are_not_counts(self):
        """Garbage from the receiver must not make the message unserializable (uint32 fields)."""
        self.feed(nmea('GPGGA,101530.00,3816.2340,N,00041.5630,W,1,-1,0.9,95.4,M,51.2,M,inf,'), HOST_T0)
        [msg] = self.fix_quality()
        self.assertEqual((msg.num_sats, msg.diff_age), (0, 0))
        msg.serialize(io.BytesIO())

    def test_not_in_rmc_mode(self):
        self.driver, self.pubs = make_driver(useRMC=True)
        self.feed(GGA_FIX, HOST_T0)
        self.assertEqual(self.fix_quality(), [])



class TestHeading(DriverTestCase):

    GSV = ['$GPGSV,3,1,11,03,03,111,00,04,15,270,00,06,01,010,00,13,06,292,00*74',
           nmea('GPGSV,3,2,11,14,25,170,00,16,57,208,39,18,67,296,40,19,40,246,00'),
           nmea('GPGSV,3,3,11,22,42,067,42,24,14,311,43,27,05,244,00')]

    def test_satellite_azimuth_is_not_heading(self):
        """GSV azimuths are those of satellites, not of the robot: only the RMC course is a heading."""
        self.feed(GGA_FIX, HOST_T0)
        self.feed(nmea('GPRMC,101530.00,A,3816.2340,N,00041.5630,W,1.50,90.0,271126,,,A'), HOST_T0 + 0.01)
        for i, sentence in enumerate(self.GSV):
            self.feed(sentence, HOST_T0 + 0.03 + i * 0.01)
        self.assertEqual(len(self.pubs['heading'].published), 1)


if __name__ == '__main__':
    unittest.main()
