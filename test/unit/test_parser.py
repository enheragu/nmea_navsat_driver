"""Parser and checksum tests with real-looking sentences (Harxon TS100 style)."""
import datetime
import math
import unittest

from nmea_test_utils import GGA_EMPTY, GGA_FIX, RMC_EMPTY, WRONG_HOST, ZDA_EMPTY, host_clock, nmea, rmc, utc, zda

from libnmea_navsat_driver.checksum_utils import check_nmea_checksum
from libnmea_navsat_driver.parser import parse_nmea_sentence


class TestChecksum(unittest.TestCase):

    def test_valid(self):
        self.assertTrue(check_nmea_checksum(GGA_FIX))
        self.assertTrue(check_nmea_checksum(GGA_EMPTY))

    def test_invalid(self):
        self.assertFalse(check_nmea_checksum(GGA_FIX[:-2] + '00'))
        self.assertFalse(check_nmea_checksum(GGA_FIX.replace('09', '08')))

    def test_missing(self):
        self.assertFalse(check_nmea_checksum(GGA_FIX.split('*')[0]))
        self.assertFalse(check_nmea_checksum(''))


class TestGga(unittest.TestCase):

    def test_fix(self):
        gga = parse_nmea_sentence(GGA_FIX)['GGA']
        self.assertEqual(gga['fix_type'], 1)
        self.assertEqual(gga['num_satellites'], 9)
        self.assertAlmostEqual(gga['hdop'], 0.9)
        self.assertAlmostEqual(gga['latitude'], 38 + 16.2340 / 60)
        self.assertEqual(gga['latitude_direction'], 'N')
        self.assertAlmostEqual(gga['longitude'], 0 + 41.5630 / 60)
        self.assertEqual(gga['longitude_direction'], 'W')

    def test_empty(self):
        gga = parse_nmea_sentence(GGA_EMPTY)['GGA']
        self.assertEqual(gga['fix_type'], 0)
        self.assertEqual(gga['num_satellites'], 0)
        self.assertTrue(math.isnan(gga['latitude']))
        self.assertTrue(math.isnan(gga['hdop']))
        self.assertTrue(math.isnan(gga['utc_time'][0]))


class TestGgaTime(unittest.TestCase):
    """GGA has no date: time of day from the sentence, date from the host clock (nearest day)."""

    def gga_time(self, hhmmss, host_now):
        with host_clock(host_now):
            return parse_nmea_sentence(nmea('GPGGA,%s,,,,,0,,,,,,,,' % hhmmss))['GGA']['utc_time']

    def test_time_of_day_from_sentence(self):
        self.assertEqual(self.gga_time('101530.25', datetime.datetime(2026, 11, 27, 10, 15, 0, 900000)),
                         (utc(2026, 11, 27, 10, 15, 30), 250000000))

    def test_host_before_midnight(self):
        self.assertEqual(self.gga_time('000000.40', datetime.datetime(2026, 11, 27, 23, 59, 59)),
                         (utc(2026, 11, 28, 0, 0, 0), 400000000))

    def test_host_after_midnight(self):
        self.assertEqual(self.gga_time('235959.60', datetime.datetime(2026, 11, 28, 0, 0, 1)),
                         (utc(2026, 11, 27, 23, 59, 59), 600000000))


class TestRmcTime(unittest.TestCase):
    """RMC: date and time from the sentence, only the century from the host clock."""

    def rmc_time(self, sentence, host_now=WRONG_HOST):
        with host_clock(host_now):
            return parse_nmea_sentence(sentence)['RMC']['utc_time']

    def assertNaN(self, utc_time):
        self.assertTrue(math.isnan(utc_time[0]) and math.isnan(utc_time[1]), utc_time)

    def test_year_from_sentence_with_wrong_host_clock(self):
        self.assertEqual(self.rmc_time(rmc('101530.25', '271126')), (utc(2026, 11, 27, 10, 15, 30), 250000000))

    def test_without_fraction(self):
        self.assertEqual(self.rmc_time(rmc('101530', '271126')), (utc(2026, 11, 27, 10, 15, 30), 0))

    def test_midnight_rollover(self):
        self.assertEqual(self.rmc_time(rmc('235959.90', '311226')), (utc(2026, 12, 31, 23, 59, 59), 900000000))
        self.assertEqual(self.rmc_time(rmc('000000.00', '010127')), (utc(2027, 1, 1, 0, 0, 0), 0))

    def test_century(self):
        self.assertEqual(self.rmc_time(rmc('000000', '010100'), datetime.datetime(2099, 12, 31)),
                         (utc(2100, 1, 1), 0))
        self.assertEqual(self.rmc_time(rmc('235959', '311299'), datetime.datetime(2100, 1, 1)),
                         (utc(2099, 12, 31, 23, 59, 59), 0))

    def test_empty(self):
        self.assertNaN(self.rmc_time(RMC_EMPTY))
        self.assertNaN(self.rmc_time(rmc('', '271126')))
        self.assertNaN(self.rmc_time(rmc('101530.00', '')))

    def test_impossible_date_time(self):
        self.assertNaN(self.rmc_time(rmc('101530.00', '311126')))  # 31 November
        self.assertNaN(self.rmc_time(rmc('101530.00', '000000')))
        self.assertNaN(self.rmc_time(rmc('241530.00', '271126')))
        self.assertNaN(self.rmc_time(rmc('1015', '271126')))



class TestZdaTime(unittest.TestCase):
    """ZDA: date (four-digit year) and time from the sentence, nothing from the host clock."""

    def zda_time(self, sentence, host_now=WRONG_HOST):
        with host_clock(host_now):
            return parse_nmea_sentence(sentence)['ZDA']['utc_time']

    def assertNaN(self, utc_time):
        self.assertTrue(math.isnan(utc_time[0]) and math.isnan(utc_time[1]), utc_time)

    def test_valid_with_wrong_host_clock(self):
        self.assertEqual(self.zda_time(zda('101530.25', '27', '11', '2026')),
                         (utc(2026, 11, 27, 10, 15, 30), 250000000))

    def test_empty_local_zone(self):
        self.assertEqual(self.zda_time(nmea('GPZDA,101530.00,27,11,2026,,')), (utc(2026, 11, 27, 10, 15, 30), 0))

    def test_midnight_and_year_rollover(self):
        self.assertEqual(self.zda_time(zda('235959.90', '31', '12', '2026')),
                         (utc(2026, 12, 31, 23, 59, 59), 900000000))
        self.assertEqual(self.zda_time(zda('000000.00', '01', '01', '2027')), (utc(2027, 1, 1), 0))

    def test_empty(self):
        self.assertNaN(self.zda_time(ZDA_EMPTY))
        self.assertNaN(self.zda_time(zda('101530.00', '', '', '')))

    def test_impossible_date(self):
        self.assertNaN(self.zda_time(zda('101530.00', '31', '11', '2026')))
        self.assertNaN(self.zda_time(zda('101530.00', '27', '13', '2026')))



class TestShortSentences(unittest.TestCase):
    """Sentences with fewer fields than their type has are ignored, not raised."""

    def test_gsv_without_satellites(self):
        self.assertFalse(parse_nmea_sentence('$GPGSV,1,1,00*79'))
        self.assertFalse(parse_nmea_sentence(nmea('GPGSV,1,1,00,0')))  # NMEA 4.10 signal id

    def test_gsv_with_satellites(self):
        gsv = parse_nmea_sentence('$GPGSV,3,1,11,03,03,111,00,04,15,270,00,06,01,010,00,13,06,292,00*74')
        self.assertEqual(gsv['GSV']['num_satellites'], 11)

    def test_vtg_course_in_radians(self):
        """As the course of RMC: the driver takes its sine and cosine."""
        vtg = parse_nmea_sentence(nmea('GPVTG,90.0,T,,M,1.94,N,3.6,K'))['VTG']
        self.assertAlmostEqual(vtg['true_course'], 1.5708, places=4)
        self.assertAlmostEqual(vtg['speed'], 1.0, places=2)

    def test_truncated(self):
        self.assertFalse(parse_nmea_sentence(nmea('GPRMC,101530.00,A,3816.2340,N')))
        self.assertFalse(parse_nmea_sentence(nmea('GPZDA,101530.00,27')))


if __name__ == '__main__':
    unittest.main()
