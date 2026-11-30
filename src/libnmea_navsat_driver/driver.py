# Software License Agreement (BSD License)
#
# Copyright (c) 2013, Eric Perko
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the names of the authors nor the names of their
#    affiliated organizations may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Provides a driver for NMEA GNSS devices."""

import calendar
import math

import rospy

from sensor_msgs.msg import NavSatFix, NavSatStatus, TimeReference
from geometry_msgs.msg import TwistStamped, QuaternionStamped
from nmea_msgs.msg import Gpgga
from tf.transformations import quaternion_from_euler

from libnmea_navsat_driver.checksum_utils import check_nmea_checksum
import libnmea_navsat_driver.parser

# GNSS UTC times outside [MIN, MAX) are not published on time_reference: receivers send dates
# before 2020 before they know the time or after a GPS week number rollover, and from 2100 on
# the RMC century is ambiguous and rospy.Time (uint32 seconds) overflows in 2106.
MIN_GNSS_UTC = calendar.timegm((2020, 1, 1, 0, 0, 0))
MAX_GNSS_UTC = calendar.timegm((2100, 1, 1, 0, 0, 0))
# RMC time is published only if no valid ZDA was received for this long (host time, s):
# ZDA is preferred, RMC is the fallback. 2.5 s tolerates one missing ZDA at 1 Hz.
ZDA_TIMEOUT_S = 2.5


def to_uint(value):
    """Return value rounded to an unsigned integer, or 0 if it is NaN, infinite or negative."""
    return int(round(value)) if math.isfinite(value) and value >= 0 else 0


class RosNMEADriver(object):
    """ROS driver for NMEA GNSS devices."""

    def __init__(self):
        """Initialize the ROS NMEA driver.

        :ROS Publishers:
            - NavSatFix publisher on the 'fix' channel.
            - TwistStamped publisher on the 'vel' channel.
            - QuaternionStamped publisher on the 'heading' channel.
            - nmea_msgs/Gpgga publisher on the 'fix_quality' channel (GGA mode, i.e. ~useRMC false):
              every GGA as received, for the fix quality, satellites used, HDOP and age of
              differential corrections that NavSatFix lacks; see publish_fix_quality.
            - TimeReference publisher on the 'time_reference' channel (unless ~use_GNSS_time):
              the receiver's UTC time from ZDA or RMC (whether or not ~useRMC), stamped with the
              time the sentence was received; see publish_time_reference.

        :ROS Parameters:
            - ~time_ref_source (str)
                The name of the source in published TimeReference messages. (default None)
            - ~useRMC (bool)
                If true, use RMC NMEA messages. If false, use GGA and VTG messages. (default False)
            - ~epe_quality0 (float)
                Value to use for default EPE quality for fix type 0. (default 1000000)
            - ~epe_quality1 (float)
                Value to use for default EPE quality for fix type 1. (default 4.0)
            - ~epe_quality2 (float)
                Value to use for default EPE quality for fix type 2. (default (0.1)
            - ~epe_quality4 (float)
                Value to use for default EPE quality for fix type 4. (default 0.02)
            - ~epe_quality5 (float)
                Value to use for default EPE quality for fix type 5. (default 4.0)
            - ~epe_quality9 (float)
                Value to use for default EPE quality for fix type 9. (default 3.0)
        """
        self.fix_pub = rospy.Publisher('fix', NavSatFix, queue_size=1)
        self.vel_pub = rospy.Publisher('vel', TwistStamped, queue_size=1)
        self.heading_pub = rospy.Publisher(
            'heading', QuaternionStamped, queue_size=1)
        self.fix_quality_pub = rospy.Publisher('fix_quality', Gpgga, queue_size=1)
        self.use_GNSS_time = rospy.get_param('~use_GNSS_time', False)
        if not self.use_GNSS_time:
            self.time_ref_pub = rospy.Publisher(
                'time_reference', TimeReference, queue_size=1)

        self.time_ref_source = rospy.get_param('~time_ref_source', None)
        self.use_RMC = rospy.get_param('~useRMC', False)
        # Fix reported by the last GGA (quality > 0) or RMC (status A); gates VTG and the GNSS time
        self.valid_fix = False
        self.last_zda_stamp = None

        # epe = estimated position error
        self.default_epe_quality0 = rospy.get_param('~epe_quality0', 1000000)
        self.default_epe_quality1 = rospy.get_param('~epe_quality1', 4.0)
        self.default_epe_quality2 = rospy.get_param('~epe_quality2', 0.1)
        self.default_epe_quality4 = rospy.get_param('~epe_quality4', 0.02)
        self.default_epe_quality5 = rospy.get_param('~epe_quality5', 4.0)
        self.default_epe_quality9 = rospy.get_param('~epe_quality9', 3.0)
        self.using_receiver_epe = False

        self.lon_std_dev = float("nan")
        self.lat_std_dev = float("nan")
        self.alt_std_dev = float("nan")

        """Format for this dictionary is the fix type from a GGA message as the key, with
        each entry containing a tuple consisting of a default estimated
        position error, a NavSatStatus value, and a NavSatFix covariance value."""
        self.gps_qualities = {
            # Unknown
            -1: [
                self.default_epe_quality0,
                NavSatStatus.STATUS_NO_FIX,
                NavSatFix.COVARIANCE_TYPE_UNKNOWN
            ],
            # Invalid
            0: [
                self.default_epe_quality0,
                NavSatStatus.STATUS_NO_FIX,
                NavSatFix.COVARIANCE_TYPE_UNKNOWN
            ],
            # SPS
            1: [
                self.default_epe_quality1,
                NavSatStatus.STATUS_FIX,
                NavSatFix.COVARIANCE_TYPE_APPROXIMATED
            ],
            # DGPS
            2: [
                self.default_epe_quality2,
                NavSatStatus.STATUS_SBAS_FIX,
                NavSatFix.COVARIANCE_TYPE_APPROXIMATED
            ],
            # RTK Fix
            4: [
                self.default_epe_quality4,
                NavSatStatus.STATUS_GBAS_FIX,
                NavSatFix.COVARIANCE_TYPE_APPROXIMATED
            ],
            # RTK Float
            5: [
                self.default_epe_quality5,
                NavSatStatus.STATUS_GBAS_FIX,
                NavSatFix.COVARIANCE_TYPE_APPROXIMATED
            ],
            # WAAS
            9: [
                self.default_epe_quality9,
                NavSatStatus.STATUS_GBAS_FIX,
                NavSatFix.COVARIANCE_TYPE_APPROXIMATED
            ]
        }
        
        self.prev_type = None
        self.prev_heading = None
        self.prev_course = None

    def add_sentence(self, nmea_string, frame_id, timestamp=None):
        """Public method to provide a new NMEA sentence to the driver.

        Args:
            nmea_string (str): NMEA sentence in string form.
            frame_id (str): TF frame ID of the GPS receiver.
            timestamp(rospy.Time, optional): Time the sentence was received.
                If timestamp is not specified, the current time is used.

        Returns:
            bool: True if the NMEA string is successfully processed, False if there is an error.
        """
        if not check_nmea_checksum(nmea_string):
            rospy.logwarn("Received a sentence with an invalid checksum. " +
                          "Sentence was: %s" % repr(nmea_string))
            return False

        parsed_sentence = libnmea_navsat_driver.parser.parse_nmea_sentence(
            nmea_string)
        if not parsed_sentence:
            rospy.logdebug(
                "Failed to parse NMEA sentence. Sentence was: %s" %
                nmea_string)
            return False

        if timestamp:
            current_time = timestamp
        else:
            current_time = rospy.get_rostime()
        current_fix = NavSatFix()
        current_fix.header.stamp = current_time
        current_fix.header.frame_id = frame_id

        if not self.use_RMC and 'GGA' in parsed_sentence:
            current_fix.position_covariance_type = \
                NavSatFix.COVARIANCE_TYPE_APPROXIMATED

            data = parsed_sentence['GGA']

            if self.use_GNSS_time:
                if math.isnan(data['utc_time'][0]):
                    rospy.logwarn("Time in the NMEA sentence is NOT valid")
                    return False
                current_fix.header.stamp = rospy.Time(data['utc_time'][0], data['utc_time'][1])

            fix_type = data['fix_type']
            if not (fix_type in self.gps_qualities):
                fix_type = -1

            fix_type_tostr = {-1: "Unknown", 0: "Invalid", 1: "SPS", 2: "DGPS", 4: "RTK Fix", 5: "RTK Float", 9: "WAAS"}
            # Print colors red, yellow, green and cyan
            fix_type_color  = {-1: '1;31', 0: '1;31', 1: '1;33', 2: '1;33', 4: '1;32', 5: '1;32', 9: '1;36'}
            if self.prev_type is None or self.prev_type != fix_type_tostr[fix_type]:
                print('\033[' + fix_type_color[fix_type] + 'm' + "[nmea_navsat_driver::RosNMEADriver] - [add_sentence] Fix type is now: " + fix_type_tostr[fix_type] + '\033[0m')
                self.prev_type = fix_type_tostr[fix_type]

            gps_qual = self.gps_qualities[fix_type]
            default_epe = gps_qual[0]
            current_fix.status.status = gps_qual[1]
            current_fix.position_covariance_type = gps_qual[2]

            self.valid_fix = (fix_type > 0)

            current_fix.status.service = NavSatStatus.SERVICE_GPS

            latitude = data['latitude']
            if data['latitude_direction'] == 'S':
                latitude = -latitude
            current_fix.latitude = latitude

            longitude = data['longitude']
            if data['longitude_direction'] == 'W':
                longitude = -longitude
            current_fix.longitude = longitude

            # Altitude is above ellipsoid, so adjust for mean-sea-level
            altitude = data['altitude'] + data['mean_sea_level']
            current_fix.altitude = altitude

            # use default epe std_dev unless we've received a GST sentence with
            # epes
            if not self.using_receiver_epe or math.isnan(self.lon_std_dev):
                self.lon_std_dev = default_epe
            if not self.using_receiver_epe or math.isnan(self.lat_std_dev):
                self.lat_std_dev = default_epe
            if not self.using_receiver_epe or math.isnan(self.alt_std_dev):
                self.alt_std_dev = default_epe * 2

            hdop = data['hdop']
            current_fix.position_covariance[0] = (hdop * self.lon_std_dev) ** 2
            current_fix.position_covariance[4] = (hdop * self.lat_std_dev) ** 2
            current_fix.position_covariance[8] = (
                2 * hdop * self.alt_std_dev) ** 2  # FIXME

            self.fix_pub.publish(current_fix)
            self.publish_fix_quality(data, nmea_string.strip()[1:6], current_fix.header)

        elif not self.use_RMC and 'VTG' in parsed_sentence:
            data = parsed_sentence['VTG']

            # Only report VTG data when you've received a valid GGA fix as
            # well.
            if self.valid_fix:
                current_vel = TwistStamped()
                current_vel.header.stamp = current_time
                current_vel.header.frame_id = frame_id
                current_vel.twist.linear.x = data['speed'] * math.sin(data['true_course'])
                current_vel.twist.linear.y = data['speed'] * math.cos(data['true_course'])
                self.vel_pub.publish(current_vel)

        elif 'RMC' in parsed_sentence:
            data = parsed_sentence['RMC']
            self.valid_fix = data['fix_valid']

            if self.use_GNSS_time:
                if math.isnan(data['utc_time'][0]):
                    rospy.logwarn("Time in the NMEA sentence is NOT valid")
                    return False
                current_fix.header.stamp = rospy.Time(data['utc_time'][0], data['utc_time'][1])

            # Only publish a fix from RMC if the use_RMC flag is set.
            if self.use_RMC:
                if data['fix_valid']:
                    current_fix.status.status = NavSatStatus.STATUS_FIX
                else:
                    current_fix.status.status = NavSatStatus.STATUS_NO_FIX

                current_fix.status.service = NavSatStatus.SERVICE_GPS

                latitude = data['latitude']
                if data['latitude_direction'] == 'S':
                    latitude = -latitude
                current_fix.latitude = latitude

                longitude = data['longitude']
                if data['longitude_direction'] == 'W':
                    longitude = -longitude
                current_fix.longitude = longitude

                current_fix.altitude = float('NaN')
                current_fix.position_covariance_type = \
                    NavSatFix.COVARIANCE_TYPE_UNKNOWN

                self.fix_pub.publish(current_fix)

            self.publish_time_reference(data['utc_time'], 'RMC', current_time, frame_id)

            # Publish velocity from RMC regardless, since GGA doesn't provide
            # it.
            if data['fix_valid']:
                current_vel = TwistStamped()
                current_vel.header.stamp = current_time
                current_vel.header.frame_id = frame_id
                current_vel.twist.linear.x = data['speed'] * \
                    math.sin(data['true_course'])
                current_vel.twist.linear.y = data['speed'] * \
                    math.cos(data['true_course'])
                self.vel_pub.publish(current_vel)

                # Publish true course as heading as its a ground
                # only published when robot is moving. If not moving and theres
                # previous heading, publish that instead
                if data['speed'] > 0.05:
                    current_heading = QuaternionStamped()
                    current_heading.header.stamp = current_time
                    current_heading.header.frame_id = frame_id
                    q = quaternion_from_euler(0, 0, data['true_course'])
                    current_heading.quaternion.x = q[0]
                    current_heading.quaternion.y = q[1]
                    current_heading.quaternion.z = q[2]
                    current_heading.quaternion.w = q[3]

                    self.prev_course = data['true_course']
                    self.prev_heading = current_heading

                if self.prev_heading is not None:
                    self.heading_pub.publish(self.prev_heading)
                    #print("Heading from true course is " + str(self.prev_course) + " rad; and " + str(math.degrees(self.prev_course)) +  " deg.")
                    #print("Speed is " + str(data['speed']))

        elif 'ZDA' in parsed_sentence:
            data = parsed_sentence['ZDA']
            self.publish_time_reference(data['utc_time'], 'ZDA', current_time, frame_id)
        elif 'GST' in parsed_sentence:
            data = parsed_sentence['GST']

            # Use receiver-provided error estimate if available
            self.using_receiver_epe = True
            self.lon_std_dev = data['lon_std_dev']
            self.lat_std_dev = data['lat_std_dev']
            self.alt_std_dev = data['alt_std_dev']
        elif 'HDT' in parsed_sentence:
            data = parsed_sentence['HDT']
            if data['heading']:
                current_heading = QuaternionStamped()
                current_heading.header.stamp = current_time
                current_heading.header.frame_id = frame_id
                q = quaternion_from_euler(0, 0, math.radians(data['heading']))
                current_heading.quaternion.x = q[0]
                current_heading.quaternion.y = q[1]
                current_heading.quaternion.z = q[2]
                current_heading.quaternion.w = q[3]
                self.heading_pub.publish(current_heading)
        else:
            return False

    def publish_fix_quality(self, data, message_id, header):
        """Publish a parsed GGA sentence as nmea_msgs/Gpgga on fix_quality.

        Fields keep their NMEA meaning: gps_qual is the GGA quality (0 invalid, 1 GPS, 2 DGPS,
        4 RTK fixed, 5 RTK float, ...), num_sats the satellites used, lat/lon unsigned degrees with
        lat_dir/lon_dir, alt above mean sea level and undulation the geoid separation. Empty fields
        are NaN (floats), 0 (integers) or '' (strings); diff_age is rounded to whole seconds and 0
        without differential corrections. Integer fields that are not a count (negative, inf) are
        0 too: they would not fit the uint32 fields.

        Args:
            data (dict): GGA fields from the parser.
            message_id (str): Talker and sentence type, e.g. 'GPGGA'.
            header (std_msgs.msg.Header): Header of the NavSatFix published for the same sentence.
        """
        msg = Gpgga()
        msg.header.stamp = header.stamp
        msg.header.frame_id = header.frame_id
        msg.message_id = message_id
        msg.utc_seconds = data['utc_time'][0] % 86400 + data['utc_time'][1] * 1e-9
        msg.lat = data['latitude']
        msg.lon = data['longitude']
        msg.lat_dir = data['latitude_direction']
        msg.lon_dir = data['longitude_direction']
        msg.gps_qual = to_uint(data['fix_type'])
        msg.num_sats = to_uint(data['num_satellites'])
        msg.hdop = data['hdop']
        msg.alt = data['altitude']
        msg.altitude_units = data['altitude_units']
        msg.undulation = data['mean_sea_level']
        msg.undulation_units = data['mean_sea_level_units']
        msg.diff_age = to_uint(data['diff_age'])
        msg.station_id = data['station_id']
        self.fix_quality_pub.publish(msg)

    def publish_time_reference(self, utc_time, sentence_type, stamp, frame_id):
        """Publish the receiver's UTC time from a ZDA or RMC sentence on time_reference if valid.

        time_ref is the GNSS UTC time the sentence reports and header.stamp the host time it was
        received, so time_ref - header.stamp is the correction of the host clock (positive if it is
        behind) minus the reception latency.
        GGA is not used: it has no date (the parser takes it from the host clock).

        The time is published only if all of these hold:
            - ~use_GNSS_time is false (otherwise time_reference is not advertised);
            - the receiver reports a fix (last GGA quality > 0 or RMC status A): before its first
              fix a receiver may send the time of its own, unsynchronised clock;
            - all date and time fields are present and form a real date-time (the parser returns
              NaN otherwise) within [MIN_GNSS_UTC, MAX_GNSS_UTC);
            - for RMC, no valid ZDA was received in the last ZDA_TIMEOUT_S: ZDA, whose year has
              four digits, is preferred and RMC is the fallback. Until the first valid ZDA, RMC
              is used, so the first epoch may be published twice (same time_ref).

        Args:
            utc_time (tuple): (unix seconds, nanoseconds) from the parser, NaN if not valid.
            sentence_type (str): 'ZDA' or 'RMC'.
            stamp (rospy.Time): Time the sentence was received.
            frame_id (str): TF frame ID of the GPS receiver.
        """
        if self.use_GNSS_time or not self.valid_fix:
            return
        if math.isnan(utc_time[0]) or not MIN_GNSS_UTC <= utc_time[0] < MAX_GNSS_UTC:
            return
        if sentence_type == 'ZDA':
            self.last_zda_stamp = stamp
        # abs(): the host clock may be stepped meanwhile (by chrony, from this very time)
        elif self.last_zda_stamp is not None and abs((stamp - self.last_zda_stamp).to_sec()) < ZDA_TIMEOUT_S:
            return

        time_ref = TimeReference()
        time_ref.header.stamp = stamp
        time_ref.header.frame_id = frame_id
        time_ref.time_ref = rospy.Time(utc_time[0], utc_time[1])
        time_ref.source = self.time_ref_source if self.time_ref_source else frame_id
        self.time_ref_pub.publish(time_ref)

    @staticmethod
    def get_frame_id():
        """Get the TF frame_id.

        Queries rosparam for the ~frame_id param. If a tf_prefix param is set,
        the frame_id is prefixed with the prefix.

        Returns:
            str: The fully-qualified TF frame ID.
        """
        frame_id = rospy.get_param('~frame_id', 'gps')
        # Add the TF prefix
        prefix = ""
        prefix_param = rospy.search_param('tf_prefix')
        if prefix_param:
            prefix = rospy.get_param(prefix_param)
            return "%s/%s" % (prefix, frame_id)
        else:
            return frame_id

