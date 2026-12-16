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

"""Defines the main method for the nmea_serial_driver executable."""

import serial
import sys

from nmea_msgs.msg import Sentence
import rospy
from std_msgs.msg import UInt8MultiArray

from libnmea_navsat_driver.driver import RosNMEADriver


class BurstReader(object):
    """Reads lines from the receiver and dates them by the start of their burst.

    The receiver sends all the lines of an epoch together, some time after it. A long line at the front (raw
    satellite data) or one sentence more would change the delay of the rest, and with it the time chrony gets;
    the first byte of the burst always comes with the same delay.
    """

    def __init__(self, port, gap):
        """gap (s): silence that separates two bursts; 0 dates each line by its own first byte."""
        self.port = port
        self.gap = gap
        self.start = self.end = None

    def readline(self):
        """Return (line without surrounding whitespace, rospy.Time)."""
        first = self.port.read(1)
        now = rospy.get_rostime()
        if not first:  # timeout: nothing to date
            return b'', now
        line = first + self.port.readline()
        # A burst of 1 s or more, or the host clock set back, starts another one: the stamps never freeze
        if self.end is None or not 0 <= (now - self.end).to_sec() < self.gap or (now - self.start).to_sec() >= 1:
            self.start = now
        self.end = rospy.get_rostime()
        return line.strip(), self.start


def send_startup_commands(port):
    """Write ~startup_commands to the receiver, e.g. what makes it take corrections on this port."""
    for command in rospy.get_param('~startup_commands', []):
        try:
            port.write(command.encode('ascii') + b'\r\n')
        except serial.SerialException as e:
            rospy.logerr("Startup command not written to the receiver, the NMEA goes on: {0}".format(e))
            return
        rospy.sleep(0.2)  # the first command may change who reads the next ones


def rtcm_writer(port):
    """Return the callback that writes corrections to a serial port; a failed write never stops the NMEA."""
    def write(msg):
        try:
            port.write(bytes(msg.data))
        except serial.SerialException as e:
            rospy.logwarn_throttle(60, "RTK corrections not written to the receiver: {0}".format(e))
    return write


def subscribe_rtcm(nmea_port, nmea_baud):
    """Write the corrections of the rtcm topic to ~rtcm_port, or to the NMEA port if it is not set."""
    port = nmea_port
    name = rospy.get_param('~rtcm_port', '')
    if name:
        try:
            port = serial.Serial(port=name, baudrate=rospy.get_param('~rtcm_baud', nmea_baud), write_timeout=1)
        except serial.SerialException as e:
            rospy.logerr("No RTK corrections, the NMEA goes on: {0}".format(e))
            return
    rospy.Subscriber('rtcm', UInt8MultiArray, rtcm_writer(port), queue_size=10)


def main():
    """Create and run the nmea_serial_driver ROS node.

    Creates a ROS NMEA Driver and feeds it NMEA sentence strings from a serial device.

    :ROS Parameters:
        - ~port (str)
            Path of the serial device to open.
        - ~baud (int)
            Baud rate to configure the serial device.
        - ~publish_nmea_sentence (bool)
            Publish every line read from the device on nmea_sentence, e.g. to log the raw NMEA and the raw
            satellite data (lines starting with '#', which the driver does not read). (default True)
        - ~startup_commands (list of str)
            Lines written to the receiver when the node starts. (default: none)
        - ~burst_gap (float)
            Silence in s between the bursts of the receiver: the lines of a burst are all dated by its first
            byte. For receivers with one burst per second or less. (default 0: each line by its own first byte)
        - ~rtcm_port (str), ~rtcm_baud (int)
            Serial device for the corrections, if the receiver takes them on another port than the one it
            sends the NMEA on. (default: the same device, ~baud)

    :ROS Subscribers:
        - rtcm (std_msgs.msg.UInt8MultiArray)
            RTK corrections (RTCM frames, e.g. from ntrip_client), written to the receiver as they come.

    :ROS Publishers:
        - nmea_sentence (nmea_msgs.msg.Sentence)
            Each non-empty line read from the device, without surrounding whitespace, also those the
            driver rejects (bad checksum, unknown type); lines that are not ASCII are only logged.
            The header's stamp is the one the driver gives the messages it publishes from that line
            (see ~burst_gap).
    """
    rospy.init_node('nmea_serial_driver')

    serial_port = rospy.get_param('~port', '/dev/ttyUSB0')
    serial_baud = rospy.get_param('~baud', 4800)
    frame_id = RosNMEADriver.get_frame_id()
    sentence_pub = None
    if rospy.get_param('~publish_nmea_sentence', True):
        # A queue for the burst of sentences the receiver sends each epoch
        sentence_pub = rospy.Publisher('nmea_sentence', Sentence, queue_size=10)

    try:
        GPS = serial.Serial(port=serial_port, baudrate=serial_baud, timeout=2, write_timeout=1)
        send_startup_commands(GPS)
        subscribe_rtcm(GPS, serial_baud)

        try:
            driver = RosNMEADriver()
            reader = BurstReader(GPS, rospy.get_param('~burst_gap', 0.0))
            while not rospy.is_shutdown():
                data, stamp = reader.readline()
                try:
                    nmea_str = data.decode('ascii')
                    if sentence_pub and nmea_str:
                        sentence = Sentence()
                        sentence.header.stamp = stamp
                        sentence.header.frame_id = frame_id
                        sentence.sentence = nmea_str
                        sentence_pub.publish(sentence)
                    if not nmea_str.startswith('#'):
                        driver.add_sentence(nmea_str, frame_id, timestamp=stamp)
                except UnicodeError as e:
                    rospy.logwarn("Skipped reading a line from the serial device because it could not be "
                                  "decoded as an ASCII string. The bytes were {0}".format(data))
                except ValueError as e:
                    rospy.logwarn(
                        "Value error, likely due to missing fields in the NMEA message. "
                        "Error was: %s. Please report this issue at "
                        "github.com/ros-drivers/nmea_navsat_driver, including a bag file with the NMEA "
                        "sentences that caused it." %
                        e)

        except (rospy.ROSInterruptException, serial.serialutil.SerialException):
            GPS.close()  # Close GPS serial port
    except serial.SerialException as ex:
        rospy.logfatal(
            "Could not open serial port: I/O error({0}): {1}".format(ex.errno, ex.strerror))
