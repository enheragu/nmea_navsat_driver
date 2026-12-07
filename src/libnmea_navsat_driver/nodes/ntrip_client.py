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

"""Defines the main method for the ntrip_client executable: RTK corrections for the receiver."""

import base64
import os
import socket
import threading
import time

from nmea_msgs.msg import Sentence
import rospy
from std_msgs.msg import String, UInt8MultiArray
import yaml

from libnmea_navsat_driver.checksum_utils import check_nmea_checksum


def _crc24q_table():
    table = []
    for i in range(256):
        crc = i << 16
        for _ in range(8):
            crc = (crc << 1) ^ (0x1864CFB if crc & 0x800000 else 0)
        table.append(crc & 0xFFFFFF)
    return table


_CRC24Q = _crc24q_table()


def crc24q(data):
    """Return the CRC-24Q of data; 0 for a whole RTCM 3 frame, its CRC included."""
    crc = 0
    for byte in data:
        crc = ((crc << 8) & 0xFFFFFF) ^ _CRC24Q[(crc >> 16) ^ byte]
    return crc


class RtcmFramer(object):
    """Cuts a byte stream into RTCM 3 frames and drops everything else.

    The receiver takes its configuration commands on the same serial port, so nothing but whole frames with
    a good CRC may reach it.
    """

    def __init__(self):
        self._buffer = b''

    def feed(self, data):
        """Add data and return the list of frames completed by it."""
        frames = []
        buf = self._buffer + data
        while True:
            start = buf.find(b'\xd3')
            buf = buf[start:] if start >= 0 else b''
            if len(buf) < 3:
                break
            size = ((buf[1] & 0x03) << 8 | buf[2]) + 6
            if buf[1] & 0xFC:  # reserved bits, always 0 in a frame
                buf = buf[1:]
            elif len(buf) < size:
                break
            elif crc24q(buf[:size]) == 0:
                frames.append(buf[:size])
                buf = buf[size:]
            else:
                buf = buf[1:]
        self._buffer = buf
        return frames


class Rejected(Exception):
    """The caster answered, but not with corrections (user, password or mountpoint)."""


class NtripClient(object):
    """One NTRIP 1 connection to a caster, kept up while there are credentials, a fix and a network.

    Considerate with the caster: a single connection, only with a fresh fix, and long pauses after a rejection or when
    connections bring no corrections.
    """

    POLL_S = 5.0              # nothing to do yet (no credentials, no fix)
    RETRY_S = 15.0            # no network; first pause after a lost connection
    RETRY_MAX_S = 300.0       # the pause doubles up to this while connections bring nothing
    REJECTED_S = 600.0        # same credentials rejected by the caster
    GGA_PERIOD_S = 10.0       # position reports to the caster
    GGA_FRESH_S = 5.0         # age up to which a GGA counts as the current position
    NO_FIX_S = 60.0           # close the connection after this long without a fix
    NO_DATA_S = 30.0          # reconnect after this long without a valid frame

    def __init__(self, host, port, mountpoint, credentials_file, on_rtcm, on_state):
        """on_rtcm(bytes) gets whole RTCM frames; on_state(str) every change of state."""
        self._address = (host, port)
        self._mountpoint = mountpoint
        self._credentials_file = os.path.expanduser(credentials_file)
        self._on_rtcm = on_rtcm
        self._on_state = on_state
        self._state = None
        self._gga = None                  # (sentence, monotonic time), replaced as a whole by the subscriber thread
        self._rejected = (None, 0.0)      # (credentials, monotonic time until which they are not tried again)
        self._retry = self.RETRY_S
        self._stop = threading.Event()

    def add_sentence(self, sentence):
        """Keep the last GGA with a fix; the other sentences are not for the caster."""
        fields = sentence.split(',')
        if fields[0][3:] == 'GGA' and len(fields) > 6 and fields[6] not in ('', '0') and check_nmea_checksum(sentence):
            self._gga = (sentence, time.monotonic())

    def stop(self):
        self._stop.set()

    def run(self):
        """Work until stop()."""
        while not self._stop.is_set():
            self._stop.wait(self._attempt())

    def _set_state(self, state):
        if state != self._state:
            self._state = state
            self._on_state(state)

    def _fix_age(self):
        gga = self._gga
        return time.monotonic() - gga[1] if gga else float('inf')

    def _credentials(self):
        """Return 'user:password' from the credentials file, or None."""
        try:
            with open(self._credentials_file) as f:
                data = yaml.safe_load(f)
            return '%s:%s' % (data['user'], data['password'])
        except (OSError, yaml.YAMLError, KeyError, TypeError):
            return None

    def _attempt(self):
        """Connect if it makes sense and stay while corrections come; return the pause before the next attempt."""
        credentials = self._credentials()
        if credentials is None:
            self._set_state('off: no user and password in %s' % self._credentials_file)
            return self.POLL_S
        if credentials == self._rejected[0] and time.monotonic() < self._rejected[1]:
            return self.POLL_S
        if self._fix_age() > self.GGA_FRESH_S:
            self._set_state('waiting for a GNSS fix')
            return self.POLL_S
        try:
            sock = socket.create_connection(self._address, timeout=10.0)
        except OSError:
            self._set_state('no connection to %s:%d' % self._address)
            return self.RETRY_S
        try:
            with sock:
                self._stream(sock, credentials)
            return self.POLL_S
        except Rejected as e:
            self._rejected = (credentials, time.monotonic() + self.REJECTED_S)
            self._set_state('rejected by the caster: %s' % e)
            return self.POLL_S
        except OSError as e:
            self._set_state('connection lost: %s' % e)
            pause, self._retry = self._retry, min(2 * self._retry, self.RETRY_MAX_S)
            return pause

    def _stream(self, sock, credentials):
        """Request the mountpoint and pass its frames on until stop() or the fix is lost."""
        sock.sendall(('GET /%s HTTP/1.0\r\nUser-Agent: NTRIP nmea_navsat_driver\r\nAuthorization: Basic %s\r\n\r\n' % (
            self._mountpoint, base64.b64encode(credentials.encode('utf-8')).decode('ascii'))).encode('ascii'))
        answer = b''
        while b'\r\n' not in answer:
            chunk = sock.recv(4096)
            if not chunk or len(answer) > 4096:
                raise OSError('no valid answer')
            answer += chunk
        status, data = answer.split(b'\r\n', 1)
        if status.startswith(b'SOURCETABLE'):
            raise Rejected('unknown mountpoint %s' % self._mountpoint)
        if status.split(b' ')[0] not in (b'ICY', b'HTTP/1.0', b'HTTP/1.1') or status.split(b' ')[1:2] != [b'200']:
            raise Rejected(status[:80].decode('ascii', 'replace'))

        framer = RtcmFramer()
        sock.settimeout(1.0)
        last_frame = time.monotonic()
        next_gga = 0.0
        while not self._stop.is_set():
            frames = framer.feed(data)
            now = time.monotonic()
            if frames:
                last_frame = now
                self._retry = self.RETRY_S
                self._set_state('receiving corrections from %s' % self._mountpoint)
                self._on_rtcm(b''.join(frames))
            elif now - last_frame > self.NO_DATA_S:
                raise OSError('no corrections for %.0f s' % self.NO_DATA_S)
            if self._fix_age() > self.NO_FIX_S:
                return
            if now >= next_gga and self._fix_age() <= self.GGA_FRESH_S:
                sock.sendall((self._gga[0] + '\r\n').encode('ascii'))
                next_gga = now + self.GGA_PERIOD_S
            try:
                data = sock.recv(4096)
                if not data:
                    raise OSError('closed by the caster')
            except socket.timeout:
                data = b''


def main():
    """Create and run the ntrip_client ROS node.

    Gets RTK corrections from an NTRIP caster and publishes them for nmea_serial_driver, which writes them to the
    receiver. Without credentials, fix or network it waits, and logs only the changes of state.

    :ROS Parameters:
        - ~host (str), ~port (int), ~mountpoint (str)
            Caster and stream. (default: the network solution of the IGN's SPTR, VRS with RTCM 3.2 MSM)
        - ~credentials_file (str)
            YAML file with `user` and `password`. Not parameters, so that they do not end up in the parameter
            server, launch files or the metadata of a recording. (default ~/.config/husky/ntrip.yaml)

    :ROS Subscribers:
        - nmea_sentence (nmea_msgs.msg.Sentence)
            Sentences of the receiver; the GGA with a fix are sent to the caster every 10 s.

    :ROS Publishers:
        - rtcm (std_msgs.msg.UInt8MultiArray)
            Whole RTCM 3 frames with a good CRC.
        - ntrip_status (std_msgs.msg.String)
            State of the connection, latched, at every change.
    """
    rospy.init_node('ntrip_client')
    rtcm_pub = rospy.Publisher('rtcm', UInt8MultiArray, queue_size=10)
    status_pub = rospy.Publisher('ntrip_status', String, queue_size=1, latch=True)

    def on_state(state):
        rospy.loginfo('NTRIP: %s', state)
        status_pub.publish(String(data=state))

    client = NtripClient(
        rospy.get_param('~host', 'ergnss-tr.ign.es'), rospy.get_param('~port', 2101),
        rospy.get_param('~mountpoint', 'VRS3M'),
        rospy.get_param('~credentials_file', '~/.config/husky/ntrip.yaml'),
        lambda frames: rtcm_pub.publish(UInt8MultiArray(data=frames)), on_state)
    rospy.Subscriber('nmea_sentence', Sentence, lambda msg: client.add_sentence(msg.sentence), queue_size=10)
    rospy.on_shutdown(client.stop)
    client.run()
