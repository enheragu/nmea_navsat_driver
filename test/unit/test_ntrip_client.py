"""ntrip_client tests against a caster on localhost, without a ROS master."""
import base64
import os
import socket
import tempfile
import threading
import time
import unittest

from nmea_test_utils import GGA_EMPTY, GGA_FIX, nmea, zda

from libnmea_navsat_driver.nodes.ntrip_client import NtripClient, RtcmFramer, crc24q


def frame(payload):
    """Return the RTCM 3 frame of a payload."""
    head = b'\xd3' + len(payload).to_bytes(2, 'big') + payload
    return head + crc24q(head).to_bytes(3, 'big')


class TestFramer(unittest.TestCase):

    def test_known_frame(self):
        # message 1005 of the RTCM 10403 standard (example frame)
        known = bytes.fromhex('D300133ED7D30202980EDEEF34B4BD62AC0941986F33360B98')
        self.assertEqual(RtcmFramer().feed(known), [known])

    def test_only_whole_good_frames_in_any_split(self):
        good = [frame(b'a' * 19), frame(b'\xd3' * 200), frame(b''), frame(bytes(1023))]
        bad = bytearray(frame(b'corrupted'))
        bad[5] ^= 1
        stream = b'\r\n$CFG REST\r\n' + good[0] + bytes(bad) + good[1] + b'<html>\xd3\xff' + good[2] + good[3]
        for step in (1, 7, 64, len(stream)):
            framer = RtcmFramer()
            out = [f for i in range(0, len(stream), step) for f in framer.feed(stream[i:i + step])]
            self.assertEqual(out, good, step)


class Caster(object):
    """Answers every connection with `answer`, then sends `data` every 50 ms; keeps what it receives."""

    def __init__(self, answer=b'ICY 200 OK\r\n\r\n', data=b'', close=False):
        self.answer, self.data, self.close = answer, data, close
        self.received = []
        self._server = socket.create_server(('127.0.0.1', 0))
        self.port = self._server.getsockname()[1]
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                conn, _ = self._server.accept()
            except OSError:
                return
            self.received.append(b'')
            threading.Thread(target=self._serve, args=(conn, len(self.received) - 1), daemon=True).start()

    def _serve(self, conn, k):
        with conn:
            conn.settimeout(0.05)
            try:
                while b'\r\n\r\n' not in self.received[k]:
                    self.received[k] += conn.recv(4096)
                conn.sendall(self.answer)
                while not self.close:
                    conn.sendall(self.data)
                    try:
                        chunk = conn.recv(4096)
                        if not chunk:
                            return
                        self.received[k] += chunk
                    except socket.timeout:
                        pass
            except OSError:
                pass

    def stop(self):
        try:
            self._server.shutdown(socket.SHUT_RDWR)    # wakes accept()
        except OSError:
            pass
        self._server.close()


class FastClient(NtripClient):
    POLL_S = 0.02
    RETRY_S = 0.05
    RETRY_MAX_S = 0.4
    REJECTED_S = 60.0
    GGA_PERIOD_S = 0.3
    GGA_FRESH_S = 2.0
    NO_FIX_S = 60.0
    NO_DATA_S = 0.5


class TestClient(unittest.TestCase):

    def start(self, caster, credentials='user: me\npassword: "a:b"\n', gga=GGA_FIX, cls=FastClient):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.file = os.path.join(folder.name, 'ntrip.yaml')
        if credentials:
            self.write(credentials)
        self.rtcm, self.states = [], []
        client = cls('127.0.0.1', caster.port, 'VRS3M', self.file, self.rtcm.append, self.states.append)
        if gga:
            client.add_sentence(gga)
        thread = threading.Thread(target=client.run, daemon=True)
        thread.start()
        self.addCleanup(caster.stop)
        self.addCleanup(thread.join, 5)
        self.addCleanup(client.stop)
        return client

    def write(self, credentials):
        with open(self.file, 'w') as f:
            f.write(credentials)

    def wait(self, condition, timeout=5.0):
        end = time.monotonic() + timeout
        while not condition():
            self.assertLess(time.monotonic(), end, (self.states, len(self.rtcm)))
            time.sleep(0.01)

    def test_corrections(self):
        good = frame(b'correction')
        caster = Caster(data=b'noise' + good)
        self.start(caster)
        self.wait(lambda: len(self.rtcm) >= 10)
        self.assertEqual(set(b''.join(self.rtcm).split(good)), {b''})
        self.assertEqual(self.states, ['receiving corrections from VRS3M'])
        request, rest = caster.received[0].split(b'\r\n\r\n', 1)
        lines = request.split(b'\r\n')
        self.assertEqual(lines[0], b'GET /VRS3M HTTP/1.0')
        self.assertTrue(lines[1].startswith(b'User-Agent: NTRIP '))
        self.assertEqual(base64.b64decode(lines[2].split(b'Basic ')[1]), b'me:a:b')
        self.wait(lambda: caster.received[0].count(b'$GPGGA') >= 2)
        self.assertEqual(set(caster.received[0].split(b'\r\n\r\n', 1)[1].split(b'\r\n')), {GGA_FIX.encode(), b''})
        self.assertEqual(len(caster.received), 1)

    def test_no_connection_without_credentials_or_fix(self):
        caster = Caster(data=frame(b'x'))
        client = self.start(caster, credentials=None, gga=None)
        self.wait(lambda: self.states)
        self.assertTrue(self.states[0].startswith('off'))
        self.write('user: me\npassword: x\n')
        self.wait(lambda: self.states[-1] == 'waiting for a GNSS fix')
        for sentence in (GGA_EMPTY, zda('101530.00', '27', '11', '2026'), GGA_FIX[:-2] + '00', '', nmea('GPGGA,1')):
            client.add_sentence(sentence)
        time.sleep(0.2)
        self.assertEqual(caster.received, [])
        client.add_sentence(GGA_FIX)
        self.wait(lambda: self.rtcm)

    def test_rejection_is_not_insisted_on(self):
        caster = Caster(answer=b'HTTP/1.0 401 Unauthorized\r\n\r\n', close=True)
        self.start(caster)
        self.wait(lambda: self.states)
        time.sleep(0.5)
        self.assertEqual(len(caster.received), 1)
        self.assertIn('401', self.states[-1])
        caster.answer, caster.close, caster.data = b'ICY 200 OK\r\n', False, frame(b'x')
        self.write('user: me\npassword: right\n')       # new credentials are tried at once
        self.wait(lambda: self.rtcm)

    def test_unknown_mountpoint(self):
        caster = Caster(answer=b'SOURCETABLE 200 OK\r\n\r\n', close=True)
        self.start(caster)
        self.wait(lambda: self.states)
        self.assertIn('unknown mountpoint VRS3M', self.states[-1])

    def test_no_corrections_backs_off(self):
        caster = Caster(close=True)
        self.start(caster)
        time.sleep(2.0)
        self.assertEqual(self.rtcm, [])
        self.assertTrue(3 <= len(caster.received) <= 8, len(caster.received))    # 0.05, 0.1, 0.2, 0.4, 0.4... s

    def test_silent_caster_and_lost_fix(self):
        caster = Caster()
        self.start(caster)
        self.wait(lambda: any('no corrections' in s for s in self.states))

        class SoonWithoutFix(FastClient):
            GGA_FRESH_S = 0.2
            NO_FIX_S = 0.4
        caster = Caster(data=frame(b'x'))
        self.start(caster, cls=SoonWithoutFix)
        self.wait(lambda: self.states[-1:] == ['waiting for a GNSS fix'])
        self.assertEqual(len(caster.received), 1)

    def test_network_comes_later(self):
        caster = Caster(data=frame(b'x'))
        caster.stop()
        client = self.start(caster)
        self.wait(lambda: self.states)
        self.assertEqual(self.states, ['no connection to 127.0.0.1:%d' % caster.port])
        late = Caster(data=frame(b'x'))
        self.addCleanup(late.stop)
        client._address = ('127.0.0.1', late.port)
        self.wait(lambda: self.rtcm)


if __name__ == '__main__':
    unittest.main()
