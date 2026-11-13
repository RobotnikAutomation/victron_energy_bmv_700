import os
import pty

from victron_energy_bmv_700.protocol import FrameParser
from victron_energy_bmv_700.serial_port import SerialPort


def frame(fields):
    data = b''.join(b'\r\n' + k.encode() + b'\t' + v.encode() for k, v in fields.items()) + b'\r\nChecksum\t'
    return data + bytes([-sum(data) % 256])


def test_fragmented_binary_checksum_and_interleaved_hex():
    parser = FrameParser()
    expected = {'V': '12345', 'SOC': '1000'}
    raw = frame(expected)
    split = raw.index(b'\r\nSOC')
    raw = raw[:split] + b':A1234\n' + raw[split:]
    result = []
    for b in raw:
        result.extend(parser.feed(bytes([b])))
    assert result == [expected]


def test_checksum_arbitrary_bytes_and_recovery():
    for target in (10, 13, 58, 0, 255):
        raw = next(frame({'V': 'A' * i + 'B' * j}) for i in range(1, 120) for j in range(8) if frame({'V': 'A' * i + 'B' * j})[-1] == target)
        assert FrameParser().feed(raw) == [{'V': raw.split(b'\t')[1].split(b'\r')[0].decode()}]
    good = frame({'I': '-1234'})
    bad = good[:-1] + bytes([(good[-1] + 1) % 256])
    parser = FrameParser()
    assert parser.feed(bad + good) == [{'I': '-1234'}]
    assert parser.feed(b'\r\nV\t' + b'x' * 3000 + good) == [{'I': '-1234'}]


def test_serial_pty_disconnection():
    master, slave = pty.openpty()
    serial = SerialPort(os.ttyname(slave))
    try:
        assert serial.read() is None
        os.write(master, frame({'V': '12345'}))
        assert FrameParser().feed(serial.read()) == [{'V': '12345'}]
        os.close(master)
        master = None
        try:
            data = serial.read()
            assert data == b''
        except OSError:
            pass
    finally:
        serial.close()
        if master is not None:
            os.close(master)
        os.close(slave)
