# Host-side parser/emitter smoke test for ESP3D serial mux framing.
# Run with: python test_serial_mux.py

import struct

SOF = bytes((0xE5, 0x3D))
MAX_PAYLOAD = 1536


def frame(message_class, payload=b''):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError('payload too large')
    return SOF + bytes((1, message_class, 0)) + struct.pack('<H', len(payload)) + payload


def parse(stream):
    frames = []
    pos = 0
    while True:
        start = stream.find(SOF, pos)
        if start < 0:
            break
        if start + 7 > len(stream):
            break
        version, message_class, flags = stream[start + 2:start + 5]
        length = struct.unpack('<H', stream[start + 5:start + 7])[0]
        end = start + 7 + length
        if end > len(stream):
            break
        if version != 1 or flags != 0 or message_class not in (0x01, 0x02, 0x10) or length > MAX_PAYLOAD:
            pos = start + 2
            continue
        frames.append((message_class, stream[start + 7:end]))
        pos = end
    return frames


wire_cmd = frame(0x01, b'PING:0\n')
wire_file = frame(0x10, b'SR\x00\x00')
assert parse(wire_cmd) == [(0x01, b'PING:0\n')]
assert parse(wire_file) == [(0x10, b'SR\x00\x00')]
assert parse(b'noise' + wire_cmd + b'bad' + wire_file) == [(0x01, b'PING:0\n'), (0x10, b'SR\x00\x00')]
assert len(frame(0x10, b'X' * 1024)) == 1031

try:
    frame(0x10, b'X' * (MAX_PAYLOAD + 1))
except ValueError:
    pass
else:
    raise AssertionError('oversized payload accepted')

print('serial mux smoke tests passed')
