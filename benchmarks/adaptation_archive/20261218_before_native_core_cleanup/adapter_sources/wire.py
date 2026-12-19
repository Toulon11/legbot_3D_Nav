"""Local ROS 1/2 benchmark transport: JSON metadata and unmodified binary XYZ.

No ROS serialization or Python pickle crosses the boundary. The receiver accepts
only bounded packets on localhost. Network transit is separately timestamped.
"""
import json
import struct

LIMIT = 16 * 1024 * 1024


def send(sock, header, payload=b''):
    metadata = json.dumps(header, allow_nan=False, separators=(',', ':')).encode()
    if len(metadata) + len(payload) > LIMIT:
        raise ValueError('oversized benchmark packet')
    sock.sendall(struct.pack('<II', len(metadata), len(payload)) + metadata + payload)


def exact(sock, size):
    result = bytearray()
    while len(result) < size:
        chunk = sock.recv(size - len(result))
        if not chunk:
            raise EOFError('benchmark transport disconnected')
        result.extend(chunk)
    return bytes(result)


def receive(sock):
    metadata, payload = struct.unpack('<II', exact(sock, 8))
    if metadata + payload > LIMIT:
        raise ValueError('oversized benchmark packet')
    return json.loads(exact(sock, metadata)), exact(sock, payload)
