"""TCP framing between the host and the robot.

Every message on the command socket is ``[uint32 length][payload]``, where the
length counts the payload bytes only. The payload is a FlatBuffer (a
``CommandBatch`` host -> robot, anything the robot sends back otherwise), without
any size prefix of its own: this header is the only length on the TCP link.

Keeping the framing in one place is what makes the receive side robust: a socket
``recv()`` can return half a packet or several packets concatenated, so the reader
buffers bytes and cuts complete frames out of the stream.
"""

import struct

# Largest payload the robot accepts. Must match MAX_PAYLOAD in
# firmware/radio/src/network/tcp.c.
MAX_PAYLOAD = 16 * 1024

_HEADER = struct.Struct("<I")


def frame(payload: bytes) -> bytes:
    """Wraps ``payload`` in the length header expected by the robot."""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload too large for the robot ({len(payload)} > {MAX_PAYLOAD} bytes)")
    return _HEADER.pack(len(payload)) + payload


def extract_frames(buffer: bytearray):
    """Pops every complete frame from ``buffer`` in place.

    :param buffer: Bytes received so far; consumed up to the last complete frame.
    :return: ``(frames, error)``. ``frames`` is a list of payloads in arrival order;
        ``error`` is a message when the stream is not decodable (in which case the
        buffer is cleared, because the framing is lost and there is no way to find
        the next boundary reliably).
    """
    frames = []
    while len(buffer) >= _HEADER.size:
        (size,) = _HEADER.unpack_from(buffer, 0)
        if size == 0 or size > MAX_PAYLOAD:
            buffer.clear()
            return frames, f"invalid TCP frame length {size} (max {MAX_PAYLOAD})"
        if len(buffer) < _HEADER.size + size:
            break  # incomplete frame, wait for more bytes
        frames.append(bytes(buffer[_HEADER.size:_HEADER.size + size]))
        del buffer[:_HEADER.size + size]
    return frames, None
