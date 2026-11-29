from .._generated import sensors_generated as sensors

__all__ = [
    "Vector3",
    "ImuData",
    "GroundData",
    "ProximityData",
    "TofData",
    "EncoderData",
    "python_value",
    "python_batch",
]


class Vector3:
    """Readable view of a ``Vector3f`` sample.

    ``x``, ``y`` and ``z`` are exposed directly, so this can be used anywhere an
    ``ImuDataT``'s vector fields were used before. ``print(robot.imu.get().gyroscope)``
    prints something like ``(0.12, -0.03, 0.00)``. Iterating, indexing and
    unpacking it yield ``(x, y, z)``, so it also works with numpy.
    """

    __slots__ = ("x", "y", "z")

    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)

    @classmethod
    def _from(cls, v):
        if isinstance(v, cls):
            return v
        if v is None:
            return cls()
        if hasattr(v, "x"):
            return cls(v.x, v.y, v.z)
        return cls(*v)

    def __iter__(self):
        return iter((self.x, self.y, self.z))

    def __len__(self):
        return 3

    def __getitem__(self, index):
        return (self.x, self.y, self.z)[index]

    def __repr__(self):
        return f"Vector3({self.x:.3f}, {self.y:.3f}, {self.z:.3f})"

    def __str__(self):
        return f"({self.x:.3f}, {self.y:.3f}, {self.z:.3f})"

    def __eq__(self, other):
        try:
            ox, oy, oz = other
        except TypeError:
            return NotImplemented
        return (self.x, self.y, self.z) == (ox, oy, oz)

    def __hash__(self):
        return hash((self.x, self.y, self.z))


class ImuData:
    """Readable view of one IMU sample (the unpacked FlatBuffers ``ImuDataT``).

    Fields are ``accelerometer`` (m/s^2), ``gyroscope`` (rad/s), ``magnetometer``
    (uT), ``temperature`` (degrees C) and ``timestamp_offset`` (ms). ``print``
    shows them on one line, ``repr`` shows them field by field.
    """

    __slots__ = ("accelerometer", "gyroscope", "magnetometer", "temperature", "timestamp_offset")

    def __init__(self, accelerometer=None, gyroscope=None, magnetometer=None, temperature=0.0,
                 timestamp_offset=0):
        self.accelerometer = Vector3._from(accelerometer)
        self.gyroscope = Vector3._from(gyroscope)
        self.magnetometer = Vector3._from(magnetometer)
        self.temperature = float(temperature)
        self.timestamp_offset = int(timestamp_offset)

    @classmethod
    def _from(cls, data):
        if isinstance(data, cls):
            return data
        return cls(
            accelerometer=data.accelerometer,
            gyroscope=data.gyroscope,
            magnetometer=data.magnetometer,
            temperature=data.temperature,
            timestamp_offset=data.timestampOffset,
        )

    def _as_tuple(self):
        return (self.accelerometer, self.gyroscope, self.magnetometer,
                self.temperature, self.timestamp_offset)

    def __iter__(self):
        return iter(self._as_tuple())

    def __getitem__(self, index):
        return self._as_tuple()[index]

    def __repr__(self):
        return (f"ImuData(accelerometer={self.accelerometer}, gyroscope={self.gyroscope}, "
                f"magnetometer={self.magnetometer}, temperature={self.temperature:.2f}, "
                f"timestamp_offset={self.timestamp_offset})")

    def __str__(self):
        return (f"acc {self.accelerometer} m/s^2 | gyro {self.gyroscope} rad/s | "
                f"mag {self.magnetometer} uT | {self.temperature:.1f} C | t={self.timestamp_offset} ms")

    def __repr__(self):
        return str(self)


class GroundData:
    """Readable view of one ground-sensor sample (the unpacked ``GroundDataT``)."""

    __slots__ = ("ambient", "delta", "timestamp_offset")

    def __init__(self, ambient=None, delta=None, timestamp_offset=0):
        self.ambient = tuple(ambient) if ambient is not None else (0,) * 5
        self.delta = tuple(delta) if delta is not None else (0,) * 5
        self.timestamp_offset = int(timestamp_offset)

    @classmethod
    def _from(cls, data):
        if isinstance(data, cls):
            return data
        return cls(
            ambient=(data.ambient.g0, data.ambient.g1, data.ambient.g2,
                     data.ambient.cliff0, data.ambient.cliff1),
            delta=(data.delta.g0, data.delta.g1, data.delta.g2,
                   data.delta.cliff0, data.delta.cliff1),
            timestamp_offset=data.timestampOffset,
        )

    def __repr__(self):
        return (f"GroundData(delta={self.delta}, ambient={self.ambient}, "
                f"timestamp_offset={self.timestamp_offset})")

    def __str__(self):
        return (f"delta g {self.delta[:3]} cliff {self.delta[3:]} | "
                f"ambient g {self.ambient[:3]} cliff {self.ambient[3:]} | t={self.timestamp_offset} ms")


class ProximityData:
    """Readable view of one proximity sample (the unpacked ``ProximityDataT``)."""

    __slots__ = ("proximity", "ambient_light", "timestamp_offset")

    def __init__(self, proximity=None, ambient_light=None, timestamp_offset=0):
        self.proximity = tuple(proximity) if proximity is not None else (0,) * 8
        self.ambient_light = tuple(ambient_light) if ambient_light is not None else (0,) * 8
        self.timestamp_offset = int(timestamp_offset)

    @classmethod
    def _from(cls, data):
        if isinstance(data, cls):
            return data
        return cls(
            proximity=tuple(getattr(data.proximity, f"a{k}") for k in range(8)),
            ambient_light=tuple(getattr(data.ambientLight, f"a{k}") for k in range(8)),
            timestamp_offset=data.timestampOffset,
        )

    def __repr__(self):
        return (f"ProximityData(proximity={self.proximity}, ambient_light={self.ambient_light}, "
                f"timestamp_offset={self.timestamp_offset})")

    def __str__(self):
        return f"reflected {self.proximity} | ambient {self.ambient_light} | t={self.timestamp_offset} ms"


class TofData:
    """Readable view of one time-of-flight sample (the unpacked ``TofDataT``)."""

    __slots__ = ("distance", "timestamp_offset")

    def __init__(self, distance=0, timestamp_offset=0):
        self.distance = int(distance)
        self.timestamp_offset = int(timestamp_offset)

    @classmethod
    def _from(cls, data):
        if isinstance(data, cls):
            return data
        return cls(distance=data.distance, timestamp_offset=data.timestampOffset)

    def __repr__(self):
        return f"TofData(distance={self.distance}, timestamp_offset={self.timestamp_offset})"

    def __str__(self):
        return f"{self.distance} mm | t={self.timestamp_offset} ms"


class EncoderData:
    """Readable view of one encoder sample (the unpacked ``EncoderDataT``).

    The robot has no wheel position feedback: these are the steps the firmware
    commanded the stepper motors to take. ``left_forward``/``left_backward`` (and
    their right counterparts) are running totals that never decrease, so compare
    consecutive samples to know how far the robot moved in between.

    - ``left`` / ``right``: signed position in steps (forward - backward)
    - ``left_total`` / ``right_total``: total steps travelled, ignoring direction
    """

    __slots__ = ("left_forward", "left_backward", "right_forward", "right_backward", "timestamp_offset")

    def __init__(self, left_forward=0, left_backward=0, right_forward=0, right_backward=0, timestamp_offset=0):
        self.left_forward = int(left_forward)
        self.left_backward = int(left_backward)
        self.right_forward = int(right_forward)
        self.right_backward = int(right_backward)
        self.timestamp_offset = int(timestamp_offset)

    @classmethod
    def _from(cls, data):
        if isinstance(data, cls):
            return data
        return cls(
            left_forward=data.leftForward,
            left_backward=data.leftBackward,
            right_forward=data.rightForward,
            right_backward=data.rightBackward,
            timestamp_offset=data.timestampOffset,
        )

    @property
    def left(self) -> int:
        """Signed position of the left wheel in steps."""
        return self.left_forward - self.left_backward

    @property
    def right(self) -> int:
        """Signed position of the right wheel in steps."""
        return self.right_forward - self.right_backward

    @property
    def left_total(self) -> int:
        """Total steps the left wheel travelled, whatever the direction."""
        return self.left_forward + self.left_backward

    @property
    def right_total(self) -> int:
        """Total steps the right wheel travelled, whatever the direction."""
        return self.right_forward + self.right_backward

    def __repr__(self):
        return (f"EncoderData(left={self.left}, right={self.right}, "
                f"left_forward={self.left_forward}, left_backward={self.left_backward}, "
                f"right_forward={self.right_forward}, right_backward={self.right_backward}, "
                f"timestamp_offset={self.timestamp_offset})")

    def __str__(self):
        return (f"left {self.left} steps (fwd {self.left_forward}, bwd {self.left_backward}) | "
                f"right {self.right} steps (fwd {self.right_forward}, bwd {self.right_backward}) | "
                f"t={self.timestamp_offset} ms")

    def __iter__(self):
        """Iterates over the four step counters, in field order (no derived positions)."""
        return iter((self.left_forward, self.left_backward, self.right_forward, self.right_backward))
        return iter((self.left_forward, self.left_backward, self.right_forward, self.right_backward))

    def __getitem__(self, index):
        return (self.left_forward, self.left_backward, self.right_forward, self.right_backward)[index]


# The unpacked generated type -> the readable wrapper used in history buffers.
_WRAPPERS = {
    sensors.ImuDataT: ImuData,
    sensors.GroundDataT: GroundData,
    sensors.ProximityDataT: ProximityData,
    sensors.TofDataT: TofData,
    sensors.EncoderDataT: EncoderData,
}


def python_value(obj):
    """Wrap one unpacked FlatBuffers sample in its readable Python equivalent.

    Values that already are readable (wrappers, floats, tuples, ...) are
    returned unchanged, so this is safe to call on any sensor sample.
    """
    wrapper = _WRAPPERS.get(type(obj))
    return wrapper._from(obj) if wrapper is not None else obj


def python_batch(batch: sensors.SensorBatch):
    """Return every sensor sample of a ``SensorBatch`` as readable Python objects.

    Each entry is a ``(timestamp_seconds, value)`` pair, where ``value`` is the
    readable equivalent of the FlatBuffers object type (see :func:`python_value`).
    """
    base_ts = batch.BaseTimestamp()
    out = {}

    if not batch.ImuIsNone():
        out["imu"] = [((base_ts + item.timestampOffset) / 1000, python_value(item))
                      for item in (sensors.ImuDataT.InitFromObj(batch.Imu(i)) for i in range(batch.ImuLength()))]
    if not batch.GroundIsNone():
        out["ground"] = [((base_ts + item.timestampOffset) / 1000, python_value(item))
                         for item in (sensors.GroundDataT.InitFromObj(batch.Ground(i))
                                      for i in range(batch.GroundLength()))]
    if not batch.ProximityIsNone():
        out["prox"] = [((base_ts + item.timestampOffset) / 1000, python_value(item))
                       for item in (sensors.ProximityDataT.InitFromObj(batch.Proximity(i))
                                    for i in range(batch.ProximityLength()))]
    if not batch.TofIsNone():
        out["tof"] = [((base_ts + item.timestampOffset) / 1000, python_value(item))
                      for item in (sensors.TofDataT.InitFromObj(batch.Tof(i)) for i in range(batch.TofLength()))]
    if not batch.EncoderIsNone():
        out["encoders"] = [((base_ts + item.timestampOffset) / 1000, python_value(item))
                           for item in (sensors.EncoderDataT.InitFromObj(batch.Encoder(i))
                                        for i in range(batch.EncoderLength()))]
    return out
