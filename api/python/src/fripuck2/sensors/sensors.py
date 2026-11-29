from .._generated import sensors_generated as sensors
from .._generated import commands_generated as commands
from typing import Tuple, List
import wave
import numpy as np

from .base import SensorHistory
from .wrappers import TofData

import numpy
import time

class TofHisory(SensorHistory[float]):
    def __init__(self, size=100):
        super().__init__(size=size)

    def _parse(self, base_timestamp, batch: sensors.SensorBatch):
        if not batch.TofIsNone(): 
            for i in range(batch.TofLength()):
                item = TofData._from(sensors.TofDataT.InitFromObj(batch.Tof(i)))
                seconds = (base_timestamp + item.timestamp_offset)/1000
                self._add(item.distance, seconds)

FULL_SCALE = 3500.0   # delta (counts) that should map to 1.0; your data saturates near 3800
DEADBAND = 40.0       # ignore noise and cross-talk below this many counts
GAMMA = 0.5           # <1 expands the weak far-range signal (sqrt ~ 1/distance)

FALL_RATE = 0.05          # baseline follows the signal down (per sample)
RISE_RATE = 0.002         # baseline creeps up when the signal is near rest (tau ~5 s at 100 Hz)
RISE_RATE_GATED = 0.0002  # creep up when an object is near (tau ~50 s)
GATE = 150.0              # delta above which an object is considered "near"

class ProxHisory(SensorHistory[List[float]]):
    def __init__(self, size=100):
        super().__init__(size=size)
        self._baseline = None  # per-sensor resting value of (ambient - reflected)

    def _update_baseline(self, raw):
        if self._baseline is None:
            self._baseline = raw.copy()  # assume nothing is near at start; it corrects itself otherwise
            return
        err = raw - self._baseline
        rate = np.where(err < 0, FALL_RATE,
                        np.where(err < GATE, RISE_RATE, RISE_RATE_GATED))
        self._baseline += rate * err

    def _parse(self, base_timestamp, batch: sensors.SensorBatch):
        if batch.ProximityIsNone():
            return

        for i in range(batch.ProximityLength()):
            item = batch.Proximity(i)
            proximities = sensors.Uint16Array8()
            ambients = sensors.Uint16Array8()
            item.Proximity(proximities)
            item.AmbientLight(ambients)

            prox = np.array([getattr(proximities, f"A{k}")() for k in range(8)], dtype=np.float32)
            amb = np.array([getattr(ambients, f"A{k}")() for k in range(8)], dtype=np.float32)

            raw = amb - prox  # grows as an object gets closer
            self._update_baseline(raw)

            delta = raw - self._baseline
            x = np.clip((delta - DEADBAND) / (FULL_SCALE - DEADBAND), 0.0, 1.0)
            out = x ** GAMMA

            self._add(out.tolist(),
                      (base_timestamp + item.TimestampOffset()) / 1000)

class ImuHistory(SensorHistory[sensors.ImuDataT]):
    def __init__(self, size=100):
        super().__init__(size=size)

    def _parse(self, base_timestamp, batch: sensors.SensorBatch):
        if not batch.ImuIsNone(): 
            for i in range(batch.ImuLength()):
                item = sensors.ImuDataT.InitFromObj(batch.Imu(i))
                self._add(item, (base_timestamp + item.timestampOffset)/1000)

class GroundHistory(SensorHistory[sensors.GroundDataT]):
    def __init__(self, size=100):
        super().__init__(size=size)
    
    def _parse(self, base_timestamp, batch: sensors.SensorBatch):
        if not batch.GroundIsNone(): 
            for i in range(batch.GroundLength()):
                item = sensors.GroundDataT.InitFromObj(batch.Ground(i))
                self._add(item, (base_timestamp + item.timestampOffset)/1000)

class EncoderHistory(SensorHistory[sensors.EncoderDataT]):
    """Steps commanded to the stepper motors, one sample per telemetry packet.

    ``get()`` returns an :class:`~fripuck2.sensors.wrappers.EncoderData`. Its
    counters are running totals, so to measure a displacement take the
    difference between the current sample and an earlier one (e.g. the sample
    saved before a move).
    """

    def __init__(self, size=100):
        super().__init__(size=size)

    def _parse(self, base_timestamp, batch: sensors.SensorBatch):
        if not batch.EncoderIsNone():
            for i in range(batch.EncoderLength()):
                item = sensors.EncoderDataT.InitFromObj(batch.Encoder(i))
                self._add(item, (base_timestamp + item.timestampOffset)/1000)
