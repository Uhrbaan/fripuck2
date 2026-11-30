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

class ProxHisory(SensorHistory[List[float]]):
    """Proximity distance per sensor, 0.0 (far) .. 1.0 (touching).

    The controller normalises the raw ADC values on-chip (baseline correction, dead
    band and gamma, see prox.c) and sends the result in ``ProximityData.normalized``;
    this class only unpacks it, so the radio and the host see the same numbers.
    """

    def __init__(self, size=100):
        super().__init__(size=size)

    def _parse(self, base_timestamp, batch: sensors.SensorBatch):
        if batch.ProximityIsNone():
            return

        for i in range(batch.ProximityLength()):
            item = batch.Proximity(i)
            normalized = sensors.Uint16Array8Normalized()
            item.Normalized(normalized)

            out = [getattr(normalized, f"A{k}")() for k in range(8)]
            self._add(out, (base_timestamp + item.TimestampOffset()) / 1000)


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
