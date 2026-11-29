from collections import deque
import struct
import threading
import wave
from typing import Optional
import numpy as np
from .._generated import sensors_generated as sensors
from .base import SensorHistory

try:
    import sounddevice as sd
except ImportError:
    sd = None

_INDEX_TABLE = (
    -1, -1, -1, -1, 2, 4, 6, 8,
    -1, -1, -1, -1, 2, 4, 6, 8,
)

_STEP_SIZE_TABLE = (
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28,
    31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118,
    130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494,
    544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066,
    2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630,
    9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767,
)

_ADPCM_HEADER_BYTES = 4


def decode_ima_adpcm_block(block: np.ndarray) -> np.ndarray:
    """Decodes an 84-byte IMA ADPCM block (4-byte header + 80-byte payload) into 160 int16 PCM samples."""
    raw = block.tobytes()
    if len(raw) < _ADPCM_HEADER_BYTES:
        raise ValueError(f"ADPCM block too short ({len(raw)} bytes)")

    predictor, step_index, _ = struct.unpack_from("<hBB", raw, 0)
    if not (0 <= step_index <= 88):
        raise ValueError(f"Invalid ADPCM step_index: {step_index}")

    payload = raw[_ADPCM_HEADER_BYTES:]
    pcm_out = np.empty(len(payload) * 2, dtype=np.int16)

    index_table = _INDEX_TABLE
    step_table = _STEP_SIZE_TABLE
    out_idx = 0

    for byte in payload:
        for nibble in (byte & 0x0F, (byte >> 4) & 0x0F):
            step = step_table[step_index]

            delta = step >> 3
            if nibble & 4:
                delta += step
            if nibble & 2:
                delta += step >> 1
            if nibble & 1:
                delta += step >> 2

            if nibble & 8:
                predictor -= delta
            else:
                predictor += delta

            if predictor > 32767:
                predictor = 32767
            elif predictor < -32768:
                predictor = -32768

            step_index += index_table[nibble]
            if step_index < 0:
                step_index = 0
            elif step_index > 88:
                step_index = 88

            pcm_out[out_idx] = predictor
            out_idx += 1

    return pcm_out


class AudioHistory(SensorHistory[float]):
    """Keeps one int16 array of decoded PCM samples per 10 ms frame, with jitter-buffered live playback."""

    def __init__(self, size: int = 1000, sample_rate: int = 16000, live_playback: bool = False):
        super().__init__(size=size)
        self.sample_rate = sample_rate
        self._stream: Optional["sd.OutputStream"] = None
        self._play_queue: deque[int] = deque(maxlen=sample_rate * 2)  # Max 2s jitter buffer
        self._play_lock = threading.Lock()
        self._primed = False
        self._prebuffer_samples = int(sample_rate * 0.08)  # 80 ms jitter buffer before starting output
        if live_playback:
            self.start_live_playback()

    def _audio_callback(self, outdata: np.ndarray, frames: int, time_info, status):
        with self._play_lock:
            if not self._primed:
                if len(self._play_queue) < self._prebuffer_samples:
                    outdata.fill(0)
                    return
                self._primed = True

            available = len(self._play_queue)
            if available >= frames:
                chunk = [self._play_queue.popleft() for _ in range(frames)]
                outdata[:, 0] = np.asarray(chunk, dtype=np.int16)
            else:
                # Re-prime on underrun to avoid 100 Hz buzz
                outdata.fill(0)
                self._primed = False

    def start_live_playback(self, device: Optional[int | str] = None):
        if sd is None:
            raise RuntimeError("sounddevice is not installed. Run: pip install sounddevice")
        if self._stream is not None:
            return

        with self._play_lock:
            self._play_queue.clear()
            self._primed = False

        self._stream = sd.OutputStream(
            samplerate=self.sample_rate,
            channels=1,
            dtype="int16",
            device=device,
            blocksize=320,  # 20 ms hardware callback period
            callback=self._audio_callback,
        )
        self._stream.start()

    def stop_live_playback(self):
        if self._stream is not None:
            try:
                self._stream.stop()
                self._stream.close()
            finally:
                self._stream = None

    def _parse(self, base_timestamp, batch: sensors.SensorBatch):
        count = batch.AudioMetadataLength()
        if count == 0:
            return

        blob = batch.AudioChannelRightAsNumpy()

        for i in range(count):
            meta = batch.AudioMetadata(i)
            offset = meta.Offset()
            length = meta.Length()

            frame = np.asarray(blob[offset:offset + length], dtype=np.uint8)
            if len(frame) != length or length <= _ADPCM_HEADER_BYTES:
                continue

            try:
                pcm = decode_ima_adpcm_block(frame)
            except ValueError as exc:
                print(f"Audio frame decode error: {exc}, skipping.")
                continue

            self._add(pcm, (base_timestamp + meta.TimestampOffset()) / 1000)

            if self._stream is not None and self._stream.active:
                with self._play_lock:
                    self._play_queue.extend(pcm.tolist())

    def get_pcm(self) -> np.ndarray:
        frames = list(self._values)
        return np.concatenate(frames) if frames else np.empty(0, dtype=np.int16)

    def clear(self):
        super().clear()

    def save_wav(self, path: str):
        pcm = self.get_pcm()
        with wave.open(path, "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(self.sample_rate)
            w.writeframes(pcm.tobytes())

    def __del__(self):
        self.stop_live_playback()