from collections import deque
import io
import queue
import struct
import threading
import time
import wave
from typing import Iterator, Literal, Optional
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


class _AudioRawStream(io.RawIOBase):
    """Blocking file-like byte stream over live int16 PCM frames for third-party STT libraries."""

    def __init__(self, history: "AudioHistory", timeout: Optional[float] = None):
        self._history = history
        self._timeout = timeout
        self._q = history._register_stream_queue()
        self._buf = bytearray()
        self._closed = False

    def readable(self) -> bool:
        return True

    def readinto(self, b) -> int:
        if self._closed:
            return 0
        target_len = len(b)
        if target_len == 0:
            return 0

        while len(self._buf) < target_len and not self._closed:
            try:
                frame = self._q.get(timeout=self._timeout)
            except queue.Empty:
                break
            if frame is None:  # Sentinel on close
                self._closed = True
                break
            self._buf.extend(frame.tobytes())

        n = min(len(self._buf), target_len)
        b[:n] = self._buf[:n]
        del self._buf[:n]
        return n

    def close(self) -> None:
        if not self._closed:
            self._closed = True
            self._history._unregister_stream_queue(self._q)
        super().close()


class AudioHistory(SensorHistory[np.ndarray]):
    """Keeps int16 arrays of decoded PCM samples per 10 ms frame, with live playback and STT streaming."""

    def __init__(
        self,
        size: int = 1000,
        sample_rate: int = 16000,
        live_playback: bool = False,
        stream_queue_maxsize: int = 500,  # ~5 seconds of 10 ms frames per active consumer
        playback_channels=None,
    ):
        super().__init__(size=size)
        self.sample_rate = sample_rate
        self._history_lock = threading.Lock()

        # Which AudioChannel values are mixed into the live speaker output.
        if playback_channels is None:
            # No explicit choice: play whichever channel a single-microphone setup
            # uses (right historically, left if that is what the robot sends).
            self._playback_channels = {sensors.AudioChannel.Right, sensors.AudioChannel.Left}
        else:
            self._playback_channels = set(playback_channels)
        self._playback_filled_by: Optional[int] = None  # channel currently owning the playback queue

        # Live speaker output state
        self._stream: Optional["sd.OutputStream"] = None
        self._play_queue: deque[int] = deque(maxlen=sample_rate * 2)  # Max 2s jitter buffer
        self._play_lock = threading.Lock()
        self._primed = False
        self._prebuffer_samples = int(sample_rate * 0.08)  # 80 ms jitter buffer before starting output

        # External STT consumer queues (each consumer gets its own independent stream)
        self._stream_queues: list[queue.Queue[Optional[np.ndarray]]] = []
        self._stream_queues_lock = threading.Lock()
        self._stream_queue_maxsize = stream_queue_maxsize

        if live_playback:
            self.start_live_playback()

    # ------------------------------------------------------------------
    # Stream consumer registration (thread-safe fan-out from UDP thread)
    # ------------------------------------------------------------------

    def _register_stream_queue(self) -> queue.Queue[Optional[np.ndarray]]:
        q: queue.Queue[Optional[np.ndarray]] = queue.Queue(maxsize=self._stream_queue_maxsize)
        with self._stream_queues_lock:
            self._stream_queues.append(q)
        return q

    def _unregister_stream_queue(self, q: queue.Queue[Optional[np.ndarray]]) -> None:
        with self._stream_queues_lock:
            if q in self._stream_queues:
                self._stream_queues.remove(q)

    def _fanout_pcm(self, pcm: np.ndarray) -> None:
        with self._stream_queues_lock:
            queues = list(self._stream_queues)
        for q in queues:
            if q.full():
                try:
                    q.get_nowait()  # Drop oldest frame rather than blocking UDP thread
                except queue.Empty:
                    pass
            try:
                q.put_nowait(pcm)
            except queue.Full:
                pass

    def close_streams(self) -> None:
        """Signals EOF (None) to all active iter_pcm() and as_raw_stream() consumers."""
        with self._stream_queues_lock:
            queues = list(self._stream_queues)
            self._stream_queues.clear()
        for q in queues:
            try:
                q.put_nowait(None)
            except queue.Full:
                pass

    # ------------------------------------------------------------------
    # Live playback (existing functionality)
    # ------------------------------------------------------------------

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

    # ------------------------------------------------------------------
    # Packet parsing (runs on ConnectionManager UDP thread)
    # ------------------------------------------------------------------

    # SensorBatch field name of the blob each AudioChannel enum value is stored in.
    _CHANNEL_BLOBS = {
        sensors.AudioChannel.Left: "AudioChannelLeftAsNumpy",
        sensors.AudioChannel.Right: "AudioChannelRightAsNumpy",
        sensors.AudioChannel.Front: "AudioChannelFrontAsNumpy",
        sensors.AudioChannel.Back: "AudioChannelBackAsNumpy",
    }

    def _parse(self, base_timestamp, batch: sensors.SensorBatch):
        count = batch.AudioMetadataLength()
        if count == 0:
            return

        for i in range(count):
            meta = batch.AudioMetadata(i)
            offset = meta.Offset()
            length = meta.Length()

            # The blob of a frame is selected by its AudioMetadata.channels flag; a
            # chunk sits at 'offset' inside the blob of its own channel.
            getter = self._CHANNEL_BLOBS.get(meta.Channels())
            if getter is None:
                continue
            blob = getattr(batch, getter)()
            if blob is None:
                continue

            frame = np.asarray(blob[offset:offset + length], dtype=np.uint8)
            if len(frame) != length or length <= _ADPCM_HEADER_BYTES:
                continue

            try:
                pcm = decode_ima_adpcm_block(frame)
            except ValueError as exc:
                print(f"Audio frame decode error: {exc}, skipping.")
                continue

            with self._history_lock:
                self._add(pcm, (base_timestamp + meta.TimestampOffset()) / 1000)

            self._fanout_pcm(pcm)

            # Only the microphones that are actually routed to the speaker are mixed
            # into live playback (defaults to right/left, both channels of the same mono mix).
            if meta.Channels() in self._playback_channels:
                if self._stream is not None and self._stream.active:
                    with self._play_lock:
                        self._play_queue.extend(pcm.tolist())

    # ------------------------------------------------------------------
    # Rolling buffer & STT / external consumer helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _format_pcm(pcm: np.ndarray, dtype: Literal["int16", "float32"]) -> np.ndarray:
        if dtype == "int16":
            return pcm.astype(np.int16, copy=False)
        if dtype == "float32":
            return pcm.astype(np.float32) / 32768.0
        raise ValueError(f"Unsupported dtype {dtype!r}; expected 'int16' or 'float32'")

    @staticmethod
    def rms_energy(pcm: np.ndarray) -> float:
        """Computes normalized RMS amplitude in [0.0, 1.0] for int16 or float32 PCM."""
        if pcm.size == 0:
            return 0.0
        if pcm.dtype == np.int16:
            samples = pcm.astype(np.float32) / 32768.0
        else:
            samples = pcm.astype(np.float32, copy=False)
        return float(np.sqrt(np.mean(np.square(samples))))

    def get_pcm(self, dtype: Literal["int16", "float32"] = "int16") -> np.ndarray:
        """Returns the entire buffered audio window concatenated as a 1D array."""
        with self._history_lock:
            frames = list(self._values)
        raw = np.concatenate(frames) if frames else np.empty(0, dtype=np.int16)
        return self._format_pcm(raw, dtype)

    def clear(self):
        with self._history_lock:
            super().clear()

    def iter_pcm(
        self,
        chunk_ms: int = 500,
        dtype: Literal["int16", "float32"] = "int16",
        timeout: Optional[float] = None,
    ) -> Iterator[np.ndarray]:
        """Yields consecutive, non-overlapping PCM chunks of ``chunk_ms`` milliseconds.

        Safe to consume from any worker thread while packets arrive on the UDP thread.
        Stops cleanly if ``close_streams()`` is called or ``timeout`` expires without data.
        """
        target_samples = max(1, int(self.sample_rate * (chunk_ms / 1000.0)))
        q = self._register_stream_queue()
        buf: list[np.ndarray] = []
        buffered_samples = 0

        try:
            while True:
                try:
                    frame = q.get(timeout=timeout)
                except queue.Empty:
                    if buffered_samples > 0:
                        merged = np.concatenate(buf)
                        yield self._format_pcm(merged, dtype)
                    return

                if frame is None:
                    if buffered_samples > 0:
                        merged = np.concatenate(buf)
                        yield self._format_pcm(merged, dtype)
                    return

                buf.append(frame)
                buffered_samples += frame.size

                while buffered_samples >= target_samples:
                    merged = np.concatenate(buf)
                    chunk = merged[:target_samples]
                    remainder = merged[target_samples:]
                    buf = [remainder] if remainder.size > 0 else []
                    buffered_samples = remainder.size
                    yield self._format_pcm(chunk, dtype)
        finally:
            self._unregister_stream_queue(q)

    def as_raw_stream(self, timeout: Optional[float] = 2.0) -> io.BufferedReader:
        """Returns a standard binary file-like object yielding 16 kHz mono int16 PCM bytes.

        Compatible with libraries expecting ``.read(n)`` (e.g., Vosk, wave, SpeechRecognition).
        """
        return io.BufferedReader(_AudioRawStream(self, timeout=timeout))

    def record_utterance(
        self,
        energy_threshold: float = 0.015,
        silence_ms: int = 600,
        min_speech_ms: int = 200,
        max_duration_s: float = 15.0,
        pre_roll_ms: int = 200,
        dtype: Literal["int16", "float32"] = "float32",
        wait_timeout: Optional[float] = 10.0,
    ) -> np.ndarray:
        """Blocks until speech starts, then captures until ``silence_ms`` of trailing silence.

        Returns a 1D PCM array ready for Whisper/Vosk, or an empty array if no speech
        occurred before ``wait_timeout``.
        """
        frame_ms = 20  # Evaluate VAD in 20 ms windows
        pre_roll_chunks = max(1, pre_roll_ms // frame_ms)
        silence_limit_chunks = max(1, silence_ms // frame_ms)
        min_speech_chunks = max(1, min_speech_ms // frame_ms)

        pre_roll: deque[np.ndarray] = deque(maxlen=pre_roll_chunks)
        captured: list[np.ndarray] = []
        speaking = False
        speech_chunks = 0
        silent_chunks = 0
        deadline = time.monotonic() + wait_timeout if wait_timeout is not None else None

        for chunk in self.iter_pcm(chunk_ms=frame_ms, dtype="int16", timeout=1.0):
            now = time.monotonic()
            if not speaking and deadline is not None and now > deadline:
                return np.empty(0, dtype=np.float32 if dtype == "float32" else np.int16)

            is_voiced = self.rms_energy(chunk) >= energy_threshold

            if not speaking:
                pre_roll.append(chunk)
                if is_voiced:
                    speaking = True
                    speech_chunks = 1
                    silent_chunks = 0
                    captured.extend(pre_roll)
                    pre_roll.clear()
            else:
                captured.append(chunk)
                if is_voiced:
                    speech_chunks += 1
                    silent_chunks = 0
                else:
                    silent_chunks += 1

                captured_s = (len(captured) * frame_ms) / 1000.0
                if silent_chunks >= silence_limit_chunks or captured_s >= max_duration_s:
                    if speech_chunks >= min_speech_chunks:
                        merged = np.concatenate(captured)
                        return self._format_pcm(merged, dtype)
                    # False trigger (short click/pop): reset and keep waiting
                    speaking = False
                    captured.clear()
                    speech_chunks = 0
                    silent_chunks = 0

        return np.empty(0, dtype=np.float32 if dtype == "float32" else np.int16)

    def save_wav(self, path: str):
        pcm = self.get_pcm(dtype="int16")
        with wave.open(path, "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(self.sample_rate)
            w.writeframes(pcm.tobytes())

    def __del__(self):
        self.close_streams()
        self.stop_live_playback()
