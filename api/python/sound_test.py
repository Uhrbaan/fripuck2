import re
import time
from typing import Optional
import numpy as np
from faster_whisper import WhisperModel
from fripuck2 import ConnectionManager, Robot
from fripuck2._generated import sensors_generated as sensors

ROBOT_IP = "192.168.1.142"
STT_CHANNEL = sensors.AudioChannel.Front  # Or Left, Right, Back, or None for auto

CHANNEL_NAMES = {
    sensors.AudioChannel.Left: "Left",
    sensors.AudioChannel.Right: "Right",
    sensors.AudioChannel.Front: "Front",
    sensors.AudioChannel.Back: "Back",
}

# Approximate unit direction vectors (x=forward, y=left) for e-puck2 microphones
MIC_VECTORS = {
    sensors.AudioChannel.Front: np.array([1.0, 0.0]),
    sensors.AudioChannel.Back: np.array([-1.0, 0.0]),
    sensors.AudioChannel.Left: np.array([0.0, 1.0]),
    sensors.AudioChannel.Right: np.array([0.0, -1.0]),
}


def estimate_sound_angle_deg(volumes: dict[int, dict[str, float]]) -> Optional[float]:
    """Estimates rough direction of arrival in degrees (0=Front, +90=Left, -90=Right) from RMS levels."""
    vec = np.zeros(2, dtype=np.float64)
    total_energy = 0.0
    for ch, metrics in volumes.items():
        if ch in MIC_VECTORS:
            energy = metrics["rms"] ** 2  # Acoustic intensity scales with amplitude squared
            vec += energy * MIC_VECTORS[ch]
            total_energy += energy
    if total_energy < 1e-8 or np.linalg.norm(vec) < 1e-9:
        return None
    return float(np.degrees(np.arctan2(vec[1], vec[0])))


def handle_voice_command(robot: Robot, text: str) -> Optional[str]:
    """Parses normalized words from ``text`` and executes matching robot commands."""
    # Extract clean lowercase word tokens (strips commas, periods, etc.)
    words = re.findall(r"[a-z]+", text.lower())
    if not words:
        return None

    # Check in reverse order so if you say "move... no, stop", the latest command wins
    for word in reversed(words):
        if word == "stop":
            robot.drive(0)
            return "DRIVE 0 (stop)"

        if word in ("move", "go", "forward"):
            robot.drive(1)
            return "DRIVE 1 (move)"

        if word == "on":
            robot.set_leds(
                {
                    2: (255, 0, 0),       # Red
                    4: (0, 255, 0),       # Green
                    6: (0, 0, 255),       # Blue
                    8: (255, 255, 0, 50), # Dim yellow (50% intensity)
                    "front": True,
                    "body": True,
                },
                fade_ms=300,
            )
            return "LEDS ON"

        if word == "off":
            robot.set_leds(
                {
                    2: (0, 0, 0),
                    4: (0, 0, 0),
                    6: (0, 0, 0),
                    8: (0, 0, 0),
                    "front": False,
                    "body": False,
                },
                fade_ms=300,
            )
            return "LEDS OFF"

        if word == "play":
            robot.play("T120 V5 la > la")
            return "PLAY MELODY"

    return None


def main():
    print("Loading Whisper model...")
    model = WhisperModel("tiny.en", device="cpu", compute_type="int8")

    cm = ConnectionManager()
    robot = Robot(ROBOT_IP, history_size=1000)
    robot.connect(cm)

    print(f"Connecting to {ROBOT_IP}...")
    while not robot.connected:
        time.sleep(0.1)

    print("Connected! Listening continuously (Ctrl+C to stop)...")
    print("Available commands: 'move', 'stop', 'on', 'off', 'play'\n")

    robot.audio.default_channel = STT_CHANNEL
    # Enable front mic + motors so robot.drive() can move the wheels
    robot.set_modules(mic_front=True, motors=True)

    try:
        while robot.connected:
            utterance = robot.audio.record_utterance(
                energy_threshold=0.05,
                silence_ms=600,
                min_speech_ms=250,
                channel=STT_CHANNEL,
                wait_timeout=2.0,
            )

            if utterance.size == 0:
                continue

            vols = robot.audio.get_channel_volumes(window_ms=300)
            angle = estimate_sound_angle_deg(vols)
            vol_str = ", ".join(
                f"{CHANNEL_NAMES.get(ch, ch)}: {m['dbfs']:.1f} dBFS"
                for ch, m in sorted(vols.items())
            )
            dir_str = f"{angle:+.0f}°" if angle is not None else "unknown"

            # initial_prompt biases Whisper toward your command vocabulary on short clips
            segments, _ = model.transcribe(
                utterance,
                language="en",
                vad_filter=True,
                initial_prompt="Voice commands: move, stop, on, off, play.",
            )
            text = "".join(seg.text for seg in segments).strip()

            if text:
                action = handle_voice_command(robot, text)
                status = f" -> Executed: {action}" if action else ""
                print(f"[{dir_str} | {vol_str}] Heard: {text!r}{status}")

    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        # Safety stop when exiting
        if robot.connected:
            robot.drive(0)
        robot.audio.close_streams()
        cm.shutdown()


if __name__ == "__main__":
    main()