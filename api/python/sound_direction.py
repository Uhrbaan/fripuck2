import time
from typing import Optional
import numpy as np
from fripuck2 import ConnectionManager, Robot
from fripuck2._generated import sensors_generated as sensors

ROBOT_IP = "192.168.1.142"

# Set True to have the robot physically turn toward loud sounds (claps / voice)
TURN_TOWARD_SOUND = False

CHANNEL_NAMES = {
    sensors.AudioChannel.Front: "Front",
    sensors.AudioChannel.Left: "Left",
    sensors.AudioChannel.Back: "Back",
    sensors.AudioChannel.Right: "Right",
}

# Unit direction vectors in the robot frame:
#   +x = forward (0 deg), +y = left (+90 deg), -y = right (-90 deg), -x = back (+/-180 deg)
# Note: On the e-puck2 PCB, mics sit near Front, Left, Right, and Back edges.
# If your angles appear rotated by a constant offset (e.g. +45 deg), adjust these vectors.
MIC_VECTORS = {
    sensors.AudioChannel.Front: np.array([1.0, 0.0]),
    sensors.AudioChannel.Left: np.array([0.0, 1.0]),
    sensors.AudioChannel.Back: np.array([-1.0, 0.0]),
    sensors.AudioChannel.Right: np.array([0.0, -1.0]),
}


def calibrate_noise_floor(robot: Robot, duration_s: float = 1.5) -> dict[int, float]:
    """Measures baseline RMS noise per channel while the room is quiet."""
    print(f"Calibrating ambient noise for {duration_s:.1f}s (stay quiet)...")
    samples: dict[int, list[float]] = {ch: [] for ch in MIC_VECTORS}
    deadline = time.monotonic() + duration_s

    while time.monotonic() < deadline:
        vols = robot.audio.get_channel_volumes(window_ms=100)
        for ch, metrics in vols.items():
            if ch in samples:
                samples[ch].append(metrics["rms"])
        time.sleep(0.1)

    noise_rms = {}
    for ch, vals in samples.items():
        noise_rms[ch] = float(np.median(vals)) if vals else 0.005

    summary = ", ".join(
        f"{CHANNEL_NAMES[ch]}: {rms:.4f}" for ch, rms in noise_rms.items()
    )
    print(f"Baseline RMS noise -> {summary}\n")
    return noise_rms


def estimate_direction(
    volumes: dict[int, dict[str, float]],
    noise_rms: dict[int, float],
    snr_threshold: float = 2.5,
) -> Optional[tuple[float, float, int]]:
    """Estimates sound direction from multi-channel RMS levels.

    Subtracts each channel's squared ambient noise floor (uncorrelated noise power)
    before computing a weighted vector sum across the microphone positions.

    Returns ``(angle_deg, confidence, loudest_channel)`` or ``None`` if too quiet.
      - ``angle_deg``: 0° = Front, +90° = Left, -90° = Right, ±180° = Back
      - ``confidence``: [0.0..1.0] ratio of net vector magnitude to total net energy
    """
    net_energies: dict[int, float] = {}
    max_snr = 0.0

    for ch, metrics in volumes.items():
        if ch not in MIC_VECTORS:
            continue
        rms = metrics["rms"]
        floor = noise_rms.get(ch, 0.005)
        snr = rms / max(floor, 1e-6)
        if snr > max_snr:
            max_snr = snr

        # Signal power above stationary noise floor (P_signal = P_total - P_noise)
        net_power = max(0.0, (rms ** 2) - (floor ** 2))
        net_energies[ch] = net_power

    total_energy = sum(net_energies.values())
    if max_snr < snr_threshold or total_energy <= 1e-10:
        return None

    vec = np.zeros(2, dtype=np.float64)
    for ch, energy in net_energies.items():
        vec += energy * MIC_VECTORS[ch]

    mag = float(np.linalg.norm(vec))
    confidence = min(1.0, mag / total_energy)
    angle_deg = float(np.degrees(np.arctan2(vec[1], vec[0])))
    loudest_ch = max(net_energies, key=net_energies.get)
    return angle_deg, confidence, loudest_ch


def angle_to_sector(angle_deg: float) -> str:
    """Converts [-180, 180] angle into a human-readable 8-way compass sector."""
    sectors = [
        "FRONT",
        "FRONT-LEFT",
        "LEFT",
        "BACK-LEFT",
        "BACK",
        "BACK-RIGHT",
        "RIGHT",
        "FRONT-RIGHT",
    ]
    idx = int(((angle_deg + 22.5) % 360) // 45)
    return sectors[idx]


def main():
    cm = ConnectionManager()
    robot = Robot(ROBOT_IP, history_size=1000)
    robot.connect(cm)

    print(f"Connecting to {ROBOT_IP}...")
    while not robot.connected:
        time.sleep(0.1)

    # Enable all 4 microphones (plus motors if TURN_TOWARD_SOUND is enabled)
    robot.set_modules(
        mic_front=True,
        mic_left=True,
        mic_right=True,
        mic_back=True,
        motors=TURN_TOWARD_SOUND,
    )

    # Wait briefly for all 4 channels to populate their rolling buffers
    time.sleep(0.5)
    active = [CHANNEL_NAMES.get(c, str(c)) for c in robot.audio.available_channels]
    print(f"Active microphone channels: {active}")

    noise_rms = calibrate_noise_floor(robot, duration_s=1.5)
    print("Listening for directional sounds (clap or speak around the robot; Ctrl+C to stop)...\n")

    last_turn_time = 0.0

    try:
        while robot.connected:
            vols = robot.audio.get_channel_volumes(window_ms=150)
            result = estimate_direction(vols, noise_rms, snr_threshold=2.5)

            if result is not None:
                angle_deg, confidence, loudest_ch = result
                sector = angle_to_sector(angle_deg)
                levels = " | ".join(
                    f"{CHANNEL_NAMES[ch][0]}:{vols[ch]['dbfs']:5.1f}dB"
                    for ch in (
                        sensors.AudioChannel.Front,
                        sensors.AudioChannel.Left,
                        sensors.AudioChannel.Back,
                        sensors.AudioChannel.Right,
                    )
                    if ch in vols
                )
                print(
                    f"Direction: {angle_deg:+6.1f}° ({sector:<11}) "
                    f"conf={confidence:.2f} loudest={CHANNEL_NAMES[loudest_ch]:<5} [{levels}]"
                )

                # Optional: turn robot to face the sound source (with 1.5s cooldown)
                if TURN_TOWARD_SOUND and confidence > 0.25 and (time.monotonic() - last_turn_time) > 1.5:
                    if abs(angle_deg) > 15.0:
                        robot.turn(np.radians(angle_deg))
                    last_turn_time = time.monotonic()

            time.sleep(0.1)

    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        if robot.connected and TURN_TOWARD_SOUND:
            robot.drive(0)
        robot.audio.close_streams()
        cm.shutdown()


if __name__ == "__main__":
    main()