#!/usr/bin/env python3
"""Motor diagnostic: sweep raw PWM -> speed data and auto-calculate calibration parameters.

Calibration model (linear with dead zone):
    actual_speed = PWM_FACTOR * (pwm - dead_zone)   [when pwm > dead_zone]
    actual_speed = 0                                  [when pwm <= dead_zone]

Inverse (used to command a desired speed):
    pwm = speed / PWM_FACTOR + dead_zone

Output at the end of a run prints the calibrated constants ready to paste into
rover2_system.cpp.

Requires: pyserial
"""

import argparse
import math
import serial
import statistics
import threading
import time
from typing import Optional, Tuple

MEASURE_TIME = 4.0  # seconds per PWM step
SETTLE_TIME = 1.0
REPEATS = 2
MOTION_THRESHOLD_RAD_S = 0.2
MAX_REPEAT_VARIATION = 0.20


def _crc_xor(payload: bytes) -> int:
    crc = 0
    for b in payload:
        crc ^= b
    return crc & 0xFF


def _send_cmd(ser, cmd: str) -> None:
    if not cmd.endswith("\n"):
        cmd += "\n"
    ser.write(cmd.encode())
    ser.flush()


def _encoder_reader(ser, stop_event: threading.Event, callback) -> None:
    buf = bytearray()
    while not stop_event.is_set():
        try:
            data = ser.read(256)
        except Exception:
            continue
        if data:
            buf.extend(data)
        while buf:
            if 0x02 not in buf:
                buf.clear()
                break
            stx = buf.index(0x02)
            if stx > 0:
                del buf[:stx]
                continue
            if len(buf) < 2:
                break
            payload_len = buf[1]
            total_len = 2 + payload_len + 1
            if len(buf) < total_len:
                break
            payload = bytes(buf[2 : 2 + payload_len])
            crc = buf[2 + payload_len]
            if _crc_xor(payload) != crc:
                del buf[0]
                continue
            if payload_len >= 13 and chr(payload[0]) == "E":
                left = int.from_bytes(payload[5:9], byteorder="little", signed=True)
                right = int.from_bytes(payload[9:13], byteorder="little", signed=True)
                callback((left, right))
            del buf[:total_len]


class Rp2040Bridge:
    """Thread-safe serial interface for the RP2040 firmware."""

    def __init__(self, port: str, baud: int = 115200, timeout: float = 0.1):
        if serial is None:
            raise RuntimeError("pyserial required: pip install pyserial")
        self.ser = serial.Serial(port, baud, timeout=timeout)
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._latest_enc: Optional[Tuple[int, int]] = None

    def _on_enc(self, tup) -> None:
        with self._lock:
            self._latest_enc = (int(tup[0]), int(tup[1]))

    def start_reader(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(
            target=_encoder_reader, args=(self.ser, self._stop, self._on_enc), daemon=True
        )
        self._thread.start()

    def stop_reader(self) -> None:
        if self._thread:
            self._stop.set()
            self._thread.join(timeout=1.0)

    def stop_motors(self) -> None:
        _send_cmd(self.ser, "S")

    def set_motors(self, left: float, right: float) -> None:
        def norm(v):
            if isinstance(v, int) or abs(v) > 1.0:
                return float(v) / 255.0
            return float(v)
        _send_cmd(self.ser, f"M {norm(left):.3f} {norm(right):.3f}")

    def get_latest_encoders(self, timeout: float = 1.0) -> Optional[Tuple[int, int]]:
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self._lock:
                if self._latest_enc is not None:
                    return self._latest_enc
            time.sleep(0.01)
        return None


class MotorDiagnostic:
    def __init__(self, port, left_ticks_per_rev, right_ticks_per_rev):
        self.bridge = Rp2040Bridge(port, 115200, timeout=0.5)
        self.left_ticks_per_rev = left_ticks_per_rev
        self.right_ticks_per_rev = right_ticks_per_rev
        self.bridge.start_reader()

    def stop(self):
        self.bridge.stop_motors()
        self.bridge.stop_reader()

    def test_raw_pwm(self, pwm_left, pwm_right) -> tuple[float, float] | None:
        """Command a fixed PWM for MEASURE_TIME seconds and return (left, right) rad/s."""
        print(f"\nTesting PWM: left={pwm_left:.3f}, right={pwm_right:.3f}")

        settle_start = time.monotonic()
        while time.monotonic() - settle_start < SETTLE_TIME:
            self.bridge.set_motors(pwm_left, pwm_right)
            time.sleep(0.05)

        start_enc = self.bridge.get_latest_encoders(timeout=1.0)
        if start_enc is None:
            print("  ERROR: No encoder data!")
            return None
        start_time = time.monotonic()

        while time.monotonic() - start_time < MEASURE_TIME:
            self.bridge.set_motors(pwm_left, pwm_right)
            time.sleep(0.05)

        end_enc = self.bridge.get_latest_encoders(timeout=1.0)
        dt = time.monotonic() - start_time
        self.bridge.stop_motors()
        time.sleep(0.3)
        if end_enc is None or dt <= 0:
            print("  ERROR: No encoder data after run!")
            return None

        delta_left = end_enc[0] - start_enc[0]
        delta_right = end_enc[1] - start_enc[1]
        left_rad_s = (delta_left / self.left_ticks_per_rev) * 2 * math.pi / dt
        right_rad_s = (delta_right / self.right_ticks_per_rev) * 2 * math.pi / dt

        print(f"  Elapsed: {dt:.2f}s")
        print(f"  Tick delta:  left={delta_left:+8d}, right={delta_right:+8d}")
        print(f"  Speed:       left={left_rad_s:+7.3f} rad/s, right={right_rad_s:+7.3f} rad/s")

        if delta_left == 0 and delta_right == 0:
            print("  WARNING: No motion detected!")

        return left_rad_s, right_rad_s

    def _sweep_motor(self, side, pwm_values):
        """Sweep one motor while holding the other stopped."""
        data = []
        invalid = False
        for pwm in pwm_values:
            samples = []
            for _ in range(REPEATS):
                result = (
                    self.test_raw_pwm(pwm, 0.0)
                    if side == "left"
                    else self.test_raw_pwm(0.0, pwm)
                )
                if result is None:
                    invalid = True
                    continue
                target_speed = result[0] if side == "left" else result[1]
                idle_speed = result[1] if side == "left" else result[0]
                if abs(idle_speed) > MOTION_THRESHOLD_RAD_S:
                    print(
                        f"  ERROR: {side} sweep produced {abs(idle_speed):.3f} rad/s on the "
                        "stationary encoder. Check cross-talk before calibrating."
                    )
                    invalid = True
                samples.append(abs(target_speed))

            if len(samples) != REPEATS:
                continue
            speed = statistics.median(samples)
            spread = max(samples) - min(samples)
            allowed_spread = max(0.1, speed * MAX_REPEAT_VARIATION)
            if spread > allowed_spread:
                print(
                    f"  ERROR: {side} PWM {pwm:.2f} is not repeatable: {samples}. "
                    "Check encoder noise or power stability."
                )
                invalid = True
                continue
            if speed > MOTION_THRESHOLD_RAD_S:
                data.append((pwm, speed))
        return data, invalid

    @staticmethod
    def _validate_lut(side, data, invalid_measurement):
        """Reject unsafe data and retain only strictly increasing speed samples."""
        if invalid_measurement:
            print(f"ERROR: {side} sweep contained cross-talk or inconsistent measurements.")
            return None
        if len(data) < 3:
            print(f"ERROR: Not enough repeatable {side} motor data (need >= 3 moving points).")
            return None

        clean = [data[0]]
        dropped = 0
        for sample in data[1:]:
            if sample[1] > clean[-1][1]:
                clean.append(sample)
            else:
                print(
                    f"  WARNING: Dropping non-monotonic {side} sample PWM={sample[0]:.2f}, "
                    f"speed={sample[1]:.3f} rad/s."
                )
                dropped += 1

        if len(clean) < 3 or dropped > max(2, len(data) // 3):
            print(f"ERROR: {side} speed does not increase reliably with PWM; refusing LUT output.")
            return None
        return clean

    def run_calibration_sweep(self):
        """Sweep each motor independently and print validated LUTs."""
        print("=" * 60)
        print("Motor Calibration Sweep")
        print("=" * 60)

        pwm_values = [0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00]

        print("\nSweeping left motor with right motor stopped...")
        print("-" * 60)
        left_data, left_invalid = self._sweep_motor("left", pwm_values)

        print("\nSweeping right motor with left motor stopped...")
        print("-" * 60)
        right_data, right_invalid = self._sweep_motor("right", pwm_values)

        print("\n" + "=" * 60)
        print("Calibration Results")
        print("=" * 60)

        left_clean = self._validate_lut("left", left_data, left_invalid)
        right_clean = self._validate_lut("right", right_data, right_invalid)
        if left_clean is not None and right_clean is not None:
            self._print_lut(left_clean, right_clean)
        else:
            print("\nNo LUT was generated. Fix the reported measurement problems and rerun.")

    def _print_lut(self, left_data, right_data):
        """Print validated C++ LUT initialiser blocks."""
        print("\n" + "=" * 60)
        print("Paste the block below into rover2_system.cpp on_init(),")
        print("replacing the existing motor_lut_ placeholder entries:")
        print("-" * 60)
        for side, data in (("left", left_data), ("right", right_data)):
            idx = 0 if side == "left" else 1
            deadzone = data[0][0]
            print(f"  motor_lut_[{idx}] = {{  // {side} motor")
            print(f"      {{{deadzone:.4f}, 0.0000}},  // first repeatable moving PWM")
            for pwm, rad_s in data:
                print(f"      {{{pwm:.4f}, {rad_s:.4f}}},")
            print("  };")
        print("=" * 60)


def main():
    parser = argparse.ArgumentParser(description="Calibrate wheel PWM-to-speed LUTs")
    parser.add_argument("--port", default="/dev/ttyS4")
    parser.add_argument("--left-ticks-per-rev", type=float, required=True)
    parser.add_argument("--right-ticks-per-rev", type=float, required=True)
    args = parser.parse_args()
    if args.left_ticks_per_rev <= 0 or args.right_ticks_per_rev <= 0:
        parser.error("ticks-per-rev values must be positive")

    diag = MotorDiagnostic(args.port, args.left_ticks_per_rev, args.right_ticks_per_rev)
    try:
        diag.run_calibration_sweep()
    finally:
        diag.stop()


if __name__ == "__main__":
    main()
