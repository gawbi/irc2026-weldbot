"""Log GPU/CPU temperature, power, clocks and fan speed every few seconds (fsync'd, survives a crash).

    .venv/bin/python scripts/thermal_log.py [--every 5]      # logs/thermal/<date>.csv

Why (11-11): the laptop powered off three times while training on the GPU (00:13, 11:56, 12:13),
on battery and on AC, with no shutdown log. The last rows before a crash show whether it was heat.
"""
import argparse
import csv
import glob
import os
from pathlib import Path
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
GPU_FIELDS = "temperature.gpu,power.draw,clocks.gr,utilization.gpu,memory.used,clocks_throttle_reasons.active"
COLUMNS = ["time", "gpu_c", "gpu_w", "gpu_mhz", "gpu_util", "gpu_mem_mb", "gpu_throttle",
           "cpu_c", "fan1_rpm", "fan2_rpm", "fan_mode", "ac", "profile"]


def read(path, scale=1.0):
    try:
        return round(int(Path(path).read_text().strip()) / scale, 1)
    except (OSError, ValueError):
        return ""


def hwmon(name):
    for h in glob.glob("/sys/class/hwmon/hwmon*"):
        if read_text(f"{h}/name") == name:
            return h
    return None


def read_text(path):
    try:
        return Path(path).read_text().strip()
    except OSError:
        return ""


def sample():
    row = {"time": time.strftime("%Y-%m-%d %H:%M:%S")}
    try:
        out = subprocess.run(["nvidia-smi", f"--query-gpu={GPU_FIELDS}", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=5).stdout.strip().split(", ")
        row.update(zip(["gpu_c", "gpu_w", "gpu_mhz", "gpu_util", "gpu_mem_mb", "gpu_throttle"], out))
    except (OSError, subprocess.TimeoutExpired):
        pass
    cpu, hp = hwmon("k10temp"), hwmon("hp")
    row["cpu_c"] = read(f"{cpu}/temp1_input", 1000) if cpu else ""
    if hp:
        row.update(fan1_rpm=read(f"{hp}/fan1_input"), fan2_rpm=read(f"{hp}/fan2_input"),
                   fan_mode={"0": "max", "2": "auto"}.get(read_text(f"{hp}/pwm1_enable"), read_text(f"{hp}/pwm1_enable")))
    row["ac"] = read_text("/sys/class/power_supply/ACAD/online")
    row["profile"] = read_text("/sys/firmware/acpi/platform_profile")
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--every", type=float, default=5.0)
    a = ap.parse_args()
    folder = ROOT / "logs/thermal"
    folder.mkdir(parents=True, exist_ok=True)
    while True:
        path = folder / f"{time.strftime('%Y%m%d')}.csv"
        new = not path.exists()
        with open(path, "a", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=COLUMNS)
            if new:
                writer.writeheader()
            writer.writerow(sample())
            f.flush()
            os.fsync(f.fileno())
        time.sleep(a.every)


if __name__ == "__main__":
    main()
