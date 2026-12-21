"""Check Silverstone AutoDrive runs using Python 3 and the recorded poses.

Pass output directories as arguments. For a matched interactive-AI trial, run
UnrealEditor.exe <absolute.uproject> -game -unattended -nosound -nosplash -nop4
-NoLiveCoding -benchmark -UseFixedTimeStep -FPS=60 -nullrhi -TourAI -TourAILaps=4
-TourOutput=<new-directory> -abslog=<new-directory>/game.log
Create each output directory first. Add -TourAIGridOffsetM=-4 for the offset
start or -TourCap=120 for a cap. Omit -TourAI for the legacy benchmark.
"""

from bisect import bisect_right
from cmath import rect
from csv import DictReader
from math import radians
from pathlib import Path
import sys


survey = Path(__file__).resolve().parents[1] / "Source/UnrealTour/Track/Silverstone.inl"
points, widths = [], []
for line in survey.read_text().splitlines():
    if line.startswith("{"):
        x, y, width, *_ = map(float, line.strip("{},").split(","))
        points.append(complex(x, y) / 100)
        widths.append(width / 100)
edges = [b - a for a, b in zip(points, points[1:] + points[:1])]
stations = [0.]
for edge in edges:
    stations.append(stations[-1] + abs(edge))

# Use the same HUD splits, and the survey exit stations of Abbey, The Loop,
# Aintree, Luffield, Copse, Chapel, Stowe and Club respectively.
splits = [stations[-1] * i / 600 for i in (178, 419)]
exits = [345, 975, 1180, 2205, 3080, 4150, 5060, 5725]


def clearance(row):
    """Minimum gap of the corners of a 5 x 2 m rectangle to the road edge."""
    center = complex(row["x_m"], row["y_m"])
    direction = rect(1, radians(row["yaw_deg"]))
    near = bisect_right(stations, row["station_m"]) - 1
    gap = float("inf")
    for corner in (-2.5-1j, -2.5+1j, 2.5-1j, 2.5+1j):
        point = center + corner * direction
        nearest = float("inf")
        for j in range(near - 3, near + 4):
            i = j % len(edges)
            delta = point - points[i]
            along = min(1, max(0, (delta / edges[i]).real))
            distance = abs(delta - along * edges[i])
            if distance < nearest:
                nearest, width = distance, widths[i]
        gap = min(gap, width - nearest)
    return gap


def check(folder):
    print(folder)
    times = []
    last = None
    gap = float("inf")
    brake_time = peak_brake = peak_speed = 0.
    sector_times, exit_speeds = [], []
    with (folder / "telemetry.csv").open(newline="") as source:
        for data in DictReader(source):
            row = {k: float(x) for k, x in data.items()}
            gap = min(gap, clearance(row))
            if (gap <= 0 or row["contacts"] != 4 or not row["lap_valid"] or
                    row["contact_loss_frames"] or row["chassis_hits"] or row["recovery_required"]):
                raise ValueError(f"Unclean at {row['time_s']} s, gap {gap:.3f} m")
            if row["completed"] > len(times):
                duration = row["last_lap_s"]
                times.append(duration)
                if len(sector_times) != 2 or len(exit_speeds) != len(exits):
                    raise ValueError("Incomplete lap")
                sectors = [sector_times[0], sector_times[1] - sector_times[0], duration - sector_times[1]]
                print(f"Lap {len(times)} {duration:.3f} s, sectors {[round(s, 3) for s in sectors]}, "
                      f"peak {peak_speed:.2f} km/h, braking (>3%) {brake_time:.2f} s, "
                      f"peak brake {peak_brake:.3f}, min gap {gap:.3f} m, exits km/h {exit_speeds}")
                gap = float("inf")
                brake_time = peak_brake = peak_speed = 0.
                sector_times, exit_speeds = [], []
            elif last:
                for marker in splits + exits:
                    if last["station_m"] < marker <= row["station_m"]:
                        t = (marker - last["station_m"]) / (row["station_m"] - last["station_m"])
                        if marker in splits:
                            # Lap.Advance adds the current step before logging the pose.
                            sector_times.append(last["time_s"] + (1+t)*row["dt_ms"]*.001 - sum(times))
                        else:
                            exit_speeds.append(round((1-t)*last["speed_kph"] + t*row["speed_kph"], 1))
            peak_speed = max(peak_speed, row["speed_kph"])
            peak_brake = max(peak_brake, row["brake"])
            if row["brake"] > .03:
                brake_time += row["dt_ms"] * .001
            last = row
    if not times or f"TOUR AI PASS laps={len(times)} " not in (folder / "game.log").read_text(errors="replace"):
        raise ValueError("Missing game PASS or truncated recording")
    if len(times) >= 3:
        print(f"Flying spread {max(times[1:]) - min(times[1:]):.5f} s")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit("Pass one or more AutoDrive output directories")
    for path in sys.argv[1:]:
        check(Path(path))
