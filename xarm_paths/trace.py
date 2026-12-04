"""Inspect the recorded X-ARM pick and stacking sequences, offline."""
import argparse
import csv
from pathlib import Path


def pick_position(slot):
    """Return the approach side and first-servo position in the original controller units."""
    if type(slot) is not int or slot not in range(1, 9):
        raise ValueError("Pick slot must be an integer between 1 and 8.")
    if slot < 5:
        return "left", 930 - (slot - 1) * 50
    return "right", 130 + (8 - slot) * 50


def layer_trace(layer):
    """Return (dispatch time in ms, instruction) for one layer, in report order."""
    if type(layer) is not int or layer not in range(1, 6):
        raise ValueError("Stacking layer must be an integer between 1 and 5.")
    elapsed = 0
    trace = []
    with Path(__file__).with_name("layers.csv").open() as table:
        for row in csv.DictReader(table):
            if int(row["layer"]) != layer:
                continue
            if row["action"] == "wait":
                elapsed += int(row["duration_ms"])
            elif row["action"] == "move":
                trace.append((elapsed, f"servo {row['servo']} → {row['target']} ({row['duration_ms']} ms)"))
            elif row["action"] == "release":
                trace.append((elapsed, "release"))
    return trace


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--slot", type=int, choices=range(1, 9), required=True)
    parser.add_argument("--layer", type=int, choices=range(1, 6), required=True)
    args = parser.parse_args()
    side, target = pick_position(args.slot)
    print(f"Pick slot {args.slot}: {side}, first servo {target}. Place on layer {args.layer}:")
    for stamp, action in layer_trace(args.layer):
        print(f"{stamp:5} ms  {action}")
