"""
PMR - Straight-row route maker (no teaching needed)
--------------------------------------------------------------------------
For pots standing in a straight row. Writes route.json that says: drive to the
next pot, (turn toward it), scan, (turn back), drive on ...

    python3 make_row_route.py --plants 5 --drive 3.0 --side right
    python3 teach_and_repeat.py replay --live --leaf

--plants N       how many pots in the row
--drive SEC      seconds of driving between two pots (see "calibrate" below)
--side right|left|none
                 which side of the robot the pots are on. The camera looks forward, so the
                 robot turns 90 degrees toward each pot, scans, and turns back (turns are
                 measured by the MPU, so they are accurate even when the tracks slip).
                 "none" = scan straight ahead at every stop.
--lead SEC       driving before the FIRST pot (default: same as --drive)
--labels A,B,C   names shown on the dashboard (default 1,2,3 ...)

Calibrate --drive once on the real ground:
    python3 teach_and_repeat.py teach        then type:  f 2   (and measure how far it went)
    seconds per metre = 2 / metres.   --drive = pot spacing in metres x seconds per metre.
Place the robot's lane 30 to 50 cm from the pots so the leaf fills the picture.
"""

import argparse
import json


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plants", type=int, required=True)
    ap.add_argument("--drive", type=float, required=True)
    ap.add_argument("--side", choices=["right", "left", "none"], default="right")
    ap.add_argument("--lead", type=float)
    ap.add_argument("--turn-deg", type=float, default=90)
    ap.add_argument("--labels")
    ap.add_argument("--out", default="route.json")
    a = ap.parse_args()

    labels = a.labels.split(",") if a.labels else [str(i) for i in range(1, a.plants + 1)]
    if len(labels) < a.plants:
        labels += [str(i) for i in range(len(labels) + 1, a.plants + 1)]
    toward = a.side.upper()
    back = "LEFT" if a.side == "right" else "RIGHT"

    route = [{"type": "hold", "on": True}]
    for i in range(a.plants):
        secs = a.lead if (i == 0 and a.lead is not None) else a.drive
        route.append({"type": "drive", "dir": "FORWARD", "seconds": secs})
        if a.side != "none":
            route.append({"type": "turn", "dir": toward, "deg": a.turn_deg})
        route.append({"type": "check", "label": labels[i]})
        if a.side != "none":
            route.append({"type": "turn", "dir": back, "deg": a.turn_deg})

    with open(a.out, "w") as f:
        json.dump(route, f, indent=2)
    print(f"Wrote {a.out}: {a.plants} plants, {a.drive} s between pots, pots on the {a.side}.")
    print("Check it with:  python3 teach_and_repeat.py show")
    print("Run it with:    python3 teach_and_repeat.py replay --live --leaf")


if __name__ == "__main__":
    main()
