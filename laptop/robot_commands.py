"""
PMR - Allowed robot commands (shared by the laptop dashboard and the Pi agent)
--------------------------------------------------------------------------
The website can only ask for the commands below, with checked arguments.
There is no way to run arbitrary shell commands from the website.
An identical copy of this file lives in pi/ and laptop/ - keep them the same.
"""

import re

SIMPLE = {"stop", "teach_done", "preview_start"}
ALL = SIMPLE | {"start_replay", "teach_start", "make_route", "teach_cmd"}


def _num(v, lo, hi, name):
    try:
        x = float(v)
    except (TypeError, ValueError):
        raise ValueError(f"{name} must be a number")
    if not lo <= x <= hi:
        raise ValueError(f"{name} must be between {lo} and {hi}")
    return x


def validate(cmd, args):
    """Returns cleaned args, or raises ValueError."""
    args = args or {}
    if cmd in SIMPLE:
        return {}
    if cmd in ("start_replay", "teach_start"):
        out = {"leaf": bool(args.get("leaf", True)), "lidar": bool(args.get("lidar", False))}
        if cmd == "start_replay":
            out["search_turns"] = int(_num(args.get("search_turns", 0), 0, 4, "search_turns"))
        return out
    if cmd == "make_route":
        out = {"plants": int(_num(args.get("plants"), 1, 30, "plants")),
               "drive": _num(args.get("drive"), 0.5, 30, "drive seconds"),
               "side": str(args.get("side", "right"))}
        if out["side"] not in ("right", "left", "none"):
            raise ValueError("side must be right, left or none")
        return out
    if cmd == "teach_cmd":
        text = re.sub(r"\s+", " ", str(args.get("text", "")).strip().lower())
        m = re.fullmatch(r"([fb]) (\d+(?:\.\d+)?)", text)
        if m:
            _num(m.group(2), 0.1, 10, "seconds")
            return {"text": text}
        m = re.fullmatch(r"([lr]) (\d+)", text)
        if m:
            _num(m.group(2), 5, 180, "degrees")
            return {"text": text}
        if re.fullmatch(r"c( [a-z0-9_-]{1,12})?", text) or text in ("hold on", "hold off"):
            return {"text": text}
        raise ValueError("not an allowed teach command")
    raise ValueError("unknown command")
