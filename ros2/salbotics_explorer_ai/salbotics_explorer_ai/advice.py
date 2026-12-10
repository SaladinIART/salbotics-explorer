"""Turn detections into advice notes (no ROS). The advice is text for a person; nothing here can drive the robot.

Rules (Design, CP-14 design study; numbers are Assumptions to tune, not Bench-tested):
- A 'person' (or another moving class) whose box is tall in the image is close: suggest slowing down (a person decides).
- Anything in the middle third of the image is 'ahead'.
- Detections older than STALE_S are treated as nothing (lesson e6-25: stamp every message, ignore old ones).
"""
MOVING = {"person", "bicycle", "car", "motorcycle", "dog", "cat", "horse", "bus", "truck"}
CLOSE_HEIGHT = 0.45     # Assumption: box taller than 45 % of the image = close
STALE_S = 0.5           # Assumption (lesson e6-25)


def where(x1, x2, width):
    c = (x1 + x2) / 2 / width
    return "left" if c < 1 / 3 else "right" if c > 2 / 3 else "ahead"


def advise(dets, width, height, age_s=0.0):
    """dets: list of (label, score, x1, y1, x2, y2). Returns one advice line (always a string)."""
    if age_s > STALE_S:
        return f"AI: no fresh image for {age_s:.1f} s; ignore old detections"
    if not dets:
        return "AI: nothing recognised"
    notes = []
    for label, score, x1, y1, x2, y2 in dets[:3]:
        close = (y2 - y1) / height > CLOSE_HEIGHT
        notes.append(f"{label} {where(x1, x2, width)}{' close' if close else ''} ({score:.2f})")
    worst = [d for d in dets if d[0] in MOVING and (d[5] - d[3]) / height > CLOSE_HEIGHT]
    tip = "suggest: slow down (advice only; the lasers and guards still decide)" if worst else "no action suggested"
    return "AI: " + ", ".join(notes) + "; " + tip
