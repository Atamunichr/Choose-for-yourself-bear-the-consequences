"""Descriptive features of 5-degree minima. Never replace measured distances."""
from statistics import median

NEAR_M = 0.18


def angle(i):
    return (5 * i + 180) % 360 - 180


def sectors(bins):
    """Zero is the team's blind-zone marker. It can conceal another valid return."""
    for center in range(0, 72, 9):
        values = [bins[(center + i) % 72] for i in range(-4, 5)]
        valid = [x for x in values if x is not None and x > 0]
        closest = min(valid, default=None)
        yield dict(direction=angle(center), observed=len(valid),
                   missing=values.count(None), blind=values.count(0),
                   minimum=None if closest is None else (round(closest, 3) or closest),
                   median=median(valid) if valid else None,
                   maximum=max(valid, default=None), far10=sum(x >= 10 for x in valid))


def near_evidence(bins, previous):
    """Use only past and current samples. Missing neighbors cannot confirm isolation."""
    for i, distance in enumerate(bins):
        if distance is None or distance > NEAR_M:
            continue
        before = previous[i] if previous is not None else None
        sides = [bins[i-1], bins[(i+1) % 72]]
        jump = before is not None and before - distance >= 0.5
        isolated = all(x is not None and x - distance >= 0.5 for x in sides)
        yield dict(angle_deg=angle(i), distance=distance, previous=before,
                   sides=sides, jump=jump, isolated=isolated,
                   suspect=jump and isolated, blind=distance == 0)
