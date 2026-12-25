"""Shared manual map projection. Positions are metres in the map frame."""
import base64
import math
from footprint import Grid, mark, metrics, continuous


def pack(cells):
    return base64.b64encode(cells).decode("ascii")


def unpack(encoded):
    return base64.b64decode(encoded, validate=True)


class Track:
    def __init__(self, radius=0.10):
        self.radius = radius
        self.path = []
        self.grid = None
        self.cells = b""
        self.free = set()
        self.visited = set()
        self.distance = 0
        self.revision = 0
        self.problem = ""
        self.prev = None
        self.bad_matches = 0

    def restore(self, frame):
        self.__init__(frame["radius"])
        self.path = [tuple(p) for p in frame["path"]]
        self.distance = frame["distance"]
        self.update(Grid(**frame["grid"]), unpack(frame["cells"]))

    def update(self, g, cells):
        if self.problem:
            return
        if len(cells) != g.w * g.h or not 0.001 <= g.r <= 2 or min(g.w, g.h) <= 0:
            raise ValueError("无效地图")
        if g != self.grid:
            self.visited = set()
            prev = None
            for p in self.path:
                mark(g, self.visited, prev, p, self.radius)
                prev = p
        if g != self.grid or cells != self.cells:
            self.cells = cells
            self.grid = g
            self.free = {i for i, x in enumerate(cells) if x == 2}
            self.revision += 1

    def point(self, t, x, y, a, epoch=0):
        if self.problem or not all(map(math.isfinite, (t, x, y, a))):
            return
        p = (t, x, y, a, "manual", epoch)
        if self.prev:
            dt = t - self.prev[0]
            d = math.dist(p[1:3], self.prev[1:3])
            if dt == 0 and d == 0:
                return
            if dt <= 0 or d > min(1.5, 0.25 * dt + 0.1):
                self.problem = "位置跳变，已冻结地图"
                return
            if continuous(self.prev, p):
                self.distance += d
        if self.grid:
            mark(self.grid, self.visited, self.prev, p, self.radius)
        self.path.append(p)
        self.prev = p
        self.revision += 1

    def match(self, points, pose):
        """Only assess near known cells. A majority of hits deep in free space is suspicious."""
        if not self.grid or self.problem:
            return
        g = self.grid
        x, y, a = pose
        c, s = math.cos(a), math.sin(a)
        n = bad = 0
        for dx, dy in points:
            i, j, _ = g.local(x + c * dx - s * dy, y + s * dx + c * dy)
            i, j = math.floor(i), math.floor(j)
            if not (2 <= i < g.w - 2 and 2 <= j < g.h - 2):
                continue
            k = j * g.w + i
            if self.cells[k] == 0:
                continue
            n += 1
            if all(
                self.cells[k + u + v * g.w] == 2
                for v in range(-2, 3)
                for u in range(-2, 3)
            ):
                bad += 1
        self.bad_matches = self.bad_matches + 1 if n >= 30 and bad / n > 0.65 else 0
        if self.bad_matches >= 4:
            self.problem = "连续扫描与地图不符，已冻结地图"

    def frame(self):
        g = self.grid
        out = dict(
            path=list(self.path),
            grid=vars(g) if g else None,
            cells=pack(self.cells),
            distance=self.distance,
            green=sorted(self.free & self.visited),
            radius=self.radius,
            revision=self.revision,
            problem=self.problem,
        )
        if g:
            out.update(metrics(self.free, self.visited, g.r))
            out["area"] = len(self.free) * g.r * g.r
        return out


def scan_points(ranges, start, inc, lo, hi, transform=(0, 0, 0)):
    x, y, a = transform
    return [
        [x + d * math.cos(a + start + i * inc), y + d * math.sin(a + start + i * inc)]
        for i, d in enumerate(ranges)
        if math.isfinite(d) and 0 < lo <= d <= hi
    ]
