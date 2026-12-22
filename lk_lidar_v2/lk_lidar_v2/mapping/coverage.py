import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Grid:
    w: int
    h: int
    r: float
    x: float
    y: float
    yaw: float = 0.

    def local(self, x, y, a=0):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        x, y = x-self.x, y-self.y
        return ((x*c+y*s)/self.r, (y*c-x*s)/self.r, a-self.yaw)

    def disk(self, x, y, radius):
        u, v, _ = self.local(x, y)
        d = radius/self.r
        for j in range(max(0, math.floor(v-d)), min(self.h, math.ceil(v+d))):
            for i in range(max(0, math.floor(u-d)), min(self.w, math.ceil(u+d))):
                if (i+.5-u)**2+(j+.5-v)**2 <= d*d:
                    yield j*self.w+i


def continuous(p, q):
    dt = q[0]-p[0]
    return (p[4:] == q[4:] and 0 < dt <= 1.5 and
            math.dist(p[1:3], q[1:3]) <= .25*dt+.1)


def mark(grid, visited, prev, point, radius):
    if point[4] != 'auto':
        return
    _, x, y, *_ = point
    if not prev or not continuous(prev, point):
        prev = point
    n = max(1, math.ceil(math.dist(prev[1:3], point[1:3])*2/grid.r))
    for i in range(n+1):
        visited.update(grid.disk(x+(prev[1]-x)*i/n, y+(prev[2]-y)*i/n, radius))


def metrics(free, visited, r):
    n = len(free & visited)
    return dict(visited_m2=round(n*r*r, 5), remaining_m2=round((len(free)-n)*r*r, 5),
                percent=round(100*n/len(free), 2) if free else None)


def segment(g, prev, p):
    return [*g.local(*p[1:4]), p[4], bool(prev and continuous(prev, p))]


def ray(x, y, u, v):
    dx, dy = abs(u-x), -abs(v-y)
    err = dx+dy
    while (x,y) != (u,v):
        yield x,y
        e = 2*err
        if e >= dy:
            err += dy
            x += 1 if x < u else -1
        if e <= dx:
            err += dx
            y += 1 if y < v else -1
