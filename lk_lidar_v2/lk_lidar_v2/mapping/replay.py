import argparse
import bisect
import csv
import io
import json
import math
import zipfile
from collections import Counter, defaultdict
from pathlib import Path

from ..records import load_session
from .coverage import Grid, mark, metrics, ray, segment


def page(data=None):
    payload = json.dumps(data, separators=(',', ':'), allow_nan=False).replace('<', '\\u003c')
    return Path(__file__).with_name('map.html').read_text('utf8').replace('/*DATA*/null', payload)


def build(path, session=None, radius=.1):
    data = load_session(path, session)
    with zipfile.ZipFile(path) as z:
        name, = [n for n in z.namelist() if n.endswith(data['session']+'/status.csv')]
        raw = z.read(name).decode('utf-8-sig').replace('\r','')
    states = list(csv.DictReader(io.StringIO(raw)))
    by_time, scans = {}, {}
    for row, st in zip(states, data['status'], strict=True):
        if int(row['tick']) != st['tick']:
            raise ValueError('tick mismatch')
        by_time[st['time_s']] = row
        scans.setdefault(st['scan_id'], row)
    poses = []
    for p in data['trajectory']:
        t = p['time_s']
        s = by_time.get(t, {})
        mode = p['state'] if (s.get('source') == 'live' and s['dry_run'].lower() == 'false'
                               and s['state'] == p['state']) else 'unknown'
        poses.append((t,p['x_m'],p['y_m'],p['yaw_rad'],mode,s.get('epoch')))
    times = [p[0] for p in poses]
    xs, ys = zip(*(p[1:3] for p in poses))
    g = Grid(math.ceil((max(xs)-min(xs)+26)*20), math.ceil((max(ys)-min(ys)+26)*20),
             .05, min(xs)-13, min(ys)-13)
    if g.w*g.h > 4000000 or not 0 < radius <= .5:
        raise ValueError('地图或足迹尺寸异常')
    beams = defaultdict(list)
    skipped = Counter()
    for scan in data['radar']:
        s = scans.get(scan['scan_id'])
        if not s or not s['data_age_s']:
            skipped['unpaired'] += 1
            continue
        age = float(s['data_age_s'])
        t = float(s['time_s'])-age
        j = bisect.bisect_right(times,t)
        if not 0 <= age <= .5 or not 0 < j < len(times) or times[j]-times[j-1] > .5:
            skipped['time_gap'] += 1
            continue
        a,b = poses[j-1],poses[j]
        f = (t-a[0])/(b[0]-a[0])
        x,y,h = g.local(a[1]+f*(b[1]-a[1]), a[2]+f*(b[2]-a[2]),
                        a[3]+f*math.remainder(b[3]-a[3],math.tau))
        beams[j].append((x,y,h,scan['bins_72']))
    scores, dirty, cells, visited, free = {}, set(), {}, set(), set()
    frames, trail = [], []
    for j,p in enumerate(poses):
        for x,y,h,bins in beams[j]:
            for i,d in enumerate(bins):
                if not d or d > 12:
                    continue
                a = h+i*math.tau/72
                u,v = int(x+d*math.cos(a)/g.r),int(y+d*math.sin(a)/g.r)
                for ix,iy in ray(int(x),int(y),u,v):
                    k = iy*g.w+ix
                    if scores.get(k,0)>-10:
                        scores[k] = scores.get(k,0)-1
                        dirty.add(k)
                k = v*g.w+u
                scores[k] = min(10,scores.get(k,0)+3)
                dirty.add(k)
        prev = poses[j-1] if j else None
        mark(g,visited,prev,p,radius)
        trail.append(segment(g,prev,p))
        if j == len(poses)-1 or not frames or p[0]-frames[-1]['t'] >= .5:
            diff = []
            for k in dirty:
                val = 1 if scores[k]>=3 else 2 if scores[k]<=-2 else 0
                if val != cells.get(k,0):
                    cells[k] = val
                    (free.add if val==2 else free.discard)(k)
                    diff.append(4*k+val)
            frames.append(dict(t=p[0],diff=diff,path=trail,green=sorted(free & visited),
                               **metrics(free,visited,g.r)))
            dirty.clear()
            trail = []
    return dict(grid=vars(g),frames=frames,radius=radius), dict(
        session=data['session'],kind='csv_preview',scans=len(data['radar']),skipped=skipped,
        poses=len(poses),states=Counter(s['state'] for s in states),radius=radius,
        **metrics(free,visited,g.r))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('path')
    ap.add_argument('--session')
    ap.add_argument('--radius',type=float,default=.1)
    ap.add_argument('--out',type=Path,required=True)
    args = ap.parse_args()
    data, report = build(args.path,args.session,args.radius)
    args.out.mkdir(parents=True,exist_ok=False)
    (args.out/'index.html').write_text(page(data),'utf8')
    (args.out/'metrics.json').write_text(json.dumps(report,indent=2),'utf8')
    print(report)


if __name__ == '__main__':
    main()
