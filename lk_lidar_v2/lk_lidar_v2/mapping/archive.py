"""PC-local patrol history. No ROS imports and no outbound connections."""
import hashlib
import json
import math
import queue
import shutil
import sqlite3
import threading
import time
import uuid
import zlib
from contextlib import closing
from datetime import datetime
from pathlib import Path
from urllib.parse import parse_qs, urlsplit


def encode(value):
    return json.dumps(value, ensure_ascii=False, separators=(',', ':'), allow_nan=False).encode()


def last_pose(snapshot):
    """Convert the displayed grid-cell pose to metres in the original map frame."""
    g = snapshot['grid']
    x, y, a = snapshot['frame']['path'][-1][:3]
    c, s = math.cos(g['yaw']), math.sin(g['yaw'])
    return [g['x'] + g['r']*(c*x - s*y), g['y'] + g['r']*(s*x + c*y), g['yaw'] + a]


class Library:
    def __init__(self, root):
        self.root = Path(root)
        self.root.mkdir(exist_ok=True, parents=True)
        self.path = self.root / 'patrol.sqlite3'
        with closing(self.open()) as db:
            db.executescript("""
                PRAGMA journal_mode=WAL;
                CREATE TABLE IF NOT EXISTS versions (
                    id INTEGER PRIMARY KEY, session TEXT, parent INTEGER, stamp TEXT, kind TEXT,
                    name TEXT, memo TEXT, visited REAL, remaining REAL, percent REAL,
                    state TEXT, snapshot BLOB, hidden INTEGER DEFAULT 0);
                CREATE TABLE IF NOT EXISTS blocks (digest TEXT PRIMARY KEY, content BLOB);
                CREATE TABLE IF NOT EXISTS parts (
                    version INTEGER, ext TEXT, seq INTEGER, digest TEXT,
                    PRIMARY KEY(version, ext, seq));
            """)

    def open(self):
        db = sqlite3.connect(self.path, timeout=5)
        db.row_factory = sqlite3.Row
        return db

    def save(self, session, parent, data, kind, name, memo, state):
        frame = data['frame']
        if not data.get('grid') or not frame.get('cells'):
            raise ValueError('暂无可保存的地图')
        stamp = datetime.now().strftime('%Y-%m-%d %H:%M')
        blob = zlib.compress(encode(data), 4)
        with closing(self.open()) as db, db:
            return db.execute("""INSERT INTO versions
                (session,parent,stamp,kind,name,memo,visited,remaining,percent,state,snapshot)
                VALUES(?,?,?,?,?,?,?,?,?,?,?)""",
                (session, parent, stamp, kind, name.strip()[:80], memo.strip()[:300],
                 frame['visited_m2'], frame['remaining_m2'], frame['percent'], state, blob)).lastrowid

    def listing(self):
        with closing(self.open()) as db:
            rows = db.execute("""SELECT id,session,parent,stamp,kind,name,memo,visited,remaining,
                                 percent,state FROM versions WHERE hidden=0 ORDER BY id DESC""")
            items = [dict(row) for row in rows]
        return dict(items=items, size=sum(f.stat().st_size for f in self.root.glob('patrol.sqlite3*')
                                         if f.is_file()), free=shutil.disk_usage(self.root).free)

    def get(self, key):
        with closing(self.open()) as db:
            row = db.execute('SELECT snapshot FROM versions WHERE id=? AND hidden=0', (key,)).fetchone()
            if not row:
                raise ValueError('未找到该版本')
            return json.loads(zlib.decompress(row[0]))

    def edit(self, key, name):
        with closing(self.open()) as db, db:
            if name is None:
                db.execute('UPDATE versions SET hidden=1 WHERE id=?', (key,))
            elif name.strip():
                db.execute('UPDATE versions SET name=? WHERE id=?', (name.strip()[:80], key))
            else:
                raise ValueError('请输入名称')

    def attach(self, key, files):
        if set(files) != {'posegraph', 'data'} or not all(files.values()):
            raise ValueError('续建文件不完整')
        with closing(self.open()) as db, db:
            for ext, content in files.items():
                for seq, offset in enumerate(range(0, len(content), 262144)):
                    block = content[offset:offset+262144]
                    digest = hashlib.sha256(block).hexdigest()
                    db.execute('INSERT OR IGNORE INTO blocks VALUES(?,?)', (digest, zlib.compress(block, 3)))
                    db.execute('INSERT INTO parts VALUES(?,?,?,?)', (key, ext, seq, digest))
            db.execute("UPDATE versions SET state='full' WHERE id=?", (key,))

    def graph(self, key):
        with closing(self.open()) as db:
            if not db.execute("SELECT id FROM versions WHERE id=? AND hidden=0 AND state='full'",
                              (key,)).fetchone():
                raise ValueError('只能从标注为可续建的版本恢复')
            result = {}
            for ext in ('posegraph', 'data'):
                buf = bytearray()
                rows = db.execute("""SELECT seq,digest,content FROM parts JOIN blocks USING(digest)
                                     WHERE version=? AND ext=? ORDER BY seq""", (key, ext))
                for index, (seq, digest, content) in enumerate(rows):
                    raw = zlib.decompress(content)
                    if seq != index or hashlib.sha256(raw).hexdigest() != digest:
                        raise ValueError('续建数据校验失败')
                    buf.extend(raw)
                if not buf:
                    raise ValueError('续建数据缺失')
                result[ext] = bytes(buf)
            return result


class Recorder:
    def __init__(self, library, offline=False, parent=None):
        self.lib = library
        self.offline = offline
        self.parent = parent
        self.session = uuid.uuid4().hex
        self.lock = threading.RLock()
        self.requests = queue.Queue()
        self.data = None
        self.last = self.due = self.deadline = 0
        self.pending = None
        self.error = ''
        self.segment = None
        self.closed = False

    def observe(self, data):
        if self.closed or self.offline or not data.get('grid'):
            return
        with self.lock:
            now = time.monotonic()
            segment = data.get('segment', 0)
            if self.data and segment != self.segment:
                if self.pending:
                    self.finish(self.pending, None, '定位已重置')
                self.checkpoint('定位重置前', False)
                self.session = uuid.uuid4().hex
                self.parent = None
                self.due = 0
            self.data, self.last, self.segment = data, now, segment
            if self.pending and now > self.deadline:
                self.finish(self.pending, None, '续建数据超时')
            if now >= self.due:
                self.checkpoint('每分钟记录' if self.due else '首帧', True)
                self.due = now + 60

    def checkpoint(self, name, graph):
        try:
            self.save('automatic', name, '', graph)
        except Exception as exc:
            self.error = f'自动保存失败：{exc}'
            print(self.error, flush=True)

    def save(self, kind, name='', memo='', graph=True):
        with self.lock:
            if self.offline or self.closed or not self.data:
                raise ValueError('当前没有实时地图')
            if kind == 'manual' and time.monotonic()-self.last > 5:
                raise ValueError('实时数据已中断，无法保存新版本')
            want = graph and bool(self.data['frame']['path']) and not self.pending
            key = self.lib.save(self.session, self.parent, self.data, kind, name, memo, 'view')
            self.error = ''
            if want:
                self.pending = key
                self.deadline = time.monotonic()+90
                self.requests.put((key, self.segment))
            return key

    def finish(self, key, files, reason=''):
        with self.lock:
            if self.pending != key:
                return
            try:
                if files:
                    self.lib.attach(key, files)
                else:
                    self.error = f'#{key} 已存快照，{reason or "位姿图不可用"}'
            except Exception as exc:
                self.error = f'#{key} 已存快照，续建数据保存失败：{exc}'
            finally:
                self.pending = None

    def close(self):
        with self.lock:
            if self.data and not self.closed:
                self.checkpoint('场次结束 · 最后收到的画面', False)
            self.closed = True

    def api(self, path, data=None):
        url = urlsplit(path)
        if data is None:
            if url.path == '/versions':
                return dict(self.lib.listing(), pending=self.pending, error=self.error)
            if url.path == '/version':
                return self.lib.get(int(parse_qs(url.query)['id'][0]))
        elif url.path == '/save':
            key = self.save('manual', data.get('name', ''), data.get('memo', ''))
            return dict(id=key, pending=key == self.pending)
        elif url.path == '/edit':
            self.lib.edit(int(data['id']), data['name'])
            return {}
        raise ValueError('未知存档操作')
