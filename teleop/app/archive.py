"""Laptop-only map history. SQLite transactions cover both snapshots and chunk references."""
import hashlib
import json
import sqlite3
import shutil
import threading
import uuid
import zlib
from contextlib import closing
from datetime import datetime
from pathlib import Path

CHUNK = 256 * 1024


def uid():
    return uuid.uuid4().hex


def encode(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False).encode()


class Library:
    def __init__(self, root):
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.db = self.root / "index.sqlite"
        with closing(self.open()) as db:
            db.executescript(
                """
                PRAGMA journal_mode=WAL;
                CREATE TABLE IF NOT EXISTS chunks(key TEXT PRIMARY KEY, payload BLOB NOT NULL);
                CREATE TABLE IF NOT EXISTS versions(
                  id INTEGER PRIMARY KEY, session TEXT, parent INTEGER, name TEXT,
                  memo TEXT, stamp TEXT, kind TEXT, full INTEGER, manifest TEXT, hidden INTEGER DEFAULT 0);
            """
            )

    def open(self):
        db = sqlite3.connect(self.db, timeout=10)
        db.row_factory = sqlite3.Row
        return db

    @staticmethod
    def store(db, raw):
        keys = []
        for pos in range(0, len(raw), CHUNK):
            block = raw[pos : pos + CHUNK]
            digest = hashlib.sha256(block).hexdigest()
            keys.append(digest)
            if not db.execute("SELECT 1 FROM chunks WHERE key=?", (digest,)).fetchone():
                db.execute(
                    "INSERT INTO chunks VALUES (?,?)", (digest, zlib.compress(block, 4))
                )
        return keys

    def save(self, session, parent, frame, kind, name="", memo="", graph=None):
        if not frame.get("grid"):
            raise ValueError("还没有地图")
        stamp = datetime.now().strftime("%Y-%m-%d %H:%M")
        label = str(name).strip()[:100] or ("手动保存" if kind == "manual" else "自动记录")
        meta = dict(frame)
        fields = {
            k: encode(meta.pop(k)) for k in ("path", "cells", "green") if k in meta
        }
        fields["meta"] = encode(meta)
        if graph:
            fields["graph"] = graph
        with self.lock, closing(self.open()) as db, db:
            manifest = {k: self.store(db, v) for k, v in fields.items()}
            return db.execute(
                """INSERT INTO versions
                (session,parent,name,memo,stamp,kind,full,manifest)
                VALUES (?,?,?,?,?,?,?,?)""",
                (
                    session,
                    parent,
                    label,
                    str(memo)[:500],
                    stamp,
                    kind,
                    int(bool(graph)),
                    json.dumps(manifest),
                ),
            ).lastrowid

    def listing(self):
        with closing(self.open()) as db:
            rows = db.execute(
                """SELECT id,session,parent,name,memo,stamp,kind,full
                FROM versions WHERE hidden=0 ORDER BY id DESC"""
            )
            return dict(
                available=shutil.disk_usage(self.root).free,
                items=[dict(r) for r in rows],
                size=sum(
                    f.stat().st_size
                    for f in self.root.glob("index.sqlite*")
                    if f.is_file()
                ),
            )

    def get(self, key, graph=False):
        with closing(self.open()) as db:
            row = db.execute(
                "SELECT manifest FROM versions WHERE id=? AND hidden=0", (int(key),)
            ).fetchone()
            if not row:
                raise ValueError("没有该版本")
            manifest = json.loads(row[0])

            def load(name):
                blocks = []
                for digest in manifest.get(name, []):
                    raw = zlib.decompress(
                        db.execute(
                            "SELECT payload FROM chunks WHERE key=?", (digest,)
                        ).fetchone()[0]
                    )
                    if hashlib.sha256(raw).hexdigest() != digest:
                        raise ValueError("存档校验失败")
                    blocks.append(raw)
                return b"".join(blocks)

            if graph:
                return load("graph")
            frame = json.loads(load("meta"))
            frame.update(
                {
                    k: json.loads(load(k))
                    for k in ("path", "cells", "green")
                    if k in manifest
                }
            )
            return frame

    def edit(self, key, name=None):
        with self.lock, closing(self.open()) as db, db:
            if name is None:
                db.execute("UPDATE versions SET hidden=1 WHERE id=?", (int(key),))
            elif str(name).strip():
                db.execute(
                    "UPDATE versions SET name=? WHERE id=?",
                    (str(name).strip()[:100], int(key)),
                )
            else:
                raise ValueError("请输入名称")
