"""Who called (R19 b): the faces of the people who call Mochi, kept on disk across calls, brain restarts and reboots,
and the answer at each look whether the face is a remembered caller or someone new.

There is no enrolment step. Every name-call look that embeds the caller's face (namecall_look.py, facefind
want_embedding(1)) hands that one 512-d ArcFace embedding to CallerFaces.observe(), which

1. scores it (cosine) against the face centroid of every person in the store;
2. best score >= MATCH_COS: "same", the sample joins that person and the centroid is recomputed;
   otherwise "new": a new person is created from this one sample;
3. returns person id, "same"/"new", the best score (and the runner-up) and whether the person is the owner candidate.

The owner candidate is the first person this store ever created (the duck's first caller), or the enrolled owner
(pet/identity enrol_face, kind 'owner') when there is one. No name is invented: persons are p<id>.

Store: pet/identity/memory.py FamiliarityMemory (SQLite, numpy only at import; sklearn is imported only inside
consolidate(), so the online path here is cheap on the A7Z: a few hundred dot products and one small INSERT per look).
The samples are written assigned to their person, so pet/identity's nightly consolidate() (clustering, fragment merge,
per-person cap of 200 vectors) can run on a copy on the Mac and the online match follows its merges through resolve().

Threshold MATCH_COS 0.40 is pet/identity's face value: whois.CUES["face"].match_cos 0.40 (cosine at which same and
different are equally likely) and memory.MemoryConfig.single_cos["face"] 0.40, from the buffalo_sc bench
(pet/identity/README.md, 2026-10-26: own augmented copies >= 0.92, different people <= 0.22). It is not tuned on
faces seen from the robot's low camera.

Path: DEFAULT_PATH (~/duck-state/caller_faces.sqlite, the duck user's home, so it survives a reboot unlike /tmp),
overridden by $NAMECALL_FACES_DB or the path argument.
"""
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
for p in (HERE, ROOT):
    if p not in sys.path:
        sys.path.insert(0, p)

MATCH_COS = 0.40
DEFAULT_PATH = os.path.expanduser("~/duck-state/caller_faces.sqlite")
TAG = "namecall"

META = """CREATE TABLE IF NOT EXISTS namecall_meta (key TEXT PRIMARY KEY, value TEXT NOT NULL);"""


def store_path(path=None):
    return path or os.environ.get("NAMECALL_FACES_DB") or DEFAULT_PATH


class CallerFaces:
    def __init__(self, path=None, match_cos=MATCH_COS):
        from pet.identity.memory import FamiliarityMemory
        self.path = store_path(path)
        self.mem = FamiliarityMemory(self.path)
        self.mem.db.executescript(META)
        self.match_cos = float(match_cos)

    def close(self):
        self.mem.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _meta(self, key):
        row = self.mem.db.execute("SELECT value FROM namecall_meta WHERE key=?", (key,)).fetchone()
        return row[0] if row else None

    def owner_candidate(self):
        """The enrolled owner if any, else the first person this store created (followed through merges), else None."""
        oid = self.mem.owner_id()
        if oid is not None:
            return oid
        v = self._meta("owner_candidate")
        return None if v is None else self.mem.resolve(int(v))

    def people(self):
        return [p["id"] for p in self.mem.persons()]

    def scores(self, vector):
        v = np.asarray(vector, np.float32)
        v = v / (np.linalg.norm(v) + 1e-12)
        return v, {pid: float(c @ v) for pid, c in self.mem.centroids("face").items()}

    def observe(self, t, vector, quality=1.0):
        """One look's face embedding -> dict(person, match 'same'|'new', score, second, owner_candidate, people).
        score is the best cosine to a stored person (None for the first face ever)."""
        v, sc = self.scores(vector)
        ranked = sorted(sc.items(), key=lambda kv: -kv[1])
        best = ranked[0] if ranked else (None, None)
        second = ranked[1][1] if len(ranked) > 1 else None
        db = self.mem.db
        if best[0] is not None and best[1] >= self.match_cos:
            pid, match = self.mem.resolve(best[0]), "same"
        else:
            pid, match = self.mem._new_person(float(t)), "new"
            if self._meta("owner_candidate") is None:
                db.execute("INSERT INTO namecall_meta(key, value) VALUES ('owner_candidate', ?)", (str(pid),))
        sid = db.execute("INSERT INTO samples(t, modality, vector, quality, provisional_id, track) "
                         "VALUES (?, 'face', ?, ?, ?, ?)",
                         (float(t), v.astype(np.float32).tobytes(), float(quality), f"{TAG}:{match}",
                          f"{TAG}:{float(t):.3f}")).lastrowid
        self.mem._assign([sid], pid)
        self.mem._update_centroid(pid, "face")
        db.commit()
        owner = self.owner_candidate()
        return dict(person=pid, name=f"p{pid}", match=match,
                    score=None if best[1] is None else round(best[1], 4),
                    second=None if second is None else round(second, 4),
                    match_cos=self.match_cos, owner_candidate=(pid == owner), people=len(self.people()),
                    store=self.path)


def observe_once(vector, t=None, path=None, match_cos=MATCH_COS, quality=1.0):
    """Open the store, observe one face, close (one look = one process on the A7Z)."""
    with CallerFaces(path, match_cos) as cf:
        return cf.observe(time.time() if t is None else t, vector, quality)
