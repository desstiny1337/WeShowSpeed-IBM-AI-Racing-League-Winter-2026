"""Per-track MapDriver parameter vectors (C09). stdlib only, Python 3.9.

resolve(track) -> {"overrides", "map_overrides", "source", "path"}: models/es_map_per_track/<track>.json if present, else the
general vector (models/es_map_best.json by default). Files have the layout of es_run best.json (keys overrides / map_overrides).
"""
import json
import os

MODELS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "models")
PER_TRACK_DIR = os.path.join(MODELS, "es_map_per_track")
GENERAL = os.path.join(MODELS, "es_map_best.json")


def _load(path):
    with open(path, "r", encoding="utf-8") as f:
        pj = json.load(f)
    return dict(pj.get("overrides") or {}), dict(pj.get("map_overrides") or {})


def track_file(track, per_track_dir=None):
    return os.path.join(per_track_dir or PER_TRACK_DIR, "%s.json" % track)


def resolve(track, general=None, per_track_dir=None, use_per_track=True):
    """Per-track file by track name, else `general` json (default es_map_best.json), else empty overrides."""
    p = track_file(track, per_track_dir)
    if use_per_track and os.path.isfile(p):
        ov, mov = _load(p)
        return {"overrides": ov, "map_overrides": mov, "source": "per-track", "path": p}
    g = general or GENERAL
    if g and os.path.isfile(g):
        ov, mov = _load(g)
        return {"overrides": ov, "map_overrides": mov, "source": "general", "path": g}
    return {"overrides": {}, "map_overrides": {}, "source": "defaults", "path": None}
