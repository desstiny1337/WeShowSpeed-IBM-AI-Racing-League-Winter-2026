"""python -m ws_pilot.learn.test_es  (mock functions only, no TORCS)"""
import json
import os
import shutil
import tempfile
import unittest

import numpy as np

from dataclasses import asdict

from ws_pilot.expert.map_driver import BOUNDS as MBOUNDS, MapParams
from ws_pilot.learn import fitness as F
from ws_pilot.learn import map_space as MS
from ws_pilot.learn.es import ES, optimize, centered_ranks
from ws_pilot.learn.es_run import main as es_main


def sphere(x):
    return float(np.sum((np.asarray(x) - 0.3) ** 2))


def rosen(x):
    z = 4.0 * np.asarray(x) - 2.0
    return float(np.sum(100.0 * (z[1:] - z[:-1] ** 2) ** 2 + (1 - z[:-1]) ** 2))


def make_fit(fn):
    return lambda thetas, variant: [fn(t) for t in thetas]


def run(fn, gens, ck, seed=0, **kw):
    es = ES(np.full(15, 0.8), pairs=12, sigma=0.15, lr=0.05, seed=seed)
    return es, optimize(es, make_fit(fn), gens, ck, elite_every=5, **kw)


class T(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)

    def test_ranks(self):
        self.assertTrue(np.allclose(centered_ranks([3, 1, 2]), [0.5, -0.5, 0.0]))

    def test_sphere_converges(self):
        _, ck = run(sphere, 120, os.path.join(self.d, "a.json"))
        self.assertLess(ck["best_score"], 1e-2 * ck["base_score"])

    def test_rosenbrock_improves(self):
        _, ck = run(rosen, 200, os.path.join(self.d, "b.json"))
        self.assertLess(ck["best_score"], 0.3 * ck["base_score"])

    def test_deterministic(self):
        _, c1 = run(sphere, 20, os.path.join(self.d, "c1.json"), seed=5)
        _, c2 = run(sphere, 20, os.path.join(self.d, "c2.json"), seed=5)
        self.assertEqual(c1["best_theta"], c2["best_theta"])
        _, c3 = run(sphere, 20, os.path.join(self.d, "c3.json"), seed=6)
        self.assertNotEqual(c1["best_theta"], c3["best_theta"])

    def test_resume(self):
        _, full = run(sphere, 20, os.path.join(self.d, "f.json"), seed=3)
        p = os.path.join(self.d, "r.json")
        run(sphere, 9, p, seed=3)            # "killed" after 9 generations
        es, part = run(sphere, 20, p, seed=3)  # fresh process, resumes
        self.assertEqual(es.gen, 20)
        self.assertEqual(full["best_theta"], part["best_theta"])
        self.assertEqual(full["es"]["mean"], part["es"]["mean"])

    def test_mock_es_run_resume_heldout(self):
        cfg = os.path.join(self.d, "c.json")
        with open(cfg, "w") as f:
            json.dump({"tag": "t", "backend": "mock", "pairs": 4, "generations": 6, "elite_every": 3,
                       "run_dir": os.path.join(self.d, "run"), "models_dir": os.path.join(self.d, "m"),
                       "tune": ["mu", "df", "a_brake", "k_pos", "look_t"]}, f)
        o1 = es_main(["--config", cfg, "--generations", "3"])
        o2 = es_main(["--config", cfg, "--heldout"])
        self.assertEqual(o2["generations_done"], 6)
        self.assertLessEqual(o2["best_score"], o1["best_score"] + 1e-12)
        self.assertIn("eroad", o2["heldout"])
        es_main(["--config", cfg, "--heldout"])  # second held-out request is refused, no crash
        with open(os.path.join(self.d, "m", "heldout.json")) as f:
            self.assertEqual(sorted(json.load(f)), sorted(F.HELD_OUT))

    def test_map_mock_es_run(self):
        """driver "map": candidates carry map_overrides, expert base params are fixed, best.json has both."""
        cfg = os.path.join(self.d, "cm.json")
        with open(cfg, "w") as f:
            json.dump({"tag": "tm", "backend": "mock", "driver": "map", "pairs": 4, "generations": 5, "elite_every": 3,
                       "base_params": "ws_pilot/models/es_full2_best.json", "train": {"corkscrew": 2.0, "aalborg": 1.0},
                       "t_ref": {"corkscrew": 80.0, "aalborg": 77.0}, "heldout": ["eroad"],
                       "run_dir": os.path.join(self.d, "runm"), "models_dir": os.path.join(self.d, "mm")}, f)
        o = es_main(["--config", cfg, "--heldout"])
        self.assertEqual(o["driver"], "map")
        self.assertEqual(o["names"], MS.TUNE)
        self.assertIn("mu", o["map_overrides"])
        self.assertIn("k_pos", o["overrides"])          # expert params from es_full2_best.json, untouched
        self.assertLessEqual(o["best_score"], o["base_score"] + 1e-12)
        for k, v in o["map_overrides"].items():
            self.assertTrue(MBOUNDS[k][0] <= v <= MBOUNDS[k][1])
        with open(os.path.join(self.d, "runm", "evals.jsonl")) as f:
            self.assertGreater(len(f.readlines()), 5)

    def test_map_space(self):
        th = MS.default_theta(MS.TUNE)
        self.assertTrue(np.all(th >= 0) and np.all(th <= 1), th)
        ov = MS.theta_to_overrides(th, MS.TUNE)       # round trip: defaults come back
        d = asdict(MapParams())
        for k in MS.TUNE:
            self.assertAlmostEqual(ov[k], d[k], places=9)
        self.assertTrue(MS.needs_rebuild({"mu": 2.0}))
        self.assertFalse(MS.needs_rebuild({"look_t": 0.4}))

    def test_line_rebuild_matches_file(self):
        """default offline params -> in-memory table identical to the committed v1 file; twice -> identical (determinism)."""
        from ws_pilot.expert.map_driver import load_line
        from ws_pilot.track.make_line import build_for
        f = load_line("g-track-2")
        if f is None:
            self.skipTest("no v1 table")
        a, b = (json.loads(json.dumps(build_for("g-track-2"))) for _ in range(2))
        for k in ("e", "v", "k", "cx", "cy", "hd"):
            self.assertEqual(a[k], f[k])
            self.assertEqual(a[k], b[k])
        c = build_for("g-track-2", {"mu": 1.8, "margin_wall": 2.5})
        self.assertNotEqual(c["v"], f["v"])

    def test_episode_cost(self):
        ok = {"status": "done", "laps_done": 3, "lap_times": [90, 80, 80], "damage": 0, "outs": 0, "max_abs_trackPos": 0.5}
        bad = dict(ok, status="max_steps", laps_done=1, lap_times=[90])
        self.assertAlmostEqual(F.episode_cost(ok, 3, 80.0), 1.0)
        self.assertGreater(F.episode_cost(bad, 3, 80.0), 5.0)
        self.assertGreater(F.episode_cost(dict(ok, damage=100), 3, 80.0), 1.1)

    def test_defaults_in_bounds(self):
        th = F.default_theta(F.tunable_names())
        self.assertTrue(np.all(th >= 0) and np.all(th <= 1), th)

    # ---- per-track mode (C09, mock backend) ----
    def _pt_cfg(self, **kw):
        cfg = {"tag": "tp", "backend": "mock", "pairs": 4, "generations": 4, "elite_every": 2, "parallel": 2,
               "tune": ["mu", "df", "brake_scale", "look_t", "k_e", "v_scale"], "start": "ws_pilot/models/es_map_best.json",
               "run_dir": os.path.join(self.d, "run"), "models_dir": os.path.join(self.d, "pt"), "tracks": ["corkscrew", "aalborg"]}
        cfg.update(kw)
        p = os.path.join(self.d, "pt.json")
        with open(p, "w") as f:
            json.dump(cfg, f)
        return p

    def test_pertrack_cost(self):
        ref = {"l1": 90.0, "rest": 80.0}
        ok = {"status": "done", "laps_done": 3, "lap_times": [90, 80, 80], "damage": 0, "outs": 0, "max_abs_trackPos": 0.5}
        self.assertAlmostEqual(F.episode_cost_pertrack(ok, 3, ref), 1.0)
        c1 = F.episode_cost_pertrack(dict(ok, lap_times=[80, 80, 80]), 3, ref)      # faster start: weight 2/3 of the time term
        self.assertAlmostEqual(c1, 1.0 - (2.0 / 3.0) * 10.0 / 90.0, places=6)
        self.assertGreater(F.episode_cost_pertrack(dict(ok, lap_times=[90, 78, 82]), 3, ref), 1.0 - 1e-9 + 0.03 * 0)  # spread 4 s
        sp_only = F.episode_cost_pertrack(dict(ok, lap_times=[90, 78, 82]), 3, ref) - F.episode_cost_pertrack(ok, 3, ref)
        self.assertGreater(sp_only, 0.1)                                         # mean equal, spread penalised
        self.assertGreater(F.episode_cost_pertrack(dict(ok, status="max_steps", lap_times=[90]), 3, ref), 5.0)
        self.assertGreater(F.episode_cost_pertrack(dict(ok, damage=50), 3, ref), 1.2)
        self.assertGreater(F.episode_cost_pertrack(dict(ok, outs=1), 3, ref), 1.9)

    def test_tune_auto_picks_new_bounds(self):
        import ws_pilot.learn.map_space as ms
        self.assertEqual(ms.tunable_names("auto"), ms.TUNE + ms.new_bounds_keys())
        self.assertEqual(ms.tunable_names("all"), list(MBOUNDS))
        old = dict(MBOUNDS)
        try:
            MBOUNDS["start_boost"] = (0.0, 1.0)             # a parameter the racing engineer might add later
            self.assertIn("start_boost", ms.tunable_names("auto"))
        finally:
            MBOUNDS.clear()
            MBOUNDS.update(old)

    def test_pertrack_run_and_loader(self):
        from ws_pilot.learn import es_pertrack as EP
        from ws_pilot.learn import track_params as TP
        cfg = self._pt_cfg()
        res = EP.main(["--config", cfg])
        self.assertEqual(sorted(res), ["aalborg", "corkscrew"])
        md = os.path.join(self.d, "pt")
        with open(os.path.join(md, "_summary.json")) as f:
            sm = json.load(f)
        self.assertEqual(sorted(sm), ["aalborg", "corkscrew"])
        for tr, r in res.items():
            val = r["accepted"]
            f_acc, f_rej = os.path.join(md, tr + ".json"), os.path.join(md, "rejected", tr + ".json")
            self.assertEqual((os.path.exists(f_acc), os.path.exists(f_rej)), (val, not val))
            self.assertTrue(r["lap_times_best"] and r["lap_times_start"])
        acc = [t for t, r in res.items() if r["accepted"]]
        self.assertTrue(acc, "mock optimum is reachable: at least one track must be accepted")
        got = TP.resolve(acc[0], per_track_dir=md)
        self.assertEqual(got["source"], "per-track")
        self.assertIn("mu", got["map_overrides"])
        self.assertIn("k_pos", got["overrides"])                    # expert base params kept
        for k, v in got["map_overrides"].items():
            self.assertTrue(MBOUNDS[k][0] <= v <= MBOUNDS[k][1])
        gen = TP.resolve("nonexistent-track", per_track_dir=md)     # no file -> general es_map_best.json
        self.assertEqual(gen["source"], "general")
        self.assertTrue(gen["path"].endswith("es_map_best.json"))
        self.assertEqual(TP.resolve(acc[0], per_track_dir=md, use_per_track=False)["source"], "general")

    def test_pertrack_resume_deterministic_and_rejects_laps(self):
        from ws_pilot.learn import es_pertrack as EP
        cfg = self._pt_cfg(tracks=["aalborg"], parallel=1)
        r1 = EP.main(["--config", cfg, "--generations", "2"])
        r2 = EP.main(["--config", cfg])                              # resumes the checkpoint, runs to 4
        self.assertEqual(r2["aalborg"]["generations_done"], 4)
        d1 = self.d + "_b"
        try:
            cfg2 = self._pt_cfg(tracks=["aalborg"], parallel=1, run_dir=os.path.join(d1, "run"), models_dir=os.path.join(d1, "pt"))
            r3 = EP.main(["--config", cfg2])
            self.assertEqual(r3["aalborg"]["score"], r2["aalborg"]["score"])      # same seed -> same result
        finally:
            shutil.rmtree(d1, ignore_errors=True)
        with self.assertRaises(SystemExit):
            EP.main(["--config", self._pt_cfg(laps=2)])

    def test_pertrack_validation_rejects_worse(self):
        """a 'best' that is worse than the start (or crashes) must not replace the general vector."""
        from ws_pilot.learn import es_pertrack as EP
        from ws_pilot.learn.backends import Evaluator, MockBackend
        names = ["mu", "df", "look_t"]
        ev = Evaluator(MockBackend(), names, {"aalborg": 1.0}, 3, {}, dict(F.PERTRACK_PENALTY), 0.01, 30000, None, "map", {},
                       fit=dict(F.PERTRACK_FIT))
        th0 = MS.default_theta(names)
        ev.calibrate(th0)
        worse = np.where(th0 < 0.5, 1.0, 0.0)             # far side of the cube: farther from the mock optimum
        v = EP.validate(ev, "aalborg", worse, th0, {"variants": [1, 2], "repeats": 1, "min_gain": 0.003,
                                                    "max_extra_damage": 5.0, "det_tol_s": 0.05})
        self.assertFalse(v["accepted"])
        self.assertTrue(v["det_ok"])                                  # mock is deterministic
        same = EP.validate(ev, "aalborg", th0, th0, {"variants": [1], "repeats": 1, "min_gain": 0.003,
                                                     "max_extra_damage": 5.0, "det_tol_s": 0.05})
        self.assertFalse(same["accepted"])                            # no gain -> no per-track file


if __name__ == "__main__":
    unittest.main()
