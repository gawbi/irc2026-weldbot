"""scripts/remote_act/eval_offline.py, make_val_split.py, demo_report.py, average_checkpoints.py (11-13)."""
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "scripts/remote_act"))
torch = pytest.importorskip("torch")
import eval_offline as E  # noqa: E402


def _images(seed=0):
    g = torch.Generator().manual_seed(seed)
    return {"top": torch.rand(1, 3, 480, 640, generator=g), "wrist": torch.rand(1, 3, 720, 1280, generator=g)}


def test_every_condition_keeps_shape_and_range():
    im = _images()
    for suite in E.SUITES.values():
        assert set(suite) <= set(E.CONDITIONS)
    for name, fn in E.CONDITIONS.items():
        out = fn({k: v.clone() for k, v in im.items()}, 3)
        for k in im:
            assert out[k].shape == im[k].shape, name
            assert out[k].dtype == torch.float32, name
            assert float(out[k].min()) >= 0.0 and float(out[k].max()) <= 1.0, name


def test_conditions_touch_only_the_camera_they_name():
    im = _images(1)
    for name in ("light_right", "patch", "strip", "top_black", "shift_x+10", "shift_y+30"):
        out = E.CONDITIONS[name]({k: v.clone() for k, v in im.items()}, 0)
        assert torch.equal(out["wrist"], im["wrist"]), name
        assert not torch.equal(out["top"], im["top"]), name
    out = E.CONDITIONS["wrist_black"]({k: v.clone() for k, v in im.items()}, 0)
    assert torch.equal(out["top"], im["top"]) and float(out["wrist"].abs().sum()) == 0.0


def test_shift_moves_content_by_the_given_pixels():
    v = torch.zeros(1, 3, 480, 640)
    v[..., 100, 200] = 1.0
    out = E._shift(10, 30)(v, "top", 0)
    assert float(out[0, 0, 130, 210]) == 1.0 and float(out[0, 0, 100, 200]) == 0.0


def test_noise_is_the_same_for_the_same_sample_index():
    im = _images(2)
    a = E.CONDITIONS["noise"]({k: v.clone() for k, v in im.items()}, 5)["top"]
    b = E.CONDITIONS["noise"]({k: v.clone() for k, v in im.items()}, 5)["top"]
    c = E.CONDITIONS["noise"]({k: v.clone() for k, v in im.items()}, 6)["top"]
    assert torch.equal(a, b) and not torch.equal(a, c)


def test_resolve_episodes_maps_source_numbers_through_trim_report(tmp_path):
    split = tmp_path / "split.json"
    split.write_text(json.dumps({"splits": {"pos1": {"val": [0, 5, 9], "train": [1, 2]}}}))
    raw = tmp_path / "raw"
    (raw / "meta").mkdir(parents=True)
    assert E.resolve_episodes(raw, split, "pos1", "val") == [0, 5, 9]
    cut = tmp_path / "cut"
    (cut / "meta").mkdir(parents=True)
    # 원본 3번·5번이 빠진 _cut: 원본 9번은 7번째(0부터)
    (cut / "meta/trim_report.json").write_text(json.dumps({"source_episode_of": [0, 1, 2, 4, 6, 7, 8, 9]}))
    assert E.resolve_episodes(cut, split, "pos1", "val") == [0, 7]


def test_replan_uses_the_first_n_actions_of_each_chunk():
    T, H = 12, 6
    P = np.zeros((T, H, 1))
    for t in range(T):
        P[t, :, 0] = t * 10 + np.arange(H)        # 예측 시각 t, 묶음 안 순서 k → t*10 + k
    assert E.replan_actions(P, 3)[:, 0].tolist() == [0, 1, 2, 30, 31, 32, 60, 61, 62, 90, 91, 92]
    assert E.replan_actions(P, 1)[:, 0].tolist() == [t * 10 for t in range(T)]


def test_ensemble_matches_lerobot_temporal_ensembler():
    from lerobot.policies.act.modeling_act import ACTTemporalEnsembler
    rng = np.random.default_rng(0)
    T, H, D, coeff = 25, 8, 3, 0.01
    P = rng.normal(size=(T, H, D)).astype(np.float32)
    ens = ACTTemporalEnsembler(coeff, H)
    online = np.stack([ens.update(torch.from_numpy(P[t])[None])[0].numpy() for t in range(T)])
    assert np.allclose(E.ensemble_actions(P, coeff), online, atol=1e-5)


def test_val_split_one_per_position_and_interior_holdout(tmp_path, monkeypatch):
    import make_val_split as M
    pts, ep = {}, 0
    for y in (285, 317):
        for x in (351, 376, 401, 426):
            for _ in range(4 if x == 401 and y == 285 else 5):
                pts[str(ep)] = {"right": [x + 0.5 * (ep % 3), y + 0.3 * (ep % 2)], "left": [x - 227, y]}
                ep += 1
    d = tmp_path / "datasets/real_x_mark/meta"
    d.mkdir(parents=True)
    (d / "trim_report.json").write_text(json.dumps({"source_episode_of": list(range(ep)), "seam": {"per_episode": pts}}))
    monkeypatch.setattr(M, "ROOT", tmp_path)
    monkeypatch.setattr(sys, "argv", ["make_val_split.py", "real_x"])
    M.main()
    out = json.loads((tmp_path / "config/splits/real_x.json").read_text())
    pos, s = out["positions"], out["splits"]
    assert len(pos) == 8 and sum(len(p["episodes"]) for p in pos) == ep
    assert len(s["pos1"]["val"]) == 8 and all(sum(v in p["episodes"] for v in s["pos1"]["val"]) == 1 for p in pos)
    assert not set(s["pos1"]["val"]) & set(s["pos1"]["train"]) and len(s["pos1"]["train"]) == ep - 8
    held = s["lpo"]["val_unseen"]
    assert s["lpo"]["held_position"][0] == pytest.approx(401.5, abs=1.5) and len(held) == 4   # 가운데 열, 에피소드 가장 적은 자리
    assert set(s["lpo"]["val_seen"]) <= set(s["pos1"]["val"]) and len(s["lpo"]["val_seen"]) == 7
    assert not (set(held) | set(s["lpo"]["val_seen"])) & set(s["lpo"]["train"])


def test_demo_report_presses_ignore_blips_and_merge_short_gaps():
    import demo_report as R
    fps = 30
    seq = lambda *parts: [g for sec, g in parts for _ in range(round(sec * fps))]  # noqa: E731
    keep, blips = R.presses(seq((5, 60), (0.5, 0), (2, 60), (10, 0), (0.2, 60), (6, 0), (3, 60)), fps)
    assert len(keep) == 1 and keep[0][0] == pytest.approx(7.5, abs=0.05) and keep[0][1] == pytest.approx(23.7, abs=0.05)
    assert len(blips) == 1 and blips[0][1] == pytest.approx(0.5, abs=0.05)
    assert R.expected_presses("real_tplate_v4_mark") == 1 and R.expected_presses("real_corner3_v4") == 2


def test_average_checkpoints_means_floats_and_refuses_mixed_runs(tmp_path):
    from safetensors.torch import load_file, save_file
    dirs = []
    for i, run in enumerate(("runA", "runA", "runB")):
        d = tmp_path / f"c{i}"
        d.mkdir()
        save_file({"w": torch.full((2, 2), float(i + 1)), "steps": torch.tensor([i + 10])}, str(d / "model.safetensors"),
                  metadata={"format": "pt"})
        (d / "train_config.json").write_text(json.dumps({"output_dir": run}))
        (d / "config.json").write_text("{}")
        dirs.append(d)
    script = str(ROOT / "scripts/average_checkpoints.py")
    out = tmp_path / "avg"
    r = subprocess.run([sys.executable, script, str(out), str(dirs[0]), str(dirs[1])], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    sd = load_file(str(out / "model.safetensors"))
    assert torch.allclose(sd["w"], torch.full((2, 2), 1.5)) and sd["steps"].tolist() == [11]
    assert (out / "config.json").exists() and (out / "averaged_from.json").exists()
    r = subprocess.run([sys.executable, script, str(tmp_path / "bad"), str(dirs[0]), str(dirs[2])], capture_output=True, text=True)
    assert r.returncode != 0 and not (tmp_path / "bad").exists()
