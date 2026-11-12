"""Copy a LeRobot dataset, cutting each episode shortly after the laser is switched off.

    .venv/bin/python scripts/trim_episodes.py real_tplate_v1 [real_tplate_v1_cut] [--after 1.0] [--replace]

Why (11-11): every T-plate demo ends with "laser off -> walk back to the home pose -> idle 5-8 s with
the wrist yawed ~80 deg". The home pose at the end looks like the start pose, so at the start of a
rollout the policy sometimes plays the ending (jumps to the yawed home pose) instead of starting the
seam. Cutting the return and the idle removes that ambiguity; the rollout script walks the arm home
after the policy anyway.

Cut point per episode: last frame where the leader gripper (action[6]) is below --closed (laser
button pressed) + --after seconds. Episodes where the laser never switched on are copied whole and
dropped, as are episodes with less than --min-laser-s of laser-on time (aborted or failed demos), so
the operator can just record and leave the clean-up to this script (11-11 request). The kept/dropped
list goes to <target>/meta/trim_report.json. Video frames are decoded from the source and re-encoded
(streaming), so the source dataset is not touched.
"""
import argparse
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
DEFAULT_KEYS = {"index", "frame_index", "episode_index", "timestamp", "task_index"}


def cut_points(src, closed, after_s):
    import glob
    import pandas as pd
    files = sorted(glob.glob(str(src.root / "data/*/*.parquet")))
    data = pd.concat([pd.read_parquet(f, columns=["episode_index", "frame_index", "action"]) for f in files])
    cuts = {}
    for ep, g in data.groupby("episode_index"):
        a = np.stack(g.sort_values("frame_index")["action"].values)
        on = np.flatnonzero(a[:, 6] < closed)
        cuts[int(ep)] = (min(len(a), int(on[-1]) + 1 + round(after_s * src.fps)) if len(on) else len(a), len(a),
                         len(on) / src.fps)
    return cuts


def blocking_encoder():
    """Offline conversion must not lose frames. lerobot 0.6's streaming encoder drops a frame when its
    queue is full (fine while recording live, 11-12: 6 parallel trims dropped 1-26 frames per episode,
    shifting every later video frame against its state/action). Here the feed waits instead."""
    import queue
    from lerobot.datasets.video_utils import StreamingVideoEncoder
    original = StreamingVideoEncoder.feed_frame

    def feed_frame(self, video_key, image):
        if not self._episode_active:
            return original(self, video_key, image)
        q, thread = self._frame_queues[video_key], self._threads[video_key]
        frame = image.copy()
        while thread.is_alive():
            try:
                q.put(frame, timeout=1.0)
                return
            except queue.Full:
                continue
        return original(self, video_key, image)  # encoder thread died: raises with its error

    StreamingVideoEncoder.feed_frame = feed_frame


def check_frame_counts(root):
    """Every video file must hold exactly the frames its episodes claim; returns [(key, file, short), ...]."""
    import av
    import pandas as pd
    E = pd.concat(pd.read_parquet(f) for f in sorted(Path(root).glob("meta/episodes/*/*.parquet")))
    bad = []
    for key in [c.removeprefix("videos/").removesuffix("/chunk_index") for c in E.columns
                if c.startswith("videos/") and c.endswith("/chunk_index")]:
        for (c, f), g in E.groupby([f"videos/{key}/chunk_index", f"videos/{key}/file_index"]):
            path = Path(root) / f"videos/{key}/chunk-{c:03d}/file-{f:03d}.mp4"
            with av.open(str(path)) as ct:
                n = ct.streams.video[0].frames
            if n != int(g["length"].sum()):
                bad.append((key, path.name, int(g["length"].sum()) - n))
    return bad


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("source", help="datasets/<source>")
    ap.add_argument("target", nargs="?", help="datasets/<target> (기본 <source>_cut)")
    ap.add_argument("--after", type=float, default=1.0, help="레이저 끈 뒤 남길 시간(s)")
    ap.add_argument("--closed", type=float, default=17.0, help="리더 그리퍼(%%)가 이보다 작으면 레이저 버튼 눌림")
    ap.add_argument("--min-laser-s", type=float, default=3.0, help="레이저를 켠 시간이 이보다 짧은 에피소드는 뺌")
    ap.add_argument("--replace", action="store_true", help="target이 있으면 숨김 폴더로 옮기고 새로 만듦")
    ap.add_argument("--seam-marker", action="store_true", help="상단 영상에 용접선 양 끝 표시(A, weldbot/seam_endpoint.py)")
    ap.add_argument("--seam-state", action="store_true", help="observation.state 뒤에 끝점 좌표 4개(B)")
    ap.add_argument("--episodes", help="원본 에피소드 범위만 처리 'a:b'(b 미포함) — 여러 조각을 동시에 만든 뒤 합칠 때(RunPod, 11-12)")
    a = ap.parse_args()
    a.target = a.target or f"{a.source}_cut"

    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from torchcodec.decoders import VideoDecoder
    src = LeRobotDataset(f"weldbot/{a.source}", root=ROOT / "datasets" / a.source)
    out_root = ROOT / "datasets" / a.target
    if out_root.exists():
        if not a.replace:
            sys.exit(f"이미 있음: {out_root} (--replace 로 교체)")
        import time
        aside = out_root.with_name(f".{out_root.name}_old_{time.strftime('%Y%m%d_%H%M%S')}")
        out_root.rename(aside)
        print(f"기존 {out_root.name} → {aside.name}", flush=True)
    import json
    cuts = cut_points(src, a.closed, a.after)
    if a.episodes:
        lo_ep, hi_ep = (int(x) if x else None for x in a.episodes.split(":"))
        cuts = {ep: c for ep, c in cuts.items() if (lo_ep is None or ep >= lo_ep) and (hi_ep is None or ep < hi_ep)}
    use = [ep for ep, (_, _, laser) in cuts.items() if laser >= a.min_laser_s]
    dropped = {ep: round(laser, 1) for ep, (_, _, laser) in cuts.items() if laser < a.min_laser_s}
    if not use:
        sys.exit(f"레이저를 {a.min_laser_s}초 이상 켠 에피소드가 없음 — 만들지 않음")
    kept = sum(cuts[ep][0] for ep in use)
    total = sum(n for _, n, _ in cuts.values())
    print(f"원본 {len(cuts)}개 중 {len(use)}개 사용, {kept}/{total} 프레임 ({kept / total * 100:.1f}%)", flush=True)
    for ep, laser in dropped.items():
        print(f"  ep{ep} 뺌: 레이저 켠 시간 {laser}s < {a.min_laser_s}s", flush=True)

    blocking_encoder()
    features = {k: v for k, v in src.meta.features.items() if k not in DEFAULT_KEYS}
    seam = None
    if a.seam_marker or a.seam_state:
        from weldbot.seam_endpoint import STATE_KEYS, SeamDetector, draw_marker, sidecar as seam_sidecar
        seam = SeamDetector()
        print(f"용접선 끝점 YOLO {seam.weights}", flush=True)
    no_seam = []
    if a.seam_state:
        st = dict(features["observation.state"])
        st["shape"] = [st["shape"][0] + len(STATE_KEYS)]
        st["names"] = list(st["names"]) + [f"{k}.pos" for k in STATE_KEYS]
        features["observation.state"] = st
    seam_report = {}
    video_keys = [k for k, v in features.items() if v["dtype"] == "video"]
    dst = LeRobotDataset.create(f"weldbot/{a.target}", fps=src.fps, features=features, root=out_root,
                                robot_type=src.meta.robot_type, use_videos=True,
                                streaming_encoding=True, encoder_threads=2)
    episodes = src.meta.episodes
    tasks = src.meta.tasks
    task_of = {int(i): t for t, i in zip(tasks.index, tasks["task_index"])}
    for ep in use:
        lo = int(episodes["dataset_from_index"][ep])
        cut, n, _ = cuts[ep]
        rows = src.hf_dataset.select(range(lo, lo + cut))
        decoders, starts = {}, {}
        for key in video_keys:
            chunk = int(episodes[f"videos/{key}/chunk_index"][ep])
            file = int(episodes[f"videos/{key}/file_index"][ep])
            path = src.root / src.meta.video_path.format(video_key=key, chunk_index=chunk, file_index=file)
            decoders[key] = VideoDecoder(str(path))
            starts[key] = float(episodes[f"videos/{key}/from_timestamp"][ep])
        det = None
        if seam:  # the plate does not move during an episode: detect once on frame 0 (arm at home)
            key = "observation.images.top"
            det = seam.detect(decoders[key].get_frames_played_at([starts[key]]).data[0].permute(1, 2, 0).numpy())
            if not det["ok"]:
                # a YOLO miss gives no position at all: try the first 2 s, and leave the episode out
                # rather than draw a marker at (0, 0)
                for t in np.linspace(0.25, 2.0, 8):
                    t = min(float(t), float(rows[cut - 1]["timestamp"]))
                    det = seam.detect(decoders[key].get_frames_played_at([starts[key] + t]).data[0].permute(1, 2, 0).numpy())
                    if det["ok"]:
                        break
                if not det["ok"]:
                    print(f"  ep{ep} 뺌: 처음 2 s 동안 YOLO가 용접선을 못 찾음", flush=True)
                    no_seam.append(ep)
                    continue
            seam_report[ep] = {"right": det["right"], "left": det["left"], "score": round(det["score"], 3),
                               "plate": det["plate"]}
        for s in range(0, cut, 120):
            idx = list(range(s, min(cut, s + 120)))
            images = {}
            for key in video_keys:
                ts = [starts[key] + float(rows[i]["timestamp"]) for i in idx]
                images[key] = decoders[key].get_frames_played_at(ts).data.permute(0, 2, 3, 1).numpy()
            for j, i in enumerate(idx):
                row = rows[i]
                frame = {k: np.asarray(row[k], dtype=np.float32) for k in features if k not in video_keys}
                frame.update({k: images[k][j] for k in video_keys})
                if det is not None and a.seam_marker:
                    frame["observation.images.top"] = draw_marker(frame["observation.images.top"], det)
                if det is not None and a.seam_state:
                    frame["observation.state"] = np.concatenate(
                        [frame["observation.state"], np.asarray(seam.features(det), dtype=np.float32)])
                frame["task"] = task_of[int(row["task_index"])]
                dst.add_frame(frame)
        dst.save_episode()
        print(f"ep{ep}: {n / src.fps:.1f}s → {cut / src.fps:.1f}s", flush=True)
    dst.finalize()
    if bad := check_frame_counts(out_root):
        sys.exit(f"영상 프레임 수가 안 맞음(인코더가 프레임을 잃음): {bad[:6]}")
    use = [ep for ep in use if ep not in no_seam]
    dropped.update({ep: "no_seam" for ep in no_seam})
    (out_root / "meta/trim_report.json").write_text(json.dumps({
        "source": a.source, "after_s": a.after, "closed_pct": a.closed, "min_laser_s": a.min_laser_s,
        "source_episode_of": use, "dropped": dropped,
        "seam": {**seam_sidecar(a.seam_marker, a.seam_state, seam), "per_episode": seam_report} if seam else None,
        "lengths_s": {ep: [round(cuts[ep][1] / src.fps, 1), round(cuts[ep][0] / src.fps, 1)] for ep in use}},
        ensure_ascii=False, indent=1))
    if seam:  # read by rollout/recording: the policy needs the same inputs at run time
        (out_root / "meta/seam_features.json").write_text(json.dumps(seam_sidecar(a.seam_marker, a.seam_state, seam)))
    print(f"완료: {out_root} ({dst.meta.total_episodes}개, {dst.meta.total_frames}프레임)", flush=True)


if __name__ == "__main__":
    main()
