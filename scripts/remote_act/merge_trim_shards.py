"""Merge trim_episodes.py shards (made in parallel with --episodes a:b) into one dataset.

    python scripts/remote_act/merge_trim_shards.py real_corner3_v4_cut real_corner3_v4_cut_s00 real_corner3_v4_cut_s01 ...

Why (RunPod 11-12): one trim process decodes + re-encodes ~30 fps on the pod's EPYC (3.5 min per
episode), so the 74 episodes are split into shards that run at the same time and are merged here.
Videos and parquet are packed by lerobot's aggregate (no re-encode). meta/seam_features.json comes
from the first shard (all shards use the same YOLO weights); meta/trim_report.json is the shards'
reports joined, with source_episode_of in merged order.
"""
import json
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[2]   # <repo>/scripts/remote_act/this.py


def main():
    target, shards = sys.argv[1], sys.argv[2:]
    from lerobot.datasets.dataset_tools import merge_datasets
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    data = ROOT / "datasets"
    out = data / target
    if out.exists():
        sys.exit(f"이미 있음: {out}")
    sets = [LeRobotDataset(f"weldbot/{s}", root=data / s) for s in shards]
    merged = merge_datasets(sets, output_repo_id=f"weldbot/{target}", output_dir=out)
    reports = [json.loads((data / s / "meta/trim_report.json").read_text()) for s in shards]
    report = dict(reports[0])
    report["source_episode_of"] = [ep for r in reports for ep in r["source_episode_of"]]
    report["dropped"] = {k: v for r in reports for k, v in r["dropped"].items()}
    report["lengths_s"] = {k: v for r in reports for k, v in r["lengths_s"].items()}
    if report.get("seam"):
        report["seam"]["per_episode"] = {k: v for r in reports for k, v in (r["seam"] or {}).get("per_episode", {}).items()}
    report["shards"] = shards
    (out / "meta/trim_report.json").write_text(json.dumps(report, ensure_ascii=False, indent=1))
    sidecar = data / shards[0] / "meta/seam_features.json"
    if sidecar.exists():
        shutil.copy2(sidecar, out / "meta/seam_features.json")
    n = sum(s.meta.total_episodes for s in sets)
    assert merged.meta.total_episodes == n, (merged.meta.total_episodes, n)
    sys.path.insert(0, str(ROOT / "scripts"))
    from trim_episodes import check_frame_counts
    if bad := check_frame_counts(out):
        sys.exit(f"합친 영상 프레임 수가 안 맞음: {bad[:6]}")
    print(f"완료: {out} ({merged.meta.total_episodes}개, {merged.meta.total_frames}프레임, 조각 {len(shards)}개)", flush=True)


if __name__ == "__main__":
    main()
