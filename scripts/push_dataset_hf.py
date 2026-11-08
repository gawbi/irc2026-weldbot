"""Upload a local LeRobot dataset (datasets/<name>) to the Hugging Face Hub.

    .venv/bin/python scripts/push_dataset_hf.py real_corner3_v1            # private (default)
    .venv/bin/python scripts/push_dataset_hf.py real_corner3_v1 --public

HF_TOKEN / HF_USER come from .env.hf (gitignored, mode 600). The token is only set in this
process's environment: nothing is written to ~/.cache/huggingface, so this shared computer
keeps no login. The repo becomes <HF_USER>/<name>.
"""
import argparse
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]


def read_env(path):
    values = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line and not line.startswith("#") and "=" in line:
            key, value = line.split("=", 1)
            values[key.strip()] = value.strip().strip('"').strip("'")
    return values


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("name", help="datasets/<name>")
    ap.add_argument("--public", action="store_true", help="공개 저장소로 올림(기본 비공개)")
    ap.add_argument("--env", type=Path, default=ROOT / ".env.hf")
    a = ap.parse_args()

    env = read_env(a.env)
    token, user = env.get("HF_TOKEN"), env.get("HF_USER")
    if not token or not user:
        sys.exit(f"{a.env}에 HF_TOKEN과 HF_USER를 채우세요")
    root = ROOT / "datasets" / a.name
    if not (root / "meta/info.json").exists():
        sys.exit(f"LeRobot 데이터셋이 아님: {root}")

    os.environ["HF_TOKEN"] = token
    from huggingface_hub import HfApi
    whoami = HfApi().whoami()
    names = {whoami["name"], *(org["name"] for org in whoami.get("orgs", []))}
    if user not in names:
        sys.exit(f"토큰 계정({whoami['name']})은 {user}에 올릴 권한이 없음. 가능한 이름: {sorted(names)}")

    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    repo_id = f"{user}/{a.name}"
    ds = LeRobotDataset(repo_id, root=root)
    print(f"{repo_id}: 에피소드 {ds.num_episodes}, 프레임 {ds.num_frames}, "
          f"{'공개' if a.public else '비공개'}로 업로드", flush=True)
    ds.push_to_hub(private=not a.public, tags=["so102", "welding", "laser", "teleop"])
    print(f"완료: https://huggingface.co/datasets/{repo_id}", flush=True)


if __name__ == "__main__":
    main()
