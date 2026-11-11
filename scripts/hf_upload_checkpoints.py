"""ACT 학습 체크포인트를 Hugging Face(비공개)에 올리고, 확인되면 로컬 중간 체크포인트를 지운다.

    set -a; . ./.env.hf; set +a
    .venv/bin/python scripts/hf_upload_checkpoints.py outputs/act_real_tplate_v1_mark_20261111_150113 ...
    .venv/bin/python scripts/hf_upload_checkpoints.py --dry-run outputs/act_*     # 올리지도 지우지도 않고 계획만

- 저장소: <HF_USER>/<학습 폴더 이름>_ckpts (private). checkpoints/ 의 모든 step(pretrained_model + training_state)과
  학습 폴더의 다른 파일. checkpoints/last 는 심볼릭 링크라 올리지 않는다(같은 step 이 이미 올라감).
- 확인: 허깅페이스 쪽 파일 목록·크기가 로컬과 모두 같아야만 지운다(하나라도 다르면 그 학습은 지우지 않음).
- 지우는 것: checkpoints/<step> 중 last 가 가리키는 step 을 뺀 나머지. 마지막 step 은 GUI 정책 목록·실행·이어 학습용으로 남김.
  다시 받기: hf download <repo> --include "checkpoints/010000/*" --local-dir outputs/<학습 폴더>
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import sys
import time

from huggingface_hub import HfApi


def local_files(run: Path):
    out = {}
    for p in run.rglob("*"):
        rel = p.relative_to(run).as_posix()
        if rel.startswith("checkpoints/last") or rel.startswith(".cache/") or p.is_symlink() or not p.is_file():
            continue
        out[rel] = p.stat().st_size
    return out


def remote_files(api, repo):
    return {f.path: f.size for f in api.list_repo_tree(repo, recursive=True) if getattr(f, "size", None) is not None}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--keep-local", action="store_true", help="올리고 확인만, 지우지 않음")
    ap.add_argument("--workers", type=int, default=4)
    a = ap.parse_args()
    api = HfApi(token=os.environ["HF_TOKEN"])
    user = os.environ.get("HF_USER") or api.whoami()["name"]
    total_freed = 0
    for r in a.runs:
        run = Path(r).resolve()
        ck = run / "checkpoints"
        if not ck.is_dir():
            print(f"[건너뜀] {run.name}: checkpoints 없음", flush=True)
            continue
        last = (ck / "last").resolve().name if (ck / "last").exists() else None
        steps = sorted(p.name for p in ck.iterdir() if p.is_dir() and not p.is_symlink())
        drop = [s for s in steps if s != last]
        files = local_files(run)
        size = sum(files.values())
        free = sum(sum(f.stat().st_size for f in (ck / s).rglob("*") if f.is_file()) for s in drop)
        repo = f"{user}/{run.name}_ckpts"
        print(f"[{run.name}] {len(files)} 파일 {size / 1e9:.1f} GB → {repo} | 마지막 {last}, 지울 step {len(drop)}개 "
              f"({free / 1e9:.1f} GB)", flush=True)
        if a.dry_run:
            continue
        t0 = time.time()
        api.create_repo(repo, private=True, exist_ok=True, repo_type="model")
        api.upload_large_folder(repo_id=repo, folder_path=str(run), repo_type="model", num_workers=a.workers,
                                ignore_patterns=["checkpoints/last", "checkpoints/last/**", ".cache/**"],
                                print_report=False)
        remote = remote_files(api, repo)
        bad = [f for f, s in files.items() if remote.get(f) != s]
        print(f"[{run.name}] 올림 {time.time() - t0:.0f} s, 확인: 로컬 {len(files)} / 원격 일치 {len(files) - len(bad)}",
              flush=True)
        if bad:
            print(f"[{run.name}] 불일치 {len(bad)}개 → 지우지 않음: {bad[:5]}", flush=True)
            continue
        shutil.rmtree(run / ".cache", ignore_errors=True)
        if a.keep_local:
            continue
        for s in drop:
            shutil.rmtree(ck / s)
        total_freed += free
        print(f"[{run.name}] 지움: {', '.join(drop)} ({free / 1e9:.1f} GB)", flush=True)
    print(f"끝. 확보 {total_freed / 1e9:.1f} GB", flush=True)
    sys.exit(0)


if __name__ == "__main__":
    main()
