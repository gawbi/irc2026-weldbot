"""이 노트북에서 돌린 학습(scripts/train_lightfield_local.sh)의 체크포인트를 Hugging Face 비공개 저장소에 올린다 (11-13).

    .venv/bin/python scripts/upload_local_ckpts_hf.py --run outputs/act_real_corner3_v4_mark_lightfield_100k \
        --repo danny1002/act_real_corner3_v4_mark_lightfield --multiple 10000            # 지금 있는 것만 올리고 끝
    ... --watch-pid-file outputs/act_real_corner3_v4_mark_lightfield_100k.sup.pid       # 학습이 끝날 때까지 새로 생기는 것도

원격 학습의 scripts/remote_act/upload_ckpts_hf.py 와 저장소 구조가 같다: 브랜치 step-<6자리> = 그 step 의 pretrained_model,
main = 가장 최근에 올린 step. 다른 점은 --multiple 의 배수 step 만 올린다는 것 — 이 노트북은 꺼짐에 대비해 1,000 스텝마다
저장하므로 전부 올리면 100개가 된다. 올린 step 은 <run>/.hf_uploaded.json 에 적어 두어 두 번 올리지 않는다.
토큰은 --env 파일(HF_TOKEN=..., chmod 600)에서 이 프로세스에만 넣는다.
"""
import argparse
import json
import os
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts/remote_act"))
from upload_ckpts_hf import finished_steps, log, read_env  # noqa: E402


def readme(repo, run, done):
    cfg = json.loads((run / "checkpoints" / f"{max(done):06d}" / "pretrained_model/train_config.json").read_text())
    p, d = cfg["policy"], cfg["dataset"]
    tfs = d.get("image_transforms", {}).get("tfs", {})
    aug = ", ".join(f"{k}({v.get('weight')})" for k, v in tfs.items()) or "없음"
    episodes = d.get("episodes") or []
    rows = "\n".join(f"| {s:,} | `step-{s:06d}` |" for s in sorted(done))
    name = repo.split("/")[-1]
    return f"""---
library_name: lerobot
tags: [act, so102, welding, laser]
---
# {name}

ACT, 데이터셋 `{d['repo_id']}` 중 {len(episodes)}개 에피소드(검증 분할 pos1 의 검증 에피소드는 뺌).
{cfg['steps']:,} 스텝 중 {max(done):,} 스텝까지 올림(main = 가장 최근).
batch {cfg['batch_size']}, chunk {p['chunk_size']}, n_action_steps {p['n_action_steps']}, lr {p['optimizer_lr']},
backbone {p['vision_backbone']}, seed {cfg['seed']}. 노트북 RTX 5070 Laptop 학습.

영상 변형(프레임마다 2개): {aug}.
`lightfield` = 무작위 조명 차이(위치별로 완만하게 변하는 밝기 배율 × 색별 배율, `weldbot/light_aug.py`) —
실행용 밝기 필터가 고치는 것과 같은 모양의 차이를 학습 영상에 입혀 정책이 견디게 한다.
이어 학습은 `scripts/train_act_lightfield.py` 로(변형 이름 LightField 를 등록해야 함).

| step | revision |
|---|---|
{rows}

    hf download {repo} --revision step-{max(done):06d} --local-dir outputs/hf_{name}_step-{max(done):06d}
"""


def alive(pid_file):
    try:
        os.kill(int(Path(pid_file).read_text().strip()), 0)
        return True
    except (OSError, ValueError):
        return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--repo", required=True)
    ap.add_argument("--multiple", type=int, default=10000, help="이 수의 배수 step 만 올림")
    ap.add_argument("--watch-pid-file", type=Path, help="이 pid 가 살아 있는 동안 새 체크포인트도 계속 올림")
    ap.add_argument("--env", default=str(ROOT / ".env.hf"))
    ap.add_argument("--every", type=float, default=120.0)
    a = ap.parse_args()
    os.environ["HF_TOKEN"] = read_env(a.env)["HF_TOKEN"]
    from huggingface_hub import HfApi
    api = HfApi()
    api.create_repo(a.repo, private=True, exist_ok=True)
    state = a.run / ".hf_uploaded.json"
    log(f"올리기 시작: {a.run} → {a.repo} (비공개), {a.multiple:,} 의 배수 step")
    while True:
        running = bool(a.watch_pid_file) and alive(a.watch_pid_file)
        done = json.loads(state.read_text()) if state.exists() else []
        todo = [s for s in finished_steps(a.run) if s % a.multiple == 0 and s not in done]
        for step in todo:
            folder = a.run / "checkpoints" / f"{step:06d}" / "pretrained_model"
            try:
                t0 = time.time()
                info = api.upload_folder(repo_id=a.repo, folder_path=folder, commit_message=f"step {step}")
                api.create_branch(a.repo, branch=f"step-{step:06d}", revision=info.oid, exist_ok=True)
                done.append(step)
                state.write_text(json.dumps(sorted(done)))
                api.upload_file(path_or_fileobj=readme(a.repo, a.run, done).encode(), path_in_repo="README.md",
                                repo_id=a.repo, commit_message=f"README: step {step}")
                log(f"올림 step {step:,} → {a.repo}@step-{step:06d} ({time.time() - t0:.0f} s)")
            except Exception as exc:  # 네트워크·허브 문제: 다음 확인 때 다시
                log(f"step {step:,} 업로드 실패, 다음에 다시: {exc!r}")
                break
        left = [s for s in finished_steps(a.run) if s % a.multiple == 0 and s not in done]
        if not running and not left:
            log(f"끝, 올린 step {sorted(done)}")
            return
        if not a.watch_pid_file and left:
            log(f"못 올린 step {left} — 다시 실행할 것")
            return
        time.sleep(a.every)


if __name__ == "__main__":
    main()
