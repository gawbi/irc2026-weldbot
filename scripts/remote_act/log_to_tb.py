"""원격 lerobot-train 로그를 주기적으로 가져와 TensorBoard 이벤트로 옮긴다(노트북에서 실행).

lerobot 0.6 은 W&B 만 지원하고 3090 Ti 에는 W&B 키가 없어서, 손실 등은 로그 줄(log_freq 마다)에만 남는다:
  "... 200/50000 [..]INFO ... step:200 smpl:2K ep:1 epch:0.03 loss:3.732 grdn:112.466 lr:1.0e-05 updt_s:0.219 data_s:0.003 smp/s:36 mem_gb:8.42"
step 은 'step:10K' 처럼 반올림되므로 바로 앞의 tqdm 카운트(200/50000)를 정확한 step 으로 쓴다.

  ~/tbenv/bin/python scripts/remote_act/log_to_tb.py --host danny@100.93.33.92 \
      --remote-dir /data/danny/outputs/irc2026 --runs act_tplate_v4_cut_b8_50k act_tplate_v4_mark_b8_50k \
      --logdir logs/tb_act_yolo_compare
  ~/tbenv/bin/tensorboard --logdir logs/tb_act_yolo_compare --port 6006
"""
import argparse
import re
import subprocess
import time
from pathlib import Path

from tensorboard.compat.proto.event_pb2 import Event
from tensorboard.compat.proto.summary_pb2 import Summary
from tensorboard.summary.writer.event_file_writer import EventFileWriter

LINE = re.compile(r"(\d+)/(\d+) \[[^\]]*\]INFO \S+ \S+ \S+ (step:.*)")
KEYS = {"loss": "train/loss", "grdn": "train/grad_norm", "lr": "train/lr", "epch": "train/epoch",
        "updt_s": "speed/update_s", "data_s": "speed/data_s", "smp/s": "speed/samples_per_s", "mem_gb": "gpu/mem_gb"}


def parse(text: str):
    for chunk in text.replace("\r", "\n").split("\n"):
        m = LINE.search(chunk)
        if not m:
            continue
        step = int(m.group(1))
        vals = {}
        for kv in m.group(3).split():
            k, _, v = kv.partition(":")
            if k in KEYS:
                try:
                    vals[KEYS[k]] = float(v)
                except ValueError:
                    pass
        yield step, vals


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", required=True)
    ap.add_argument("--remote-dir", required=True)
    ap.add_argument("--runs", nargs="+", required=True)
    ap.add_argument("--logdir", required=True)
    ap.add_argument("--every", type=float, default=60.0, help="가져오는 간격(s)")
    ap.add_argument("--once", action="store_true")
    a = ap.parse_args()
    logdir = Path(a.logdir); raw = logdir / "_raw"; raw.mkdir(parents=True, exist_ok=True)
    writers, last = {}, {}
    while True:
        for run in a.runs:
            dst = raw / f"{run}.log"
            subprocess.run(["rsync", "-q", "--append-verify", f"{a.host}:{a.remote_dir}/{run}.log", str(dst)],
                           check=False, timeout=120)
            if not dst.exists():
                continue
            if run not in writers:
                writers[run] = EventFileWriter(str(logdir / run))
                last[run] = -1
            w = writers[run]
            for step, vals in parse(dst.read_text(errors="ignore")):
                if step <= last[run]:
                    continue
                w.add_event(Event(wall_time=time.time(), step=step,
                                  summary=Summary(value=[Summary.Value(tag=k, simple_value=v) for k, v in vals.items()])))
                last[run] = step
            w.flush()
        if a.once:
            break
        time.sleep(a.every)


if __name__ == "__main__":
    main()
