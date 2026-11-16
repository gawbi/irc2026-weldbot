"""검증 기록(val.jsonl)을 표로 본다 (11-13).

    .venv/bin/python scripts/val_table.py outputs/eval/act_real_tplate_v4_mark_valaug_val.jsonl          # 노트북이 잰 3090 학습
    ssh ubuntu@100.77.131.80 cat irc2026_act/outputs/act_real_tplate_v4_mark_lpo_100k/val.jsonl | \
        .venv/bin/python scripts/val_table.py -                                                           # OMEN LPO 실험

한 줄 = 한 체크포인트. 묶음(val / val_seen / val_unseen)마다 그대로(clean) 오차와, 정답이 그대로인 조건 중 가장 나쁜 배율.
'←' = 그 묶음에서 그대로 오차가 가장 낮은 step.
"""
import json
import sys

SENSITIVITY = {"shift_x+10", "shift_y+10", "shift_y+30", "top_black", "wrist_black"}


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    lines = sys.stdin if sys.argv[1] == "-" else open(sys.argv[1], encoding="utf-8")
    rows = sorted((json.loads(x) for x in lines if x.strip()), key=lambda r: r["step"])
    rows = [r for r in rows if "error" not in r]
    if not rows:
        sys.exit("기록 없음")
    parts = [k for k in rows[0] if isinstance(rows[0][k], dict) and "clean" in rows[0][k]]
    best = {p: min(rows, key=lambda r: r[p]["clean"])["step"] for p in parts}
    print("step".rjust(8) + "".join(f"{p + ' 그대로':>18}{'최악 배율':>10}{'(조건)':>14}" for p in parts))
    for r in rows:
        line = f"{r['step']:>8,}"
        for p in parts:
            c = r[p]
            worst = max(((v / c["clean"], k) for k, v in c.items() if k != "clean" and k not in SENSITIVITY), default=(1.0, "-"))
            line += f"{c['clean']:>15.2f}° {'←' if best[p] == r['step'] else ' '}{'×' + format(worst[0], '.2f'):>10}{worst[1]:>14}"
        print(line)


if __name__ == "__main__":
    main()
