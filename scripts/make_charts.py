"""발표용 정적 차트(PNG). 팔레트: dataviz 기준 categorical 1~2(#2a78d6, #eb6834) — validate_palette 통과."""
import json
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

font_manager.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
plt.rcParams.update({"font.family": "Noto Sans CJK JP", "axes.unicode_minus": False, "font.size": 13,
                     "axes.edgecolor": "#c9c8c3", "axes.labelcolor": "#52514e", "xtick.color": "#52514e",
                     "ytick.color": "#52514e", "axes.spines.top": False, "axes.spines.right": False,
                     "figure.facecolor": "#fcfcfb", "axes.facecolor": "#fcfcfb"})
S1, S2, INK, MUTED, GRID = "#2a78d6", "#eb6834", "#0b0b0b", "#52514e", "#e6e5e1"
OUT = "docs/presentation/fig/"


def hbar(ax, labels, vals, colors, unit, fmt="{:.2f}"):
    y = range(len(labels))[::-1]
    ax.barh(list(y), vals, color=colors, height=0.55, edgecolor="#fcfcfb", linewidth=2)
    for yi, v in zip(y, vals):
        ax.text(v + max(vals) * 0.015, yi, fmt.format(v) + unit, va="center", color=INK, fontsize=12)
    ax.set_yticks(list(y)); ax.set_yticklabels(labels)
    ax.xaxis.grid(True, color=GRID); ax.set_axisbelow(True)


# 1) sim2real 단계별 비드 오차 (E6, E7, E17)
fig, ax = plt.subplots(figsize=(10, 4.6))
labels = ["보상 없음 (중력 처짐)", "중력 feed-forward", "서보 강성 불일치 ±30% (최악)",
          "+ 엔코더 외부 적분 루프 (최악)", "지그재그 위빙, 선행 없음", "지그재그 위빙 + 명령 선행 120 ms"]
vals = [17.22, 0.38, 6.60, 0.44, 1.96, 0.80]
cols = [S2, S1, S2, S1, S2, S1]
hbar(ax, labels, vals, cols, " mm")
ax.set_xlabel("비드(증착점) 오차, mm — 낮을수록 좋음")
ax.set_title("Sim-to-Real 보상 단계별 정확도 (MuJoCo, 50 Hz, STS3215 양자화·지연 반영)", loc="left", color=INK, fontsize=14)
fig.tight_layout(); fig.savefig(OUT + "sim2real_steps.png", dpi=160); plt.close(fig)

# 2) 명령 선행 스윕 (E17)
rows = json.load(open("experiments/E17_lead_comp.json"))
ext = {8: (0.99, 0.59), 10: (1.38, 0.59), 12: (1.86, 0.59), 15: (2.59, 0.59)}
def series(weave, amp):
    d = {r["lead"]: r["dep_mean"] for r in rows if r["weave"] == weave and r["amp"] == amp}
    return d
z = series("zigzag", 3); n = series("none", 0)
for k, (a, b) in ext.items():
    z[k] = a; n[k] = b
xs = sorted(z)
fig, ax = plt.subplots(figsize=(10, 4.4))
ax.plot([x * 20 for x in xs], [z[x] for x in xs], color=S2, lw=2, marker="o", ms=8, mec="#fcfcfb", mew=2, label="지그재그 3 mm · 1 Hz")
ax.plot([x * 20 for x in sorted(n)], [n[x] for x in sorted(n)], color=S1, lw=2, marker="o", ms=8, mec="#fcfcfb", mew=2, label="위빙 없음")
ax.annotate("최적 120 ms\n1.96 → 0.80 mm", xy=(120, z[6]), xytext=(160, 1.6), color=INK, fontsize=12,
            arrowprops=dict(arrowstyle="-", color=MUTED))
ax.text(300, z[15], " 과보상", va="center", color=MUTED)
ax.set_xlabel("명령 선행 시간 (ms)"); ax.set_ylabel("증착 오차 평균 (mm)")
ax.yaxis.grid(True, color=GRID); ax.set_axisbelow(True); ax.set_ylim(0, 2.8)
ax.legend(frameon=False, loc="upper left")
ax.set_title("명령 선행(feed-forward lead) 스윕 — 서보 5종(공칭+강성 랜덤) 평균", loc="left", color=INK, fontsize=14)
fig.tight_layout(); fig.savefig(OUT + "lead_sweep.png", dpi=160); plt.close(fig)

# 3) 모델 실측 (E8) — 두 지표는 축을 나눠 두 패널로
fig, axs = plt.subplots(1, 2, figsize=(11, 3.8))
models = ["Qwen3.6-35B-A3B\n(MoE, 채택)", "Qwen3.8-27B\n+MTP", "Qwen3.8-27B"]
hbar(axs[0], models, [42.0, 13.0, 8.3], [S1, S2, S2], " tok/s", "{:.1f}")
axs[0].set_title("디코드 속도", loc="left", color=INK)
hbar(axs[1], models, [1009, 343, 350], [S1, S2, S2], " tok/s", "{:.0f}")
axs[1].set_title("프리필 속도 (18k 토큰 프롬프트)", loc="left", color=INK)
fig.suptitle("Jetson AGX Thor 실측 (llama.cpp CUDA 13.0, Q8_0) — 툴콜 정확도는 모두 8/8", x=0.01, ha="left", color=INK, fontsize=14)
fig.tight_layout(); fig.savefig(OUT + "llm_bench.png", dpi=160); plt.close(fig)

# 4) 이음별 계획 품질 (E5)
rows5 = json.load(open("experiments/E5_planner_retime.json"))
best = {}
for r in rows5:
    if r["weave"] == "none":
        best[r["kind"]] = r
names = {"fillet": "T-필릿 (목표 45°)", "lap": "겹치기 (목표 65°)", "circle": "원형 보스 (목표 45°)", "butt": "맞대기 (목표 90°)"}
order = ["lap", "fillet", "circle", "butt"]
fig, ax = plt.subplots(figsize=(10, 3.8))
vals = [best[k]["score"] for k in order]
hbar(ax, [names[k] + f"\n실제 작업각 {best[k]['work']['mean']}°" for k in order], vals,
     [S1, S1, S1, S2], "점", "{:.1f}")
ax.set_xlim(0, 110); ax.set_xlabel("계획 품질 점수 (도달성·실제 토치각·속도·충돌)")
ax.set_title("이음 종류별 계획 품질 — 맞대기는 손목 가동범위로 수직 토치 불가(최소 26° 기울기)", loc="left", color=INK, fontsize=14)
fig.tight_layout(); fig.savefig(OUT + "joint_quality.png", dpi=160); plt.close(fig)
print("charts ok")
