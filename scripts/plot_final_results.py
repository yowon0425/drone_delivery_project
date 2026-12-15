#!/usr/bin/env python3
"""야간 배치 결과 종합 그래프. results/plots_final/ 에 저장."""
import csv
from collections import defaultdict
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

P = Path(__file__).resolve().parent.parent
OUT = P / "results" / "plots_final"
OUT.mkdir(parents=True, exist_ok=True)
OK = {"success", "avoidance_success"}


def rows(name):
    return list(csv.DictReader(open(P / "results" / name)))


def rate(trials):
    v = [t for t in trials if t["result"] != "setup_failed"]
    return (100 * sum(1 for t in v if t["result"] in OK) / len(v)) if v else float("nan")


# ── H3: margin vs 성공률 ──────────────────────────────────
r = rows("h3_dynamic.csv")
ms = sorted({float(x["safety_margin"]) for x in r})
h3 = [rate([x for x in r if float(x["safety_margin"]) == m]) for m in ms]

# ── H4: N_clear vs 성공률 ─────────────────────────────────
r = rows("h4_dynamic.csv")
ncs = sorted({int(x["n_clear"]) for x in r})
h4 = [rate([x for x in r if int(x["n_clear"]) == n]) for n in ncs]

# ── H2 v2: 폭 vs 성공률, 방법별 ───────────────────────────
r = rows("corridor_width_v2.csv")
ws = sorted({float(x["corridor_width"]) for x in r})
h2v = {m: [rate([x for x in r if float(x["corridor_width"]) == w and x["method"] == m]) for w in ws]
       for m in ("vertical", "apf")}

# ── 동적 방법비교 v2: seed별 성공률 ───────────────────────
r = rows("dynamic_obstacle_v2.csv")
seeds = sorted({int(x["obstacle_seed"]) for x in r})
dm = {m: [rate([x for x in r if int(x["obstacle_seed"]) == s and x["method"] == m]) for s in seeds]
      for m in ("vertical", "apf")}

fig, ax = plt.subplots(2, 2, figsize=(12, 9))

ax[0, 0].plot(ms, h3, "o-", color="tab:blue")
ax[0, 0].axvline(1.1, color="red", ls="--", alpha=.6, label="이론값 1.1")
ax[0, 0].set(title="H3: 안전여유 margin vs 회피 성공률 (동적)",
             xlabel="safety margin (m)", ylabel="회피 성공률 (%)", ylim=(0, 100))
ax[0, 0].grid(alpha=.3); ax[0, 0].legend()

ax[0, 1].plot(ncs, h4, "s-", color="tab:green")
ax[0, 1].axvline(40, color="red", ls="--", alpha=.6, label="설계값 40")
ax[0, 1].set(title="H4: 통과판정주기 N_clear vs 회피 성공률 (동적)",
             xlabel="N_clear (제어주기)", ylabel="회피 성공률 (%)", ylim=(0, 100))
ax[0, 1].grid(alpha=.3); ax[0, 1].legend()

for m, c, mk in [("vertical", "tab:blue", "o"), ("apf", "tab:orange", "s")]:
    ax[1, 0].plot(ws, h2v[m], mk + "-", color=c, label=m)
ax[1, 0].set(title="H2: 복도 폭 vs 회피 성공률 (정적, APF 수정판)",
             xlabel="복도 폭 (m)", ylabel="회피 성공률 (%)", ylim=(0, 105))
ax[1, 0].invert_xaxis(); ax[1, 0].grid(alpha=.3); ax[1, 0].legend()

x = range(len(seeds))
w = 0.38
ax[1, 1].bar([i - w/2 for i in x], dm["vertical"], w, color="tab:blue", label="vertical")
ax[1, 1].bar([i + w/2 for i in x], dm["apf"], w, color="tab:orange", label="apf")
ax[1, 1].set(title="동적 장애물 방법비교 (폭 3.0, seed별 회피 성공률)",
             xlabel="obstacle seed", ylabel="회피 성공률 (%)", ylim=(0, 100))
ax[1, 1].set_xticks(list(x)); ax[1, 1].set_xticklabels(seeds)
ax[1, 1].grid(alpha=.3, axis="y"); ax[1, 1].legend()

fig.tight_layout()
fig.savefig(OUT / "summary_4panel.png", dpi=150)
print("저장:", OUT / "summary_4panel.png")
