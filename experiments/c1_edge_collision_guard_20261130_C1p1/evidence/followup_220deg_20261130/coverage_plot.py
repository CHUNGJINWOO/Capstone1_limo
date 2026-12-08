import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Patch, Rectangle
import numpy as np

from c1_guard.geometry import Trial, Window, sweep

plt.rcParams.update({"font.family": "Noto Sans CJK KR", "axes.unicode_minus": False,
                     "text.color": "#1b2738", "axes.labelcolor": "#1b2738",
                     "xtick.color": "#546476", "ytick.color": "#546476"})
font = FontProperties(fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
fig, axes = plt.subplots(1, 2, figsize=(12, 5.5), sharey=True)
fig.subplots_adjust(left=.08, right=.98, bottom=.22, top=.83, wspace=.12)
fig.suptitle("220° LiDAR에서 직진과 회전이 요구하는 관측 영역", y=.965,
             fontsize=18, fontproperties=font)
fig.text(.5, .9, "base_footprint 기준 · 격리 시험치와 이상 기하 비교",
         ha="center", fontsize=10, fontproperties=font, color="#546476")
for ax in axes:
    ax.set(xlim=(-.37, .44), ylim=(-.29, .29), aspect="equal")
    y = np.linspace(-.29, .29, 501)
    edge = .103 - np.abs(y) * math.tan(math.radians(20))
    ax.fill_betweenx(y, -.37, edge, color="#e6eaf0")
    ax.plot(edge, y, color="#a1afbb", linewidth=1)
    ax.axhline(0, color="#a1afbb", linewidth=.8, linestyle=":")
    ax.scatter(.103, 0, s=25, color="#12233e", zorder=8)
    ax.annotate("LiDAR", (.103, 0), xytext=(.11, -.048),
                fontsize=9, color="#12233e", zorder=9)
    ax.set_xlabel("전방 x (m)", fontproperties=font, fontsize=10)
    ax.set_xticks([-.3, -.2, -.1, 0, .1, .2, .3, .4])
    ax.set_yticks([-.2, -.1, 0, .1, .2])
axes[0].set_ylabel("왼쪽 y (m)", fontproperties=font, fontsize=10)
trial = Trial()
_, envelope = sweep(Window(.15, .15, 0, 0), 0, 0, trial)
outer_xmin = min(r.x - r.half_x for r in envelope)
outer_xmax = max(r.x + r.half_x for r in envelope)
outer_y = max(r.half_y for r in envelope)
axes[0].add_patch(Rectangle((outer_xmin, -outer_y), outer_xmax - outer_xmin, 2 * outer_y,
                            facecolor="#f39b87", edgecolor="#b44741", linewidth=1.25, alpha=.54))
axes[0].add_patch(Rectangle((-.16, -.1), .32, .20, facecolor="#a0aec1", edgecolor="none", alpha=.70))
for ax in axes:
    ax.add_patch(Rectangle((-.19, -.14), .38, .28, fill=False, linewidth=1.2, edgecolor="#39475c"))
axes[0].set_title("기존 C1 · 전진 요청인데 후방도 검사", fontproperties=font, fontsize=12, pad=9)
axes[1].set_title("이상 기하 · 직진 전방 띠와 좌회전 모서리", fontproperties=font, fontsize=12, pad=9)
axes[1].add_patch(Rectangle((.19, -.14), .036, .28, facecolor="#3fb7a7", edgecolor="none", alpha=.87))
axes[1].add_patch(Rectangle((.226, -.14), .03214, .28, facecolor="#327f9a", edgecolor="none", alpha=.87))
point = (-.1867, -.14141)
axes[1].scatter(*point, s=31, color="#bf3c31", zorder=9)
axes[1].annotate("좌측 곡선의 후우측 모서리\n약 −154° · 사각으로 진입", point,
                 xytext=(-.33, -.22), va="top", fontsize=9, color="#8f332a", fontproperties=font,
                 arrowprops={"arrowstyle": "->", "color": "#984039", "lw": .8})
items = [
    Patch(facecolor="#e6eaf0", label="후방 물리적 사각"),
    Patch(facecolor="#a0aec1", label="기존 점유 내측 가정"),
    Patch(facecolor="#f39b87", label="기존 C1 전진 검사 영역"),
    Patch(facecolor="#3fb7a7", label="이상 직진 반응 구간"),
    Patch(facecolor="#327f9a", label="이상 직진 제동 구간"),
]
fig.legend(handles=items, loc="lower center", ncol=5, bbox_to_anchor=(.52, .085),
           frameon=False, prop=font, handletextpad=.4, columnspacing=1.3)
fig.text(.5, .035, "도식은 후보 사각형을 사용하며 실차 주행 승인 영역을 표시하지 않습니다.",
         ha="center", fontsize=8.5, fontproperties=font, color="#546476")
fig.savefig(Path(__file__).with_name("coverage_geometry.png"), dpi=160, facecolor="white")
