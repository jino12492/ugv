#!/usr/bin/env python3
"""발표용 그림 생성.
사용: python3 make_figures.py <결과 폴더> <출력 폴더> [--terrain <make_follow_world.py 경로>]
--terrain: 언덕 위치를 지도 위에 표시한다(언덕은 라이다보다 낮아 SLAM 지도에는 나오지 않는다)."""
import json, os, sys, csv
import numpy as np, cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import FancyBboxPatch, Rectangle

RUN, OUT = sys.argv[1], sys.argv[2]
HILLS = []
COURSE = None
if '--course' in sys.argv:
    import importlib.util
    spec = importlib.util.spec_from_file_location('mcw', sys.argv[sys.argv.index('--course') + 1])
    COURSE = importlib.util.module_from_spec(spec); spec.loader.exec_module(COURSE)
if '--terrain' in sys.argv:
    import importlib.util
    gen = sys.argv[sys.argv.index('--terrain') + 1]
    sys.argv_backup, sys.argv = sys.argv, ['x', '--terrain']
    spec = importlib.util.spec_from_file_location('mfw', gen); mfw = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mfw); HILLS = mfw.HILLS; sys.argv = sys.argv_backup
os.makedirs(OUT, exist_ok=True)
for f in fm.findSystemFonts():
    if 'NotoSansCJK' in f and ('Regular' in f or 'Bold' in f):
        fm.fontManager.addfont(f)
plt.rcParams.update({'font.family': 'Noto Sans CJK KR', 'axes.unicode_minus': False,
                     'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.edgecolor': '#bbbbbb', 'axes.labelcolor': '#666666',
                     'xtick.color': '#666666', 'ytick.color': '#666666', 'font.size': 13})
INK, INK2 = '#191919', '#666666'
C_ROBOT, C_PERSON, C_RETURN = '#257de0', '#f47230', '#00b894'
PHASE_KO = {'WAIT_TARGET': '대기', 'FOLLOW': '구조대원 추종 + 지도 작성', 'SAVE_MAP': '지도 저장',
            'RETURN': '자율 복귀', 'DONE': '완료'}
PHASE_BG = {'WAIT_TARGET': '#f4f4f4', 'FOLLOW': '#e8f1fc', 'SAVE_MAP': '#f4f4f4', 'RETURN': '#e3f6f1', 'DONE': '#ffffff'}

rows = list(csv.DictReader(open(os.path.join(RUN, 'timeline.csv'))))
fl = lambda r, k: float(r[k]) if r.get(k) not in (None, '') else np.nan
t = np.array([fl(r, 'sim_time') for r in rows])
st = np.array([r['state'] for r in rows])
rx, ry = np.array([fl(r, 'robot_x') for r in rows]), np.array([fl(r, 'robot_y') for r in rows])
px, py = np.array([fl(r, 'person_x') for r in rows]), np.array([fl(r, 'person_y') for r in rows])
dist = np.array([fl(r, 'gt_distance') for r in rows])
track = np.array([r['status'] == 'TRACKING' for r in rows])
mres = json.load(open(os.path.join(RUN, 'mission_result.json')))
summ = json.load(open(os.path.join(RUN, 'summary.json')))
ev = [(e['sim_time'], e['state']) for e in mres['events']]
home = np.array(summ['home_gt'])

# 지도
import yaml
my = yaml.safe_load(open(os.path.join(RUN, 'map.yaml')))
img = cv2.imread(os.path.join(RUN, my['image']), cv2.IMREAD_GRAYSCALE)
res, (ox, oy, _) = my['resolution'], my['origin']
H, W = img.shape
extent = [ox, ox + W * res, oy, oy + H * res]
disp = np.full(img.shape, 1.0)                 # 빈 곳 흰색
disp[img < 100] = 0.15                          # 벽 진회색
disp[(img >= 100) & (img < 250)] = 0.88         # 모르는 곳 연회색

def draw_map(ax):
    ax.imshow(disp, cmap='gray', vmin=0, vmax=1, extent=extent, origin='upper', interpolation='nearest')
    if COURSE:
        c = COURSE
        ax.set_xlim(c.X0 - 0.4, c.X1 + 0.4); ax.set_ylim(-c.HALF_W - 0.4, c.HALF_W + 0.4)
        ax.add_patch(Rectangle((c.RAMP_X0, -c.HALF_W), c.RAMP_RUN, 2 * c.HALF_W, fc='#c9a46a', ec='none',
                               alpha=0.18, zorder=1.5))
        ax.add_patch(Rectangle((c.PLATEAU_X0, -c.HALF_W), c.X1 - c.PLATEAU_X0, 2 * c.HALF_W, fc='#c9a46a',
                               ec='none', alpha=0.38, zorder=1.5))
        ax.text(c.RAMP_X0 + c.RAMP_RUN / 2, -c.HALF_W + 0.25, f'오르막 {np.degrees(np.arctan2(c.PLATEAU_H, c.RAMP_RUN)):.0f}°',
                ha='center', fontsize=12, color='#5a4220', weight='bold', zorder=2.5,
                bbox=dict(boxstyle='round,pad=0.25', fc='white', ec='none', alpha=0.85))
        ax.text((c.PLATEAU_X0 + c.X1) / 2, -c.HALF_W + 0.25, f'고원 (높이 {c.PLATEAU_H * 100:.0f} cm)',
                ha='center', fontsize=12, color='#5a4220', weight='bold', zorder=2.5,
                bbox=dict(boxstyle='round,pad=0.25', fc='white', ec='none', alpha=0.85))
    else:
        ax.set_xlim(-3.3, 3.3); ax.set_ylim(-4.2, 4.2)
    ax.set_aspect('equal')
    ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values(): s.set_visible(False)
    for _, cx, cy, axis, wd, run, top, h in HILLS:
        half = top / 2 + run
        w_, h_ = (wd, 2 * half) if axis == 'y' else (2 * half, wd)
        ax.add_patch(Rectangle((cx - w_ / 2, cy - h_ / 2), w_, h_, fc='#c9a46a', ec='#8a6a3a', lw=1.2,
                               alpha=0.45, hatch='///', zorder=2))
        ax.text(cx, cy, f'언덕\n{h * 100:.0f} cm', ha='center', va='center', fontsize=10, color='#5a4220',
                weight='bold', zorder=2.5)

fol, ret = st == 'FOLLOW', st == 'RETURN'
t_follow0 = [a for a, s in ev if s == 'FOLLOW'][0]
t_ret0 = [a for a, s in ev if s == 'RETURN'][0]
t_done = [a for a, s in ev if s in ('DONE', 'FAILED')][0]
pm = (t >= t_follow0) & (t <= t_ret0)

# ---------- 그림 1: 지도 위 경로 ----------
fig, ax = plt.subplots(figsize=(17, 6.2) if COURSE else (9, 10))
draw_map(ax)
ax.plot(px[pm], py[pm], color=C_PERSON, lw=3, ls=(0, (1.5, 1.5)), solid_capstyle='round', zorder=3)
ax.plot(rx[fol], ry[fol], color=C_ROBOT, lw=3, solid_capstyle='round', zorder=4)
ax.plot(rx[ret], ry[ret], color=C_RETURN, lw=4, solid_capstyle='round', zorder=5)
ax.scatter(*home, marker='*', s=650, color='#ffffff', edgecolor=INK, lw=1.5, zorder=7)
ax.scatter(px[pm][-1], py[pm][-1], s=140, color=C_PERSON, edgecolor='white', lw=2, zorder=7)
ax.scatter(rx[ret][0], ry[ret][0], s=120, color=C_RETURN, edgecolor='white', lw=2, zorder=7)
def lab(x, y, s, c, tx, ty, ha='left'):
    ax.annotate(s, (x, y), (tx, ty), color=INK, fontsize=15, ha=ha, va='center', weight='bold',
                bbox=dict(boxstyle='round,pad=0.35', fc='white', ec=c, lw=2), zorder=9,
                arrowprops=dict(arrowstyle='-', color=c, lw=1.5))
def near(xs, ys, mask, tx, ty):
    idx = np.where(mask)[0]; k = idx[np.nanargmin(np.hypot(xs[idx] - tx, ys[idx] - ty))]; return xs[k], ys[k]
if COURSE:
    lab(home[0], home[1], '출발지 = 복귀 목표', INK, -1.2, -1.25)
    lab(px[pm][-1], py[pm][-1], '구조대원 정지', C_PERSON, 12.3, 1.3, ha='center')
    lab(rx[ret][0], ry[ret][0], '복귀 시작', C_RETURN, 10.9, -1.25, ha='center')
    lab(*near(px, py, pm, 2.3, -0.45), '구조대원 이동 경로', C_PERSON, 1.0, 1.35)
    lab(*near(rx, ry, fol, 6.5, 0.0), '로봇: 추종하며 지도 작성', C_ROBOT, 5.0, 1.35)
    lab(*near(rx, ry, ret, 3.0, 0.0), '로봇: 저장한 지도로 복귀', C_RETURN, 2.0, -1.25)
else:
    lab(home[0], home[1], '출발지 = 복귀 목표', INK, 0.15, -0.75)
    lab(px[pm][-1], py[pm][-1], '구조대원 정지 지점', C_PERSON, 0.55, 3.75)
    lab(rx[ret][0], ry[ret][0], '복귀 시작', C_RETURN, -2.0, 1.95)
    lab(*near(px, py, pm, -1.0, -2.9), '구조대원 이동 경로', C_PERSON, -1.5, -3.6)
    lab(*near(rx, ry, fol, -2.3, 0.0), '로봇: 추종하며 지도 작성', C_ROBOT, -1.75, -0.35)
    lab(*near(rx, ry, ret, -0.9, 0.9), '로봇: 저장한 지도로 복귀', C_RETURN, -0.35, 0.85)
ax.set_title('저장한 SLAM 지도 위의 이동 경로', fontsize=20, color=INK, loc='left', pad=12, weight='bold')
ax.text(0, -0.035, f'Gazebo 시뮬레이션 · 지도: Cartographer(라이다·IMU·주행거리) 5 cm 격자 · 복귀: Nav2 · '
        f'최종 출발지 오차 {summ["return"]["final_distance_from_home_m"]:.2f} m',
        transform=ax.transAxes, fontsize=11, color=INK2)
fig.tight_layout(); fig.savefig(os.path.join(OUT, 'fig1_map_paths.png'), dpi=200); plt.close(fig)

# ---------- 그림 2: 시간에 따른 거리 ----------
dhome = np.hypot(rx - home[0], ry - home[1])
fig, (a1, a2) = plt.subplots(2, 1, figsize=(13, 6.6), sharex=True, gridspec_kw={'hspace': 0.18})
edges = ev + [(t[-1], 'END')]
for ax in (a1, a2):
    for (s0, name), (s1, _) in zip(edges[:-1], edges[1:]):
        ax.axvspan(s0, s1, color=PHASE_BG.get(name, '#fff'), lw=0, zorder=0)
    ax.grid(axis='y', color='#e6e6e6', lw=0.8); ax.set_axisbelow(True)
for (s0, name), (s1, _) in zip(edges[:-1], edges[1:]):
    if name in PHASE_KO and s1 - s0 > 5:
        a1.text((s0 + s1) / 2, 1.04, PHASE_KO[name], transform=a1.get_xaxis_transform(), ha='center',
                fontsize=12, color=INK2, weight='bold')
m = (t >= t_follow0) & (t <= t_ret0)
d = np.where(m, dist, np.nan)
a1.plot(t, d, color=C_ROBOT, lw=2)
lost = m & ~track
a1.scatter(t[lost], np.full(lost.sum(), 0.15), marker='|', s=60, color='#999999', lw=1)
a1.axhline(1.5, color=INK, lw=1, ls='--')
a1.text(t_follow0 + 46, 1.38, '목표 거리 1.5 m', va='top', fontsize=11, color=INK)
a1.text(t_follow0 + 0.5, 0.32, '회색 눈금: 카메라 시야 밖(놓침)', fontsize=10, color=INK2)
a1.set_ylabel('구조대원까지 거리 (m)'); a1.set_ylim(0, 4.2)
a2.plot(t, dhome, color=C_ROBOT, lw=2)
a2.plot(np.where(ret | (st == 'DONE'), t, np.nan), np.where(ret | (st == 'DONE'), dhome, np.nan), color=C_RETURN, lw=2.6)
a2.annotate(f'{summ["return"]["final_distance_from_home_m"]:.2f} m', (t_done, dhome[t <= t_done][-1]),
            (t_done + 3, 1.0), fontsize=13, weight='bold', color=INK,
            arrowprops=dict(arrowstyle='-', color=C_RETURN))
a2.set_ylabel('출발지까지 거리 (m)'); a2.set_xlabel('시뮬레이션 시간 (s)'); a2.set_ylim(0, max(4.6, np.nanmax(dhome) * 1.12))
a2.set_xlim(t_follow0 - 5, t[-1])
fig.suptitle('임무 단계별 거리 변화', x=0.07, ha='left', fontsize=20, weight='bold', color=INK, y=1.0)
fig.savefig(os.path.join(OUT, 'fig2_timeline.png'), dpi=200, bbox_inches='tight'); plt.close(fig)

# ---------- 그림 3: 장면 4컷 ----------
cap = cv2.VideoCapture(os.path.join(RUN, 'demo.mp4'))
n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
t_frames0 = t[-1] - n / 10.0                       # 영상은 장면이 들어온 뒤부터 10 fps
def frame_at(ts):
    cap.set(cv2.CAP_PROP_POS_FRAMES, int(np.clip((ts - t_frames0) * 10, 0, n - 1)))
    ok, fr = cap.read(); return cv2.cvtColor(fr, cv2.COLOR_BGR2RGB)
t_mid, mid_title = t_follow0 + 30, '② 추종하며 지도 작성'
if COURSE:  # 고원 코스면 로봇이 오르막 한가운데 있는 순간
    k = np.where(fol & (rx >= COURSE.RAMP_X0 + COURSE.RAMP_RUN / 2))[0]
    if len(k):
        t_mid, mid_title = t[k[0]], f'② 오르막(약 7°)을 올라가며 지도 작성'
elif HILLS:   # 언덕 맵이면 로봇이 가장 큰 언덕 꼭대기에 있는 순간을 고른다
    _, cx, cy, axis, wd, run, top, h = max(HILLS, key=lambda e: e[7])
    u, v = (ry - cy, rx - cx) if axis == 'y' else (rx - cx, ry - cy)
    on = fol & (np.abs(u) <= top / 2 + 0.1) & (np.abs(v) <= wd / 2)
    if on.any():
        t_mid, mid_title = t[np.where(on)[0][0]], f'② 언덕(높이 {h * 100:.0f} cm) 넘으며 지도 작성'
shots = [(t_follow0 + 3, '① 구조대원 추종 시작'), (t_mid, mid_title),
         (t_ret0 + 6, '③ 지도 저장 후 자율 복귀'), (t_done + 1, '④ 출발지 도착')]
fig, axs = plt.subplots(2, 2, figsize=(16, 7.6), gridspec_kw={'wspace': 0.03, 'hspace': 0.12})
for ax, (ts, title) in zip(axs.ravel(), shots):
    ax.imshow(frame_at(ts)); ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values(): s.set_visible(False)
    ax.set_title(title, loc='left', fontsize=16, weight='bold', color=INK)
fig.savefig(os.path.join(OUT, 'fig3_keyframes.png'), dpi=170, bbox_inches='tight'); plt.close(fig)

# ---------- 그림 4: 핵심 수치 ----------
tiles = [(f'{mres["follow_distance_m"]:.1f} m', '추종 이동 거리', '구조대원을 따라간 거리'),
         (f'{summ["return"]["final_distance_from_home_m"]*100:.0f} cm', '복귀 오차', '도착 위치와 출발지 사이'),
         (f'{summ["return"]["duration_s"]:.0f} s', '복귀 시간', f'{summ["return"]["start_distance_from_home_m"]:.1f} m 떨어진 곳에서'),
         (f'{t_ret0 - [a for a, s in ev if s == "SAVE_MAP"][0]:.0f} s', '지도 저장 + 경로 준비', 'map.pgm/yaml 저장, Nav2 기동')]
fig = plt.figure(figsize=(16, 3.6)); fig.patch.set_facecolor('white')
for i, (big, name, sub) in enumerate(tiles):
    ax = fig.add_axes([0.01 + i * 0.2475, 0.06, 0.235, 0.88]); ax.axis('off')
    ax.add_patch(FancyBboxPatch((0.02, 0.02), 0.96, 0.96, boxstyle='round,pad=0,rounding_size=0.06',
                                fc='#f7f7f7', ec='#e2e2e2', lw=1, transform=ax.transAxes))
    ax.text(0.08, 0.80, name, fontsize=16, color=INK2, weight='bold', transform=ax.transAxes)
    ax.text(0.08, 0.40, big, fontsize=42, color=INK, weight='bold', transform=ax.transAxes)
    ax.text(0.08, 0.13, sub, fontsize=12, color=INK2, transform=ax.transAxes)
fig.savefig(os.path.join(OUT, 'fig4_kpi.png'), dpi=200); plt.close(fig)

# ---------- 애니메이션: 지도 위 경로가 그려지는 영상 (4배속) ----------
if COURSE:
    fig, ax = plt.subplots(figsize=(14.4, 6.0)); fig.subplots_adjust(0.01, 0.13, 0.99, 0.90)
else:
    fig, ax = plt.subplots(figsize=(7.2, 8.4)); fig.subplots_adjust(0.02, 0.08, 0.98, 0.93)
from matplotlib.lines import Line2D
fig.legend([Line2D([], [], color=C_PERSON, lw=3, ls=(0, (1.5, 1.5))), Line2D([], [], color=C_ROBOT, lw=3),
            Line2D([], [], color=C_RETURN, lw=4),
            Line2D([], [], marker='*', ms=16, color='white', mec=INK, ls='')],
           ['구조대원', '로봇(추종)', '로봇(복귀)', '출발지'], loc='lower center', ncol=4, frameon=False,
           fontsize=12, labelcolor=INK2)
fig.canvas.draw()
writer = cv2.VideoWriter(os.path.join(OUT, 'anim_map_paths.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), 20,
                         fig.canvas.get_width_height())
frames_gif = []
for k, tk in enumerate(np.arange(t_follow0 - 1, t_done + 3, 0.2 * 4 / 4 * 1.0 * 0.4 * 2.5)):  # 0.2s 간격 → 20fps 로 4배속
    ax.cla(); draw_map(ax)
    s = t <= tk
    ax.plot(px[pm & s], py[pm & s], color=C_PERSON, lw=3, ls=(0, (1.5, 1.5)))
    ax.plot(rx[fol & s], ry[fol & s], color=C_ROBOT, lw=3)
    ax.plot(rx[ret & s], ry[ret & s], color=C_RETURN, lw=4)
    ax.scatter(*home, marker='*', s=500, color='white', edgecolor=INK, lw=1.5, zorder=7)
    i = np.where(s)[0][-1]
    if tk <= t_ret0: ax.scatter(px[i], py[i], s=160, color=C_PERSON, edgecolor='white', lw=2, zorder=8)
    ax.scatter(rx[i], ry[i], s=160, color=C_RETURN if st[i] in ('RETURN', 'DONE') else C_ROBOT,
               edgecolor='white', lw=2, zorder=8)
    ax.set_title(f'{PHASE_KO.get(st[i], st[i])}   t = {t[i]:.0f} s', loc='left', fontsize=17, weight='bold', color=INK)
    fig.canvas.draw()
    im = np.asarray(fig.canvas.buffer_rgba())[:, :, :3]
    writer.write(cv2.cvtColor(im, cv2.COLOR_RGB2BGR))
    if k % 2 == 0: frames_gif.append(im.copy())
writer.release(); plt.close(fig)
from PIL import Image
pal = Image.fromarray(frames_gif[-1]).quantize(colors=96)
ims = [Image.fromarray(f).quantize(palette=pal, dither=Image.Dither.NONE) for f in frames_gif]
ims[0].save(os.path.join(OUT, 'anim_map_paths.gif'), save_all=True, append_images=ims[1:], duration=100, loop=0)
print('done', os.listdir(OUT))
