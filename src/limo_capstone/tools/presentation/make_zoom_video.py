#!/usr/bin/env python3
"""고원 코스 실행 결과로 '로봇을 따라 확대하는' 발표용 영상을 만든다.

사용: python3 make_zoom_video.py <결과 폴더> <출력 mp4> <make_course_world.py 경로> [배속=2]

demo.mp4 왼쪽 칸(위에서 본 고정 카메라 960x720)에서 로봇·구조대원의 실제 위치(timeline.csv)를
카메라 식으로 화면 좌표로 바꿔, 그 주변을 잘라 크게 보여 준다. 오른쪽에는 전체 장면(확대 영역 표시),
실시간 SLAM 지도, 로봇 카메라를 둔다.
"""
import csv
import importlib.util
import math
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

RUN, OUT, GEN = sys.argv[1], sys.argv[2], sys.argv[3]
SPEED = float(sys.argv[4]) if len(sys.argv) > 4 else 2.0
spec = importlib.util.spec_from_file_location('mcw', GEN)
C = importlib.util.module_from_spec(spec)
spec.loader.exec_module(C)

# 위쪽 카메라: world 파일의 overview_cam pose 와 화각을 그대로 읽는다
world = open(GEN.replace('tools/make_course_world.py', 'worlds/follow_course.world')).read()
import re  # noqa: E402
blk = world[world.index('<model name="overview_cam">'):]
cx_, cy_, cz_, _, pitch, yaw = map(float, re.search(r'<pose>([^<]+)</pose>', blk).group(1).split())
hfov = float(re.search(r'<horizontal_fov>([^<]+)</horizontal_fov>', blk).group(1))
IW, IH = 960, 720
F = (IW / 2) / math.tan(hfov / 2)
fwd = np.array([math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), -math.sin(pitch)])
left = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
up = np.cross(fwd, left)
CAM = np.array([cx_, cy_, cz_])


def project(x, y, z):
    d = np.array([x, y, z]) - CAM
    depth = d @ fwd
    return IW / 2 - F * (d @ left) / depth, IH / 2 - F * (d @ up) / depth


rows = list(csv.DictReader(open(f'{RUN}/timeline.csv')))
fv = lambda r, k: float(r[k]) if r[k] not in ('', None) else math.nan  # noqa: E731
T = np.array([fv(r, 'sim_time') for r in rows])
RX, RY = np.array([fv(r, 'robot_x') for r in rows]), np.array([fv(r, 'robot_y') for r in rows])
PX, PY = np.array([fv(r, 'person_x') for r in rows]), np.array([fv(r, 'person_y') for r in rows])
ST = [r['state'] for r in rows]

cap = cv2.VideoCapture(f'{RUN}/demo.mp4')
n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
t_frames0 = T[-1] - n / 10.0
t_follow = T[ST.index('FOLLOW')]
t_end = T[-1]

FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
try:
    f_big, f_mid, f_small = (ImageFont.truetype(FONT, s) for s in (34, 22, 18))
except OSError:
    f_big = f_mid = f_small = ImageFont.load_default()
PHASE = {'WAIT_TARGET': ('대기', (150, 150, 150)), 'FOLLOW': ('① 구조대원 추종 + 지도 작성', (37, 125, 224)),
         'SAVE_MAP': ('② 지도 저장', (120, 120, 120)), 'RETURN': ('③ 저장한 지도로 자율 복귀', (0, 184, 148)),
         'DONE': ('④ 출발지 도착', (0, 184, 148))}

OW, OH = 1920, 1080
ZW, ZH = 1360, 1020          # 확대 화면
CROP_W = 400                 # 원본에서 잘라 낼 폭 (3.4배 확대)
CROP_H = CROP_W * ZH // ZW
RW = OW - ZW - 60            # 오른쪽 칸 폭
# 10 fps 원본 프레임을 하나씩 쓰고 fps 를 10*SPEED 로 두어 배속한다
out = cv2.VideoWriter(OUT, cv2.VideoWriter_fourcc(*'mp4v'), 10.0 * SPEED, (OW, OH))

center = None
k0 = max(0, int((t_follow - 2 - t_frames0) * 10))
cap.set(cv2.CAP_PROP_POS_FRAMES, k0)
for k in range(k0, n):
    ok, fr = cap.read()
    if not ok:
        break
    ts = t_frames0 + k / 10.0
    i = int(np.clip(np.searchsorted(T, ts), 0, len(T) - 1))
    ov = fr[:IH, :IW]
    rz = C.ground_height(RX[i]) + 0.12
    ru, rv = project(RX[i], RY[i], rz)
    pu, pv = project(PX[i], PY[i], C.ground_height(PX[i]) + 0.9)
    st = ST[i]
    if st == 'FOLLOW' and math.hypot(RX[i] - PX[i], RY[i] - PY[i]) < 4.0:
        tgt = np.array([(ru + pu) / 2, (rv + pv) / 2])
    else:
        tgt = np.array([ru, rv])
    center = tgt if center is None else 0.92 * center + 0.08 * tgt
    x0 = int(np.clip(center[0] - CROP_W / 2, 0, IW - CROP_W))
    y0 = int(np.clip(center[1] - CROP_H / 2 + 20, 0, IH - CROP_H))
    zoom = cv2.resize(ov[y0:y0 + CROP_H, x0:x0 + CROP_W], (ZW, ZH), interpolation=cv2.INTER_CUBIC)

    canvas = np.full((OH, OW, 3), 245, np.uint8)
    canvas[40:40 + ZH, 20:20 + ZW] = zoom
    # 오른쪽: 전체 장면(확대 영역 사각형), SLAM 지도, 로봇 카메라
    full = ov.copy()
    cv2.rectangle(full, (x0, y0), (x0 + CROP_W, y0 + CROP_H), (40, 200, 255), 3)
    fh = RW * IH // IW
    xr = ZW + 40
    canvas[50:50 + fh, xr:xr + RW] = cv2.resize(full, (RW, fh), interpolation=cv2.INTER_AREA)
    slam = fr[0:360, 960:1600]
    sh = RW * 360 // 640
    y2 = 50 + fh + 40
    canvas[y2:y2 + sh, xr:xr + RW] = cv2.resize(slam, (RW, sh), interpolation=cv2.INTER_AREA)
    cam = fr[360:720, 960:1600]
    y3 = y2 + sh + 40
    canvas[y3:y3 + sh, xr:xr + RW] = cv2.resize(cam, (RW, sh), interpolation=cv2.INTER_AREA)

    img = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
    d = ImageDraw.Draw(img)
    # 확대 화면 안 꼬리표
    def tag(u, v, text, color, dy):
        zx = 20 + (u - x0) * ZW / CROP_W
        zy = 40 + (v - y0) * ZH / CROP_H
        if 20 < zx < 20 + ZW and 40 < zy + dy < 40 + ZH:
            tw = d.textlength(text, font=f_mid)
            bx, by = zx - tw / 2 - 10, zy + dy - 18
            d.rounded_rectangle((bx, by, bx + tw + 20, by + 36), 8, fill=(255, 255, 255), outline=color, width=3)
            d.text((bx + 10, by + 3), text, font=f_mid, fill=(25, 25, 25))
            d.line((zx, zy + dy + 18, zx, zy - 8), fill=color, width=3)
    tag(ru, rv, '로봇 (LIMO)', (37, 125, 224) if st in ('WAIT_TARGET', 'FOLLOW', 'SAVE_MAP') else (0, 184, 148), -70)
    if st in ('WAIT_TARGET', 'FOLLOW', 'SAVE_MAP'):
        tag(pu, pv, '구조대원', (244, 114, 48), -120)
    name, col = PHASE.get(st, (st, (0, 0, 0)))
    d.rounded_rectangle((36, 56, 36 + d.textlength(name, font=f_big) + 40, 56 + 56), 10, fill=col)
    d.text((56, 60), name, font=f_big, fill=(255, 255, 255))
    terrain = '평지' if RX[i] < C.RAMP_X0 else ('오르막 7°' if RX[i] < C.PLATEAU_X0 else f'고원 (높이 {C.PLATEAU_H * 100:.0f} cm)')
    info = f'시뮬레이션 {ts:5.1f} s   ·   로봇 위치: {terrain}   ·   {SPEED:.0f}배속'
    d.rounded_rectangle((36, 40 + ZH - 56, 36 + d.textlength(info, font=f_small) + 30, 40 + ZH - 16), 8, fill=(0, 0, 0))
    d.text((51, 40 + ZH - 52), info, font=f_small, fill=(255, 255, 255))
    for txt, yy in (("전체 장면 (노란 상자 = 확대 영역)", 22), ('실시간 SLAM 지도 (Cartographer)', y2 - 30),
                    ('로봇 카메라', y3 - 30)):
        d.text((xr, yy), txt, font=f_small, fill=(70, 70, 70))
    out.write(cv2.cvtColor(np.asarray(img), cv2.COLOR_RGB2BGR))
    if ST[i] == 'DONE' and ts > t_end - 0.5:
        break
out.release()
print('saved', OUT, 'frames from', k0)
