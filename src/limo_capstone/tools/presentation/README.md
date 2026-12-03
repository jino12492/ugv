# 발표용 그림·영상 만들기

시뮬레이션 결과 폴더(`output_dir`)에서 그림과 영상을 만든다. 필요: numpy, opencv, matplotlib, pyyaml, Pillow, Noto Sans CJK 글꼴.

```bash
# 그림 4장 + 지도 위 경로 애니메이션 (gif/mp4)
python3 make_figures.py <결과 폴더> <출력 폴더>                                   # 평지 방
python3 make_figures.py <결과 폴더> <출력 폴더> --terrain ../make_follow_world.py  # 언덕 방
python3 make_figures.py <결과 폴더> <출력 폴더> --course ../make_course_world.py   # 고원 코스

# 고원 코스: 로봇을 따라 확대하는 영상 (1920x1080, 기본 2배속)
python3 make_zoom_video.py <결과 폴더> <출력.mp4> ../make_course_world.py 2
```

| 출력 | 내용 |
|---|---|
| `fig1_map_paths.png` | 저장한 지도 위 구조대원·추종·복귀 경로 |
| `fig2_timeline.png` | 단계별 구조대원까지 거리, 출발지까지 거리 |
| `fig3_keyframes.png` | demo.mp4 에서 고른 4컷 |
| `fig4_kpi.png` | 추종 거리, 복귀 오차·시간 |
| `anim_map_paths.gif/.mp4` | 지도 위 경로가 그려지는 애니메이션 |

OpenCV 가 쓰는 mp4v 코덱은 PowerPoint·브라우저에서 안 열릴 수 있다. 발표에 쓸 때는 H.264 로 바꾼다:
`ffmpeg -i in.mp4 -c:v libx264 -pix_fmt yuv420p -crf 20 out.mp4`
