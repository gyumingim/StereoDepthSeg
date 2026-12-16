# StereoDepthSeg

Galaxy S24 의 뒤쪽 렌즈 두 개와 IMU 로 **거리·물체·공간을 3D 로 재는** 프로젝트. 기본 브랜치는 `gyumingim`.

| 부분 | 하는 일 | 문서 |
|---|---|---|
| `scan3d/` | **공간 스캐너.** 폰 영상+IMU → 위치 추적(OpenVINS) → 깊이(Fast-FoundationStereo) → 3D 맵 → 웹 뷰어 | [scan3d/README.md](scan3d/README.md) |
| `phone_stereo/` + `z_phone_*.py` | 두 렌즈로 물체까지의 거리·크기 재기 (YOLO 분할 포함), 안드로이드 앱 | [phone_stereo/README.md](phone_stereo/README.md) |
| `z_*.py`, `lib_*.py` | 초기 버전: 웹캠으로 두 장 찍어 깊이 구하기 | [doc_HOW_TO_RUN.md](doc_HOW_TO_RUN.md) |

## 준비물

- Galaxy S24 (렌즈 번호 2 = 초광각, 5 = 광각). 다른 폰은 `--list` 로 렌즈를 다시 확인하고 보정해야 한다
- NVIDIA GPU (RTX 4060, RTX 5080 에서 사용), Windows + WSL Ubuntu 22.04 또는 Ubuntu
- `adb`, 폰의 USB 디버깅

모델 가중치와 가상환경, 녹화 원본은 저장소에 없다. `requirements.txt` 와 `tools/setup_ffs.sh` 로 다시 만든다.

## 1. 폰 없이 화면만 보기

```bash
python scan3d/preview_server.py      # 가짜 데이터 → http://localhost:8796
```

## 2. 공간 스캐너

```bash
bash scan3d/setup.sh                 # OpenVINS 브리지 등 준비 (WSL 은 scan3d/setup_scanner_wsl.sh 도 참고)
bash scan3d/run_scan.sh              # 웹 화면 http://localhost:8795
```

1. 폰을 연결하고 웹에서 **스캔 시작**을 누른다.
2. **처음 2초는 폰을 완전히 멈춘다.** 위치 추적이 이때 자리를 잡는다.
3. 천천히 움직인다 (회전은 초당 약 35~57° 이하, 거리 0.3~2.5 m, 무늬가 있는 곳).
4. **정지** 후 저장하거나, 폰에 녹화해 두었다가 PC 에서 더 정밀하게 복원한다 (`scan3d/replay.py`).

폰 연결 방식(USB/무선)과 오류 해결은 [scan3d/OPERATIONS.md](scan3d/OPERATIONS.md), WSL 에서 우분투로 옮기기는 [scan3d/MIGRATE_UBUNTU.md](scan3d/MIGRATE_UBUNTU.md).

> 스크립트 일부에 만든 사람 PC 의 경로와 adb 위치가 적혀 있다. 다른 PC 에서는 `scan3d/phone_link.py` 의 `find_adb`, `scan3d/win_relay.py` 의 `adb_exe`, `scan3d/start_scanner.ps1` 부터 확인할 것.

## 3. 물체 거리 재기

```bash
python z_phone_stereo.py --install --list          # 앱 설치 + 렌즈 확인
./venv_ffs/bin/python z_phone_stereo.py \
  --physical 2 5 --calib-stereo calib_phone_pair.json \
  --yolo seg --rgbd-viewer --out phone_stereo/runs/my_view
```

뷰어: 드래그 회전, 휠 확대, 클릭하면 거리·XYZ, **F** 화면 고정, **E** 내보내기, **Q** 종료.
다른 폰이라면 `z_phone_calib.py` 로 체커보드 보정을 먼저 한다. 이 저장소의 `calib_phone_pair.json` 은 만든 사람 폰의 값이다.

## 구조

```
scan3d/
  scan3d.py web_server.py web/   본체와 웹 화면
  phone_link.py win_relay.py     폰 연결
  ov_bridge/                     OpenVINS 연결 (C++)
  motion_rect.py depth_fuse.py   움직임 보정, 깊이 합치기
  tsdf_map.py voxel_map.py esdf_map.py   3D 맵
  recording.py replay.py sfm_recon.py    녹화와 정밀 복원
  imu_learn/                     IMU 학습 실험
  runs/                          실험 기록과 측정값
  SPEC.md RECORDING_FORMAT.md    인터페이스·녹화 형식
phone_stereo/android, arlat, ispprobe    폰 앱 (카메라·지연 측정)
```

검사: `python z_selftest.py`, `phone_stereo/test_*.py`

## 현재 상태

- 두 렌즈 보정 완료 (재투영 오차 0.261 px). 보드 기준 0.34~0.45 m 에서 거리 오차 중앙값 1.8 %.
- 녹화 → 복원, 웹 뷰어, 재위치가 동작한다.

## 한계

- 두 렌즈 간격이 **15.5 mm** 로 매우 짧다. 0.5 px 오차가 1 m 에서 약 7 cm, 2 m 에서 약 28 cm 오차가 된다.
- 맵의 벽 두께가 약 11 cm 로 번진다. 정밀 복원의 병목은 위치가 아니라 깊이 잡음이다.

## 이어서 할 일 ([scan3d/ROADMAP.md](scan3d/ROADMAP.md))

1. **실제 크기 검증**: 줄자나 ArUco 로 맵 크기를 확인한다. 한 녹화에서 추적 값과 렌즈 간격 값이 11 % 달랐다.
2. 단안 깊이 모델로 모양을, 스테레오·VIO 로 크기를 잡는 방식 시험.
3. 실내 드론용으로 폰 안에서 위치 추적과 장애물 지도를 돌리는 구조 ([indoor-drone](https://github.com/gyumingim/indoor-drone)).

새로 합류하면 [CLAUDE.md](CLAUDE.md)(구조·명령 요약) → [scan3d/README.md](scan3d/README.md) → [STATUS.md](STATUS.md) 순서로 읽는다.
