# jupjup

개인용 로봇 실험 및 지도 편집 도구. 팀 저장소 `taehoon-kai/Capstone2_project`와 분리하여 관리합니다. 이 저장소는 기존 운영 코드, 모터 펌웨어 또는 ROS2를 대체하지 않습니다.

| 폴더 | 역할 |
| --- | --- |
| `map_editor_v2/` | Pi의 맵 설정 편집, ArUco 상자 검증, 단계별 탐색 미리보기 |
| `front_aruco_accuracy/` | RGB2 및 고정 15cm ArUco 기반 이동 정확도 측정 |
| `sweep_visualizer/` | 기존 탐색 알고리즘 1~9단계 시각화 |

## 노트북

```bash
cd ~/jupjup/jupjup-tools
sudo apt install python3-tk
python3 map_editor_v2/map_editor.py --host pi5@YOUR_PI_IP
```

지도 GUI의 기본 sweep 경로는 이 저장소 내부의 `sweep_visualizer/`입니다. 기존 팀 프로젝트에서 필요한 원본 모듈을 가져오는 방법은 `sweep_visualizer/README.md`를 참조하세요. 원본 파일은 Git에 넣지 않습니다. 이미 로컬에서 가져온 경우 `--sweep-dir ~/jupjup/sweep_visualizer`로 이전 폴더를 사용할 수 있습니다.

## Pi 실험 코드 전송

기존 Pi의 실험 설정을 덮어쓰지 않기 위해 별도의 소스 디렉터리를 사용합니다. 초기 설치 및 실행은 `front_aruco_accuracy/README.md` 참조. 기존 `~/front_aruco_accuracy`의 실측 보정값이나 사용자 수정본은 자동으로 복사하거나 변경하지 않습니다.

## Git 업데이트

```bash
cd ~/jupjup/jupjup-tools
git status
git pull --ff-only
```

기존 로컬 수정은 확인 후 별도로 커밋하거나 백업하세요. 결과 CSV, 사진, 보정 파일, SSH 키, 팀 프로젝트 원본 코드는 커밋하지 않습니다. 기본 JSON 설정은 템플릿이며, Pi에서 `import_config.py --write`를 실행하면 변경되므로 개인 실측 설정을 기본값으로 커밋하기 전에 반드시 `git diff`를 확인하세요.

## 설치

기존 팀 저장소를 보호하기 위해 개인 도구를 별도 폴더에 clone합니다.

```bash
cd ~/jupjup
git clone https://github.com/hajicastle/jupjup.git jupjup-tools
cd jupjup-tools
```

`YOUR_PI_IP`는 실제 Pi의 IP 주소로 바꾸세요. 실제 Pi 설정 및 실험 결과는 저장소에 올리지 마세요.

## 검증 범위

이 패키지는 앞서 배포한 ZIP의 최신 소스들을 모아 지도 GUI의 기본 시각화 경로만 수정한 것입니다. 팀 저장소의 원본 알고리즘과 실제 Pi 로컬 설정은 포함하지 않습니다. 실제 로봇 주행이나 SSH 연동은 별도로 검증해야 합니다.

## 로컬 지도 동기화 및 7단계 실행

Map Editor의 `Save to robot (Pi)` / `Save to this laptop` 체크박스를 선택하고 `Save selected destinations`를 누르세요. 로봇 지도는 불러올 때 우선하며, 노트북 지도는 별도 `map_editor_v2/map.json`에 저장됩니다(Git 제외). 두 곳에 저장하면 동일한 맵 정보로 저장됩니다. `Run saved local sweep (Stage 7)`은 Pi 없이 로컬 파일을 사용합니다. 터미널에서도 실행할 수 있습니다.

```bash
sweep_visualizer/.venv/bin/python map_editor_v2/sweep_live.py
```

원본 모듈이 예전 폴더에 있으면 `--original-dir ~/jupjup/sweep_visualizer`를 추가하세요. 실제 운영 알고리즘과 기존 단계별 시각화 알고리즘은 서로 다릅니다.

## BCD vs legacy exploration

The map editor now offers `fixed-y` (default), `online`, `offline`, `axis`, `bcd`, `legacy`, and `compare` for the saved local
map. BCD is a new laptop-only planner with one scan axis per decomposed region;
legacy remains selectable. See `map_editor_v2/README.md` for command-line
options and metric definitions. The actual Pi patrol is unchanged.

Online simulator: `sweep_visualizer/.venv/bin/python map_editor_v2/sweep_live.py --algorithm online` and click Run. See map_editor_v2/README.md for the simulation assumptions.

Offline camera set cover + TSP viewer: `sweep_visualizer/.venv/bin/python map_editor_v2/sweep_live.py --algorithm offline --stage 7`. See the map editor README for the nine stages and assumptions.

Fixed Y: `sweep_visualizer/.venv/bin/python map_editor_v2/sweep_live.py --algorithm fixed-y --stage 7`. Exact 0.168 m lane spacing in world coordinates, no coverage-repair lines.

Live Pi camera preview is available in Map Editor (RGB2 navigation / RGB1 arm) via the existing SSH connection. Install laptop packages `python3-pil python3-pil.imagetk`; click Start camera. See map_editor_v2/README.md.
