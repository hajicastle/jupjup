# Sweep Visualizer — 원래 순찰 경로의 생성 과정

ROS2, MuJoCo, YOLO를 실행하지 않고 기존 `--fixed-astar`의 회색 점선 생성 알고리즘을 단계별로 확인하는 독립 프로젝트입니다. 기존 Capstone 코드를 변경하지 않습니다.

## 최초 1회: 원본 코드와 지도 가져오기

이 ZIP을 `~/jupjup/jupjup-tools/sweep_visualizer`에 풀었다고 가정합니다. 기존 프로젝트의 `feature/local-astar-obstacle-sim` 브랜치(commit `4508126`과 호환되는 버전)와 기존 Calibration 파일이 필요합니다.

```bash
cd ~/jupjup/Capstone2_project
source Mujoco/env.sh
.venv/bin/python ~/jupjup/jupjup-tools/sweep_visualizer/import_original.py "$PWD"
```

가져오는 파일: `fixed_route.py`, `footprint_map.py`, `patrol_core.py`. 이 세 파일은 수정 없이 `original/`에 복사됩니다. `map.json`에는 원본 설정의 지도 경계, 기존 중앙 상자, 실제 변환된 Footprint, 해상도, 안전 여유, axle offset, 카메라 관측 폭 및 기본 시뮬레이터 시작 위치가 저장됩니다. 원본의 `load_patrol_calibration()`을 호출해 bin 기준 Footprint를 base 좌표계로 변환합니다. 새 빨간 상자는 처음부터 알려진 장애물이 아니므로 초기 경로에는 넣지 않습니다. 실제 ArUco 위치 추정값을 동일하게 재현하려면 `--start` 옵션에 그 값을 입력해야 합니다.

## 독립 실행

기본 지도는 Map Editor의 `Save to this laptop`으로 저장한 `../map_editor_v2/map.json`이며 첫 화면은 7단계입니다. Pi 연결이 필요 없습니다. 예전 import 시 생성된 `map.json`을 사용하려면 이 폴더에서 `python viewer.py --map-json map.json`으로 명시하세요.

새 터미널에서 (기존 ROS 환경을 source하지 않아도 됨):

```bash
cd ~/jupjup/jupjup-tools/sweep_visualizer
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python viewer.py
```

GUI가 없는 Linux 환경에서는 `python3-tk` 설치가 필요할 수 있습니다. GUI 없이 이미지 생성도 가능:

```bash
MPLBACKEND=Agg python viewer.py --export stages
```

다른 시작 위치로 실행 (단위 m, deg):

```bash
python viewer.py --start -0.64 -0.64 45
```

해당 자세의 Footprint가 안전하지 않으면 오류가 표시됩니다. 실제 ArUco 위치는 `pose_map=[x,y,yaw_rad]`의 yaw를 degree로 변환하여 입력합니다.

## 화면 조작

`Next` / `Previous`, 키보드 좌우 화살표 또는 Stage 슬라이더로 단계를 바꿉니다. 5단계에서는 Component와 Pattern 버튼으로 각 영역의 8개 탐색 패턴을 비교합니다. 6~7단계에서는 Component 버튼으로 실제 방문 순서의 선택된 영역을 바꿉니다.

1. 원래 지도, 로봇 Footprint, 시작 위치
2. 지도 격자
3. 방향별 이동 가능 영역과 보수적인 전체 회전 가능 영역
4. 4-neighbor connected components
5. 8가지 sweep pattern 후보 (축/행 방향/첫 이동 방향)
6. 실제 선택된 진입점, 후보 진입점, 진입 경로
7. 실제 선택된 탐색선 및 A*로 연결한 경로, 비용 비교
8. 실제 component 방문 순서 및 안전하게 가능한 경우의 출발점 복귀
9. 최종 회색 점선, Waypoint, 전체 길이와 누락 셀 개수

## 구현 및 재현 범위

- `viewer.py`: 시각화 및 조작 UI.
- `trace_plan.py`: 원본 `build_sweep()`와 `component_sweep()`의 선택 과정만 Python trace로 기록. 원본 함수의 경로 생성 및 충돌 검사를 변경하지 않습니다. 원본 함수의 소스 구조가 바뀌면 호환 오류를 발생시킵니다.
- `import_original.py`: 원본 환경에서 geometry 및 알고리즘 가져오기.
- `map.json`과 `original/`: 가져오기 실행 시 생성됩니다. 이후에는 기존 프로젝트 없이 실행할 수 있습니다.
- `requirements.txt`: 독립 실행에는 NumPy, Matplotlib만 필요합니다.

비용은 원본 `route_cost`의 거리/속도 + 회전량/각속도입니다. 카메라의 실제 투영 영역을 최적화하는 알고리즘은 아닙니다. 기존의 시간 제한이 있는 A* 연결은 실행 환경, 시작 자세 및 tracing overhead에 따라 원래 실행과 다른 결과를 낼 수 있습니다. 시각화는 계획이지 실제 이동 궤적이나 탐색 완료 영역이 아닙니다.
