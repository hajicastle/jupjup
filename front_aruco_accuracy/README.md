# 정면 RGB2 + 고정 15cm ArUco: 로봇 주행 정확도 독립 실험

Pi OS에서 실행. 노트북은 SSH 터미널과 결과 분석에만 사용한다. ROS2/Docker/Hailo/YOLO/Patrol 불필요. Pico 펌웨어를 변경하지 않는다. RGB2 카메라로 고정 마커를 출발/도착 때 각각 관측하고 solvePnP로 바퀴축 중심의 SE(2) 상대 위치를 계산한다. 이동 중에는 마커가 보이지 않아도 된다. 따라서 **장애물 회피 기능은 없다**. 넓은 공간에서 물리적 정지 수단을 준비하고, 바퀴를 들어 올려 방향 및 정지를 먼저 확인한다.

## 1. 노트북에서 Pi로 복사

압축을 `~/jupjup/jupjup-tools/front_aruco_accuracy`에 풀고 (경로에 맞춰 수정):

```bash
cd ~/jupjup
scp -r front_aruco_accuracy capstone-pi:~/
ssh capstone-pi
```

## 2. Pi 호스트 준비 (컨테이너 아님)

기존 모터/카메라 프로세스를 모두 종료해야 한다. 기존 patrol이 실행 중인 경우에만 다음 기존 종료 명령 사용:

```bash
cd ~/capstone2/source
bash deploy/pi.sh patrol --stop
bash deploy/pi.sh patrol --status
```

`active: false` 확인. 별도로 실행 중인 wheel bridge, motor-debug, 카메라 서버도 종료한다. 기존 Docker 서비스가 장치를 점유하지 않는지 확인:

```bash
docker ps
sudo fuser -v /dev/ttyACM0
ls -l /dev/ttyACM* /dev/serial/by-id/
rpicam-hello --list-cameras
```

포트 점유 중이면 진행하지 말 것. `sudo`로 실험 코드를 실행하는 대신 필요시 사용자를 dialout 그룹에 추가하고 재로그인한다. 실제 Pico 장치 경로를 robot_config.json에 지정한다. `/dev/serial/by-id/...` 권장.

```bash
cd ~/front_aruco_accuracy
sudo apt update
sudo apt install python3-picamera2 python3-opencv python3-numpy python3-serial python3-yaml
python3 -c 'import cv2, serial, picamera2; print(cv2.__version__, hasattr(cv2,"aruco"))'
```

ArUco가 False라면 OS OpenCV의 contrib 지원이 필요하다. Picamera2/libcamera와 충돌할 수 있는 임의 pip 업그레이드는 피한다. 필요하면 `python3 -m venv --system-site-packages .venv` 환경에서 OpenCV contrib를 별도로 설치하고 호환성 확인. 기존 Pi OS에 설치되어 있으면 apt 재설치 불필요.

## 3. 실제 설정 불러오기 (선택, 추천)

기본값은 GitHub `feat/pi-deploy` commit `88777cb0a6d5a169ea44d2c8e71b41aa84f930f1`의 예시 설정에 근거한다. 실제 로봇의 local YAML을 복사하지 않아도 독립 실행되지만, 값이 다를 수 있다. Pi 로컬 파일에서 값을 읽으려면:

```bash
python3 import_config.py
python3 import_config.py --write
```

첫 명령은 미리보기, 두 번째는 새 프로젝트 JSON만 변경하며 기존 소스는 읽기만 한다. `.before_import` 백업 생성. 로컬 설정 구조가 다른 경우 직접 JSON 수정. `camera_config.json`의 `device_id`는 RGB2 실제 장치 ID와 같아야 한다. `rotate_180`은 기존 RGB2의 뒤집힘 보정, `lens_position`은 고정 초점(기본 2.0 dioptres, 약 0.5m); 실제 촬영 거리에 맞게 확인. 물리 카메라 방향이 실제와 다르면 extrinsic 값 수정. 기본 optical frame은 수평 전방, 오른쪽 x/아래 y/전방 z이고, 카메라 광학 중심은 바퀴축 중점보다 6cm 앞. z 원점은 base_link 높이이며 평면 이동량에 영향 없다.

```bash
python3 robot.py --probe
```

정상 STOP/OK telemetry가 확인되면 `ready` 출력. HALT는 fault를 지우지 않는다. Fault 발생 시 원인을 확인하고 기존 복구 절차를 따른다. 펌웨어 변경/재업로드 불필요. Pico와 serial을 동시에 사용하는 프로세스가 없어야 한다.

## 4. ArUco 설치

15cm는 흰 여백을 제외한 검은 사각형 외곽 길이. 정확히 실측한다. 기본 DICT_6X6_1000 / ID 1 (기존 브랜치 설정). 다르면 `--dictionary DICT_4X4_50 --marker-id 0` 등 실제 인쇄물 설정 사용. 세워서 고정하고 위/아래 방향이 바뀌지 않게 한다. 마커를 움직이거나 실험 전후 다른 위치/다른 ID를 관측하면 안 된다. 기본 측정은 단일 마커. 시작과 종료 위치에서 마커가 카메라의 중앙 부근에 보여야 하며 로봇 전체가 마커/수거함에 접근할 수 있는 충분한 여유를 확보한다. RGB2가 낮게 장착되어 있으므로 실제 시야에 맞춰 높이를 조정한다. 회전 후 ArUco가 보이지 않으면 실패 기록만 남고 자동 보정하지 않는다.

## 5. 인식 먼저 확인 (모터 없음)

```bash
python3 measure.py --preview --allow-nominal
```

새 폴더 `results/<시간>/preview.jpg`와 pose 출력. nominal K는 기존 코드와 같은 66도 화각 기반이며 왜곡 0으로 근사. 실제 정확도를 평가할 때는 반드시 실측 보정 권장. `--allow-nominal`을 사용한 결과에는 `nominal_unvalidated` 표시. 이 옵션 없이는 intrinsics.json이 없을 때 실행하지 않는다.

### 실측 카메라 내부 파라미터 (추천)

9×6 내부 코너 (10×7 칸) 체커보드를 준비. 칸 길이 25mm는 예시이며 정확한 실측값 사용. 서로 다른 거리/기울기/영상 모서리를 포함해 18장 촬영. 카메라 모드와 초점은 실험과 동일하게 유지한다.

```bash
python3 calibrate.py --cols 9 --rows 6 --square-mm 25 --views 18
python3 measure.py --preview
```

보정 결과는 `intrinsics.json`에 저장. 모드/회전/초점/카메라 ID 불일치 시 재보정. 실측 카메라 장착 변환까지 자동 보정하지는 않는다. 수평/정면과 6cm 오프셋이 실제와 다른 경우 camera_config.json을 수정한다. 검증: 로봇을 정확히 10~20cm 이동시켜 ArUco 측정값과 비교하고, 알려진 각도의 회전으로 방향을 점검한다. 정지 반복 측정으로 영상 기반 측정 산포를 먼저 파악한다.

## 6. 실험 (Pi 터미널)

```bash
python3 measure.py --tests stationary --repeats 5
python3 measure.py --tests forward --distance 0.10 --speed 0.04 --enable-motion
python3 measure.py --tests forward,reverse --distance 0.25 --repeats 5 --enable-motion
python3 measure.py --tests left360,right360 --omega 0.15 --repeats 3 --enable-motion
python3 measure.py --tests out_back --distance 0.25 --repeats 3 --enable-motion
python3 measure.py --tests square_left,square_right --distance 0.25 --repeats 3 --enable-motion
```

실측 보정 전 예비실험은 각 명령에 `--allow-nominal` 추가. Enter를 눌러 각 실험 시작, s=건너뛰기, q=종료, Ctrl+C=중단. 각 실험마다 시작/종료 측정 10프레임 평균, 모터 정지 확인. 좌우 360°는 0.15rad/s에서 41.89초. 90° 및 arc_left/right는 종료 후 같은 마커가 보일 때에만 사용. `--tests all`은 stationary/forward/reverse/left360/right360/out_back/square_left/square_right. 각 반복 전 로봇 재배치 가능하되 마커는 고정하고 프로그램이 측정하는 동안 접촉 금지. 실험 중 장애물이 없는지 계속 감시한다.

Pi 로컬에서 시간 제한 명령을 실행. Pico에 V 명령 20Hz, HALT 정지, 상위 heartbeat 0.4초 및 펌웨어 watchdog 0.5초. telem 중단/firmware fault/통신 중단 시 stop. SSH 세션에 직접 연결하고 백그라운드 nohup 실행하지 않는다. 안전 제어 인증은 없음. 카메라 손실은 **주행 중 정상**일 수 있어 주행 중 감지하지 않으며, 시작 또는 종료 측정 실패 시 중단한다. 자동 재탐색/재정렬하지 않는다.

## 7. 결과 가져오기 (노트북)

```bash
exit
cd ~/jupjup/jupjup-tools/front_aruco_accuracy
scp -r capstone-pi:~/front_aruco_accuracy/results ./
```

`results/<시간>/results.csv`, `summary.csv`, `aruco_samples.jsonl`, `robot_events.jsonl`, `settings.json`, 시작/종료 이미지가 저장된다. `cmd_x_m`/`cmd_y_m`/`cmd_yaw_deg`는 명령값, `actual_x_m`/`actual_y_m`은 시작 로봇 좌표(전방 +x, 좌측 +y) 기준 실제 이동량. `position_error_m`은 목표 대비 평면 오차, `heading_error_wrapped_deg`는 -180~180 범위 방향 오차. `aruco_yaw_delta_wrapped_deg`는 ArUco 시작/종료 방향 차이만 의미하며 360° 누적량은 알 수 없다. `encoder_yaw_deg`는 별도 누적 엔코더 참고값으로 슬립 포함 가능. 사각형 실험은 폐루프 끝점 오차이며 전체 궤적은 측정하지 않는다. `summary.csv`는 성공 실험의 RMSE 및 실패/skip 수를 포함한다.

그래프는 노트북에서:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install numpy matplotlib
python plot_results.py results/<실제_폴더명>
```

## 검증 한계

합성 PnP, 외부 변환/오프셋, 좌표변환, 회전/왕복/사각형, 바퀴 부호를 포함한 6개 단위 테스트 통과. `python3 -m unittest -v test_geometry` 실행 가능. 실제 Picamera2, Pico 연결, 바닥 주행, 렌즈 및 로봇 외부 보정은 실기 검증하지 않았다. 기존 repository 설정은 명목값이며 정확도 보증이 아니다. 정면 마커의 평면 PnP는 먼 거리/정면 시야에서 불확실할 수 있어, 큰 pose 산포 및 애매한 해는 거부한다. 360° 전체 회전량을 외부 독립 센서 없이 확인할 수는 없다.
