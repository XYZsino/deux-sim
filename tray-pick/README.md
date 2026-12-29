# DEUX 트레이 포장 시연

상위 저장소의 Python 3.12 환경과 카페, DEUX, 소금빵 에셋을 사용한다. 저장소 루트에서 `uv venv --python 3.12`와 `uv pip install -r requirements.txt`를 실행하면 된다.

```bash
cd tray-pick
TRAY_SEED=2 ./ctl up --port 8923
```

http://localhost:8923 의 **Run 오른손으로 빵·떡 담기**로 포장한다. DEUX는 몸통 높이를 유지하며 오른손으로 집는다. `TRAY_SEED`를 생략하면 시작할 때마다 배치가 달라진다. 시드를 지정하면 같은 구성과 자세로 시작한다.

트레이에서 물체마다 XY와 회전각을 뽑는다. 빵 봉투는 ±4°, 찹쌀떡은 ±10°까지 회전한다. 포장재를 포함한 회전 후 외곽이 트레이 벽과 다른 물체에 겹치지 않도록 하고, 오른팔이 멀리 뻗어야 하는 모서리는 피한다. 포장 모드에서 물체 종류별로 지정된 줄은 없다.

[고객 전달용 포장 가이드](PACKING_GUIDE.md)에 따라 뚜껑을 위로 두고 보았을 때 왼쪽에 떡, 오른쪽에 빵을 종류별로 정렬한다. 최종 정렬 검사(`grouped`)를 통과한 시도만 연속 포장 성공으로 인정한다. 손의 접근을 막는 물체부터 치우고, 접근 조건이 같으면 빵 봉투를 먼저 집어 상자 오른쪽에 놓는 것을 우선한다. 떡은 정면 파지가 어려울 때 비스듬한 상부 접근을 시도하고, 들어 올릴 때 손가락이 일찍 풀리지 않도록 파지 명령을 유지한다.

**Reset**은 같은 배치를 복원한다. 포장 모드에서 **무작위 재배치**를 누르면 빵과 떡을 포함해 총 2~4개를 다시 진열한다. **무작위 진열로 전환**은 별도의 8개 진열 모드를 연다. 서버를 종료할 때는 `./ctl quit`을 실행한다.

기본 검증 모드에서 상자의 포장 버튼은 시작 시점의 물체와 로봇 상태를 복사하고 별도 MuJoCo 상태에서 전체 포장 경로를 계획한다. 이때 각 물체의 위치와 방향, 상자의 빈 공간을 기준으로 파지와 착지 목표를 다시 계산한다. 화면에 전체 궤적 계획 중이 표시되는 동안 로봇은 출발하지 않는다.

사전 계획에서 운반 중 파지를 잃으면 해당 물체를 집기 직전으로 돌아가 손가락 명령을 바꿔 물체별로 한 번 재시도한다. 실패한 동작은 명령에서 제거한다. GUI와 재계획 수집기에서는 연속 궤적을 별도 물리 상태에서 끝까지 시험하고 최종 결과가 실패하면 평활화 폭을 80ms에서 60ms, 40ms, 20ms 순서로 줄여 본다. 전체 배치와 파지 순서를 함께 정한 계획이 실패하면 초기 상태를 복원하고 기본 배치를 시험한다. 봉투가 여러 개면 파지 실패 시 왼쪽에 떡을 모으고 이송 궤적 실패 시 앞뒤 두 줄을 우선하는 대안도 평가한다. 모든 후보가 실패하면 출발하지 않는다.

계획이 끝나면 수집기와 같은 방식으로 팔과 손가락 명령을 하나의 3차 B-spline으로 연결해 50 Hz로 재생한다. 실행 중에는 접촉을 기록하며 구간별 정지나 재계획 없이 진행한다. 마지막 명령 이후 0.4초 동안 안정화한 뒤 상자 안착, 손 해제, 빵의 자세, 물체 간격과 속도를 검사한다. 봉투에 접근할 때는 목표 봉투도 장애물로 보고 직선 접근이 막히면 손을 더 높이 들어 우회한다. 실행 도중 물체를 움직이면 현재 궤적에는 반영되지 않는다. 실패하면 Reset 후 다시 실행한다.

검증은 ASPIRE의 반복 디버깅 방식을 DEUX 장면에 적용했다. 저장소 루트에서 아래 명령으로 기준 배치에서 이동시킨 떡과 상자에 대해 포장 성공, 시뮬레이션 시간, 손목 경로 길이와 정규화 저크를 재현할 수 있다.

```bash
PYTHONPATH=. MUJOCO_GL=egl .venv/bin/python tests/check_tray_robustness.py \
  tray-pick/scene.py pack -.019 .030 -13 --box-shift .012 --expect-success \
  --video run/tray-shifted-packing.mp4
```

`--carry-only`를 추가하면 물체가 트레이를 떠나는 시점부터 상자 위에 도달할 때까지만 녹화한다. `--carry-trace run/tray-carry.npz`는 손목과 물체 중심의 월드 좌표를 저장한다.

## cuRoboV2-Fast 궤적 최적화

[GPU 설치 절차](../ros2/README.md#curobov2-fast-설치와-계획-실행)를 마친 환경에서 `TRAY_PLANNER=curobo TRAY_SEED=2 ./ctl up --port 8923`으로 실행한다. 팔의 접근, 파지 위치로 하강, 인양, 이송, 배치, 후퇴와 복귀에 cuRobo B-spline 최적화를 사용한다. 접촉 위치가 중요한 구간은 경로 형태를 유지하며 cuRobo TimeOpt로 시간을 최적화한다. 손가락 개폐와 접촉 확인은 사전 계획에서만 구간을 나눈다.

계획된 팔과 물체 궤적을 실행 전에 MuJoCo 형상으로 검사한다. 근사 충돌 형상에서 유효한 경로를 찾기 어려운 경우에도 MuJoCo 검사에 통과한 cuRobo 궤적만 실행한다. `TRAY_PLANNER=legacy`로 기존 경로를 실행할 수 있다.

저장소 루트에서 아래 명령으로 연속화 전 계획을 실행하고, 성공한 경우 50 Hz 관절 명령과 측정 관절각을 NPZ로 저장한다.

```bash
TRAY_PLANNER=curobo PYTHONPATH=. MUJOCO_GL=egl .venv/bin/python \
  tests/check_tray_robustness.py tray-pick/scene.py pack 0 0 0 --seed 2 \
  --expect-success --trajectory run/tray-curobo/cycle.npz
```

## 목적별 실행 방법

- **모방학습 데이터 생성**에는 아래의 `collect_continuous.py collect --mode verified`를 쓴다. 기존 사전 물리 검증과 최종 성공 필터를 유지한다.
- **실기용 스킬 검증**에는 `sensor_trial.py`를 쓴다. ASPIRE의 [실기 운용 문서](../../ASPIRE/docs/yam-real.md)와 [컵 적재 작업 정의](../../ASPIRE/examples/yam_real/cup_stacking/TASK_CONTEXT.md)를 참고해 관측, 계획, 실행, 재관측을 분리했다. 실제 로봇에 명령을 보내거나 학습 데이터를 저장하지 않는다. ASPIRE 목적함수는 그대로 유지한다.

저장소 루트에서 실행한다. 아래 경로는 이 워크스테이션의 SAM3 환경과 로컬 가중치를 가리킨다. 매번 새 출력 폴더를 지정한다. 기본 플래너는 `curobo`이며 비교할 때는 `TRAY_PLANNER=legacy`를 쓴다.

```bash
PYTHONPATH=. MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 TRAY_PLANNER=curobo \
  .venv/bin/python tray-pick/sensor_trial.py run/sensor-demo --seed 0 --schedule lookahead --realtime \
  --sam-python "$HOME/miniconda3/envs/sam3/bin/python" \
  --checkpoint ~/.cache/huggingface/hub/models--facebook--sam3/snapshots/*/sam3.pt
```

### 실기용 스킬의 입력과 판정

1. 고정된 트레이와 빈 상자, 보정된 두 대의 RGB-D 카메라, 주문별 수량과 상품 메시를 가정한다. 동적 입력은 `tray`와 `packing` 카메라, 구동 관절의 실측 각도다. 시드는 검증 장면을 만드는 데만 쓴다.
2. `sam3_masks.py`가 RGB에서 상품 후보를 찾는다. `tray_perception.py`는 깊이를 미터 단위로 역투영하고 높이와 메시 정합 오차로 후보를 거른다. ICP는 트레이 위에 똑바로 선 상품의 XY와 수직축 회전만 추정한다. 봉투 검출 수가 부족하면 같은 깊이 영상에서 높이 55 mm 이상의 연결 영역에 ICP를 적용한다. 그래도 주문 수량과 다르면 실행을 중단한다.
3. `sensor_skills.py`는 초기 상품 좌표를 지운 모델에 추정 자세와 관절값을 채운다. 기존 포장 순서, 종류별 파지와 배치, 충돌 검사, 전 구간 B-spline 계획을 재사용한다. cuRobo는 떡 위에 도달할 때까지 목표물과 손가락의 충돌도 검사하고 파지 하강부터 접촉을 허용한다. 내부의 `plan_only`는 운동학 계산만 수행한다. 수집기의 `--mode plan_only`만 선택하면 초기 위치는 여전히 시뮬레이터에서 가져온다.
4. 물체마다 접근부터 손을 빼는 동작까지 한 궤적으로 실행하고 마지막 물체에서 복귀한다. 놓기마다 엄지 열림과 원래 자리가 비었는지 확인한다. 열림을 0.5초 내에 확인하지 못하거나 원래 자리가 가려지거나 차 있으면 남은 명령을 중단한다. 마지막에 상자의 목표 지점마다 깊이로 상품 높이를 확인한다. 실패 시 자동 재파지나 상태 복원은 하지 않는다.
5. `result.json`의 `sensor_confirmed`는 센서로 확인한 이동과 목표 지점 점유 여부다. 이동 중 충돌, 같은 종류끼리의 교환, 정확한 정렬을 보증하지 않는다. `evaluation.success`는 별도 채점기가 충돌과 최종 정렬까지 검사한 값이다. 채점 정보는 스킬로 돌려주지 않는다. 실패 시 `stage`, `attempts`, `releases`와 저장된 시작 이미지, 관측값, 마스크, 명령, 최종 이미지를 확인한다. 도중에 계획이 실패해도 이미 실행한 명령은 남긴다.

### 물체 단위 비동기 계획

기본값인 `--schedule lookahead`는 시뮬레이터 안에서 로컬 `DeuxExecution`과 Behavior Manager에 주문 수량만큼 `pack_item`을 등록한다. ROS 네트워크나 실기에는 전송하지 않는다. 기존 일괄 계획은 `--schedule batch`로 실행한다. 두 모드 모두 `--realtime`을 주면 50 Hz로 재생한다. 생략하면 시뮬레이터가 가속 실행되어 계획 대기가 길어질 수 있다.

- 현재 물체를 옮기는 동안 CUDA 작업자 한 개가 예상 종료 관절값과 적재 예정 자세로 다음 물체 하나를 계획한다. 동작 실행은 순차적이다. 중단 시 대기 중인 결과를 취소하고 세션, 계획, 리비전, 물체 순번이 다른 결과는 실행하지 않는다.
- 전환 시 오른팔 또는 리프트가 예측에서 0.05 rad 또는 0.05 m 넘게 벗어나거나 다음 상품의 깊이가 바뀌면 한 번 다시 계획한다. 상품이 움직였을 때만 놓기 시점 영상으로 해당 상품을 다시 정합한다. 3~40 mm 범위 밖의 변위나 불확실한 정합은 중단한다. 초기 복셀 지도와 적재 예측은 유지하므로 주변 장애물의 움직임이나 상자 안 상품의 밀림은 추적하지 않는다.
- `plans.sqlite3`의 `item_ready` 이벤트와 `result.json`의 `items`에서 전환을 확인한다. `first_plan_s`는 첫 계획 대기, `wait_s`는 이후 채택한 계획의 대기 합계, `execute_s`는 실행 프레임 수를 50으로 나눈 값이다. `elapsed_s`는 인지 후 계획 시작부터 실행 종료까지이며 `total_s`는 장면 준비와 인지, 채점도 포함한다. `manager.state`는 실행 상태이며 포장 성공 기준은 `evaluation.success`다.

### 빵 봉투 파지와 상자 진입

cuRobo `lookahead`에서는 봉투의 접힌 부분을 잡을 때 기존 오른손 파지 명령에서 엄지 끝 관절을 +0.12 rad, 검지와 중지의 첫 관절을 각각 −0.12 rad, +0.12 rad 조정한다. 손목이 회전할 때 봉투 바닥이 옆으로 쏠리는 현상을 줄이기 위한 보정이다.

봉투가 하나면 회전된 봉투 외곽과 상자 안쪽 벽 사이에 앞쪽 35 mm, 오른쪽 45 mm 이상을 남기는 착지 후보만 사용한다. 기존 셀에서 상자 안쪽으로 34 mm, 트레이 방향으로 24 mm 이동한 후보도 함께 고려한다. 선택한 위치로 이송 및 하강 궤적을 다시 계산한다. 이 거리는 계획상의 여유이며 실제 봉투의 흔들림에 따른 충돌 여부는 실행 후 `evaluation.bag_collisions`에서 확인한다. `verified`와 `batch`의 파지 명령은 그대로 유지한다.

### 찹쌀떡 파지 시점과 자세

`lookahead`에서 cuRobo를 쓸 때는 최종 B-spline을 샘플링한 뒤 찹쌀떡 한 개의 손 닫기 명령을 120 ms(50 Hz에서 6프레임) 뒤로 옮긴다. 하강 중 엄지가 포장 가장자리를 먼저 밀어 떡이 기울어지는 현상을 줄이기 위해서다. 손을 닫은 채 유지하는 구간을 활용하므로 팔 궤적, 전체 프레임 수, 놓기 시점은 같다. 열린 자세부터 파지 자세까지의 전환이나 유지 구간이 부족하면 해당 계획을 거부한다. 빵 봉투, `batch`, 학습용 수집 경로에는 적용하지 않는다.

시뮬레이션 종료 후 `evaluation.mochi_tilt_deg`에서 떡별 최종 기울기를 확인한다. 0°는 정립, 90°는 옆으로 선 상태, 180°는 뒤집힌 상태다. 기존 성공 판정과 ASPIRE 목적함수는 유지하므로 배송 품질을 비교할 때 기울기도 함께 본다. 이 측정값은 실행 중 제어나 재계획에 사용하지 않는다.

### 실기용 cuRobo 경로 탐색

`sensor_trial.py`의 자유 이동에서는 `plan_pose(..., enable_graph_attempt=0)`로 손목 목표에 대한 IK, RRT 경로 탐색, B-spline 궤적 최적화를 첫 시도부터 함께 사용한다. 빈손으로 접근하거나 복귀할 때 이 경로를 우선하고 실패하면 기존 참조 궤적을 검사한다. 놓은 뒤 손을 뺄 때는 기존 손목 경로를 먼저 시도하고 막히면 RRT로 우회한다. 파지 하강, 손가락 접촉, 물체 운반과 같이 자세 제약이 있는 구간은 기존 궤적을 유지한다. 이 변경은 학습용 `verified`에 적용되지 않는다.

로그의 `RRT calls`와 `path_found`는 기하 경로 탐색 결과다. 최적화와 메시 검사까지 통과한 구간에는 `Accepted cuRobo IK + RRT + TrajOpt path`가 기록된다. 개별 구간 통과와 전체 포장 성공은 별개다.

### cuRobo의 깊이 정보 사용 범위

실기용 `sensor_trial.py`에서 `TRAY_PLANNER=curobo`를 쓰면 계획 시작 시 `packing` 카메라 깊이로 충돌 지도를 한 번 만든다. `depth_mapping.py`가 해상도를 가로·세로 절반으로 줄이고, cuRobo `FilterDepth`로 노이즈를 줄인다. 작업 영역은 트레이와 상자를 포함하는 0.96 × 1.28 × 0.64 m다. 깊이 유효 범위에 관측점이 부족하면 실행을 중단한다.

- 관절값으로 계산한 양팔·손가락과 인식 상품, 고정 지그의 형상에 해당하는 점은 제외한다. 나머지 관측점은 cuRobo `Mapper`로 통합하고 `compute_esdf()`로 10 mm 간격의 거리 지도를 만든다.
- 상자 벽은 약 3 mm로 복셀보다 얇다. 트레이·상자와 상품은 기존 충돌 박스를 사용하며, 운반 중인 상품은 손목에 부착한 구로 표현한다. 구간별 최적화와 RRT에 같은 지도를 전달한다. 박스를 완화하는 재시도에서도 깊이 지도를 유지한다. 기존 구간별 메시 검사는 그대로 수행한다.
- 놓기 후 기존 `tray` 영상에서 다음 파지 지점의 11 × 11 픽셀만 비교한다. 유효 표본이 60개 미만이거나 깊이 차이의 중앙값이 25 mm를 넘으면 `lookahead`는 재정합을 시도하고 `batch`는 `pickup_changed`로 중단한다. 이동 중 추가 촬영, 전 구간 재검사, 물리 사전 재생은 하지 않는다.
- `result.json`의 `map`에 잔여 픽셀 수, 표면 근처 복셀 수, 해상도와 지도 생성 시간을 기록한다. 첫 호출에는 GPU 초기화 비용이 포함된다. `PYTHONPATH=. .venv/bin/python tests/check_depth_mapping.py`로 박스 유무에 따른 미등록 장애물 검출을 확인할 수 있다.

지도는 주문마다 한 번 생성한다. 가려진 부분, 형상 마스크 안의 작은 장애물, 촬영 후 이동한 물체는 놓칠 수 있다. `verified`와 `legacy`의 계획에는 복셀 지도를 추가하지 않는다.

## 연속 궤적 데이터 수집

`prepare`는 cuRobo 시연 명령을 팔과 손가락이 시간축을 공유하는 하나의 B-spline으로 변환한다. 정지 구간을 줄이고, 시작 물리 상태와 MuJoCo 모델을 함께 저장한다. `collect`는 저장한 명령을 처음부터 끝까지 재생한 뒤 상자 안착과 손 해제를 검사한다. 사전 재생과 수집에서는 물리 스텝마다 봉투 접촉을 기록한다. 트레이와 상자 바닥 지지, 처음 오른손으로 잡아 25 mm 넘게 들어 올리는 접촉만 허용한다. 손 접촉의 공백이 100 ms를 넘으면 별도 접촉으로 본다. 그 밖의 접촉은 `bag_collisions`에 상대와 최초 시각을 기록하고 해당 시도를 제외한다. 성공 시도만 `accepted/`에 동기화된 `qpos`, `qvel`, `action` 배열로 저장하며 전체 시도의 결과는 `attempts.jsonl`에 남긴다.

```bash
PYTHONPATH=. MUJOCO_GL=egl .venv/bin/python tray-pick/collect_continuous.py \
  prepare run/tray-curobo/cycle.npz run/tray-scenario
PYTHONPATH=. MUJOCO_GL=egl .venv/bin/python tray-pick/collect_continuous.py \
  collect run/tray-scenario run/tray-rollouts --trials 8 --jitter .003 --yaw 2 --video
```

매번 새로 진열하려면 다음처럼 실행한다. `--random-layout`은 저장된 물체 종류와 개수를 유지하고 위치와 각도를 다시 뽑는다. 진열 직후의 xyz(m)와 기준 방향 대비 회전각(도)은 `attempts.jsonl`에 남고, 안정화 후 실제 시작 상태는 시도별 계획 파일에 저장된다.

```bash
PYTHONPATH=. MUJOCO_GL=egl .venv/bin/python tray-pick/collect_continuous.py \
  collect run/tray-scenario run/tray-random --random-layout --trials 8 --seed 3 --video
```

기본 검증 모드에서 전체 재진열과 기존 위치 주변의 미세 이동은 별도 옵션이다. `--random-layout`, `--jitter` 또는 `--yaw`를 지정하면 변동을 적용한 상태로 별도 계획 시뮬레이션을 먼저 실행한다. 새 물체 자세로 파지 경로를 정하고, 상자 안의 빈 공간과 팔의 도달 범위로 착지 위치를 다시 고른다. 변동에 대한 계획은 기본값으로 cuRobo를 사용한다. 시도별 B-spline은 `plans/`에 저장하고, 선택한 착지 좌표는 `attempts.jsonl`의 `placement_targets_m`에 남긴다. `planning_attempts`에는 전략별 시도 순서와 탈락 사유 또는 채택한 궤적 길이를 기록한다. 계획이 완료된 시도는 같은 초기 상태에서 연속 재생한 뒤 성공 여부를 판정한다. 세 옵션을 생략하면 저장된 궤적을 그대로 재생한다. `--video`는 첫 성공 시도를 렌더링한다.

### 사전 물리 재생을 생략하는 plan_only

기본값은 `verified`다. `plan_only`는 배치가 고정되어 있어도 시작 상태에서 새로 계획한다. 저장소 루트에서 아래처럼 실행한다.

```bash
TRAY_PLANNER=curobo TRAY_PLAN_MODE=plan_only ./tray-pick/ctl up --port 8923

TRAY_PLANNER=curobo PYTHONPATH=. MUJOCO_GL=egl .venv/bin/python \
  tray-pick/collect_continuous.py collect run/tray-scenario run/tray-plan-only \
  --mode plan_only --random-layout --seed 31000 --trials 8
```

- 시작 상태를 얻은 뒤 계획 중에는 물리 시간을 진행하지 않는다. 무작위 진열 직후의 0.35초 안정화와 최종 실행은 물리 시뮬레이션을 사용한다.
- 관절 목표값으로 순기구학과 형상 충돌 검사를 수행한다. 파지 후 물체를 손목에 가상 부착하고, 봉투는 초기 인양 뒤 접힘부 주변의 기울기를 12도로 가정한다. 놓은 물체는 예상 바닥 위치에서 다음 경로의 장애물이 된다.
- 팔과 손가락의 동시 동작과 B-spline 최적화를 유지한다. 기하학적으로 불가능하면 다른 배치를 시도한다. 계획이 완성되면 사전 재생 없이 한 번 실행하고 기존 안착·정렬·충돌 기준을 적용한다. 미끄러짐과 동역학에 따른 접촉은 실행 중에 드러날 수 있다.
- `attempts.jsonl`의 `planning_s`는 재계획 소요 시간이다. `planning_attempts[].accepted`는 계획 채택 여부이며 실제 포장 결과는 최상위 `success`에서 확인한다. 예측한 파지·이송을 실측 성공으로 집계하지 않도록 이 모드의 `skills`는 비워 둔다.
- 같은 시나리오에서 새 출력 경로와 `--mode verified`로 바꾸고 같은 난수 시드와 `--random-layout`을 쓰면 동일한 진열을 비교할 수 있다. 변동 옵션이 없는 `verified`는 저장 명령을 그대로 재생한다.

## 검사와 녹화

```bash
PYTHONPATH=.. ../.venv/bin/python check_layout.py
PYTHONPATH=.. ../.venv/bin/python check_packing.py
PYTHONPATH=.. ../.venv/bin/python record_packing.py run/packing_demo
PYTHONPATH=.. ../.venv/bin/python record_packing.py run/packing_demo --render-only --view box_detail
```

녹화는 REPLAY와 라이브 장면의 물체가 일치하도록 `TRAY_SEED`를 지정한 서버에서 시작한다. 라이브 동작 중 장면 자세를 저장한 뒤, 전체 화면, ZED 왼쪽, 양쪽 손목을 각각 그려 `packing_4view.mp4`로 합친다. `packing.mp4`와 `box_detail.mp4`는 별도 RGB 영상이다. 사분할 합성에는 `ffmpeg`가 필요하다.

찹쌀떡의 포장 꼬리를 제거하고 가로를 6% 늘린 메시를 다시 만들려면 `../.venv/bin/python make_mochi.py`를 실행한다. 박스의 접힘 부품과 로고를 다시 만들려면 `../.venv/bin/python make_bakery_box_details.py`를 실행한다.

## 손잡이형 포장 상자

**포장 상자** 메뉴에서 기존 상자와 손잡이형 상자의 열린 상태 및 닫힌 상태를 전환할 수 있다. `TRAY_BOX=handle`로 시작하면 열린 상태가 먼저 표시된다.

손잡이형은 가로 44 cm, 앞뒤 28 cm, 내부 높이 19.7 cm이며, 닫았을 때 손잡이 꼭대기는 약 31 cm다. 두 상태는 고정된 형상이다. 포장 모션은 기존 9 cm 상자에 보정되어 있고, 깊은 상자는 에셋 미리보기 및 적재 검사에 사용한다.

`PYTHONPATH=.. ../.venv/bin/python check_handle_box.py`는 열린 상자에 빵 봉투와 떡이 각각 3개씩 바닥에 서는지 확인한다. 손잡이와 옆 덮개 메시를 다시 만들려면 `../.venv/bin/python assets/make_handle_box_mesh.py`를 실행한다.

## 데이터 수집 배치 미리보기

`TRAY_MODE=collection ./ctl up --port 8926`으로 열린 손잡이형 상자와 수집 배치를 표시한다. UI에서 에피소드 번호를 불러오거나 **같은 배치의 타겟 / 손**으로 위치를 유지한 채 대상을 바꿀 수 있다.

`python3 collection_plan.py --seed 0 > run/collection_plan_seed0.jsonl`로 1,800개 설정을 내보낸다. 빵과 떡 각각 왼쪽·왼손, 중앙·왼손, 중앙·오른손, 오른쪽·오른손에 225개씩 배정한다. 총 3~6개를 놓고 타겟과 같은 종류를 뒷줄에 하나 이상, 다른 종류를 트레이에 하나 이상 배치한다. 같은 `layout_id`는 물체 종류, ID 및 시작 좌표를 공유한다. UI와 파일에서 같은 시드를 쓰려면 `TRAY_COLLECTION_SEED`를 지정한다.

**첫 프레임 bbox 보기**는 초기 ZED2i RGB에 목표 인스턴스의 경계를 초록색으로 표시한다. `collection_views.py`는 그 이미지를 에피소드 동안 고정하고 정면 및 양손목 RGB를 현재 상태에서 렌더링한다. 같은 종류·손에 대한 텍스트 지시는 동일하며, 목표 객체는 bbox가 지정한다.

UI에서는 배치와 타겟을 미리 보고 오른손 포장 시연을 실행한다. 자동 파지 수집은 별도로 실행한다.

## 자동 파지 수집

저장 위치는 기본 시드에서 `run/pick_fixed_wrist_seed0/`이다. 라운드당 600개, 8개 조건별 75개를 시도한다. 타겟을 든 뒤 0.4초간 안정화하고 마지막 2초(30 Hz, 60프레임) 동안 지정 손 접촉, 4.5 cm 초과 상승, 속도 1 cm/s 이하, 유지 시작점 기준 이동 5 mm 이하를 모두 검사한다. 방해 물체 접촉을 검사하고 같은 배치의 모든 시연이 통과할 때만 저장한다. 100회 실패하면 같은 초기 배치·타겟·손으로 파지 위치와 각도를 다시 샘플링한다. 이미 성공한 궤적은 보관하며 회차별 성공 600개가 채워질 때까지 재시도한다.

```bash
export PYTHONPATH=.:.. MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1
python collect_grasps.py --round 1 --pilot
python check_auto_grasp.py
python export_grasps.py --pilot
python collect_grasps.py --round 1
python collect_grasps.py --round 2
python collect_grasps.py --round 3
python export_grasps.py
```

완료된 배치와 검증된 영상은 재실행 시 건너뛴다. 전체 데이터셋 메타데이터는 모든 시연의 렌더링이 완료된 뒤 생성한다.

수집 워커는 기본 8개이며 `--workers`로 조절한다. 실시간 모니터가 필요할 때 `--watch`를 추가하면 워커 하나가 시뮬레이션 시간에 맞춰 장면을 게시한다.

## 오른손 빵 포장 수집

`collect_bread_packing.py`는 기존 파지 데이터의 오른손 빵 타겟을 시드로 섞고, 저장된 파지 궤적의 마지막 상태에서 상자에 내려놓는 동작을 이어 수집한다. 손은 타겟 위에서 먼저 정렬하고 나서 하강한다. 방해 물체 접촉이 없고, 손을 뗀 뒤 빵 봉투가 상자 바닥에 2초간 선 경우를 `run/right_bread_packing_seed0/replays/`에 저장한다. `--pilot 12`로 무작위 후보 12개를 먼저 검증할 수 있다.

`export_grasps.py --packing --workers 4`는 성공 시연을 같은 폴더의 `dataset/`에 LeRobot v2.1로 저장한다. 기존과 동일한 정면·양손목 RGB와 첫 프레임 타겟 bbox를 포함한다.

앞줄·뒷줄의 중앙과 오른쪽을 각각 250개씩 수집하려면 `collect_bread_packing.py --count 1000 --rows both`를 사용한다. 이 모드는 기존 파지 데이터 없이 시작할 수 있으며, 타겟의 깊이와 회전도 바꿔 시도한다. 원본은 `run/right_bread_packing_both_1000_shift6cm_seed0/`에 저장한다. 수집 명령에 `--watch`를 추가한 뒤 아래 명령으로 실시간 화면을 열 수 있다. 변환할 때는 `export_grasps.py --packing-source run/right_bread_packing_both_1000_shift6cm_seed0 --workers 4`를 사용한다.

```bash
python monitor_grasps.py --run run/right_bread_packing_both_1000_shift6cm_seed0 --goal 1000 --port 8928 --camera packing --box-shift-right .06
```
