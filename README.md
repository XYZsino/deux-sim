# DEUX 트레이 파지 및 포장

`deux-tray-pick` 브랜치는 DEUX 양팔 로봇이 트레이 위의 빵 봉투와 찹쌀떡 중 지정된 물체를 집고, 빵 봉투를 상자에 담는 과정을 시뮬레이션합니다. 이 브랜치에는 장면 구성, 시연 수집, LeRobot 데이터셋 변환 코드가 포함됩니다. 수집한 시연은 GR00T N1.7 파지 정책의 학습과 평가에 사용합니다.

## 목표 물체를 지정하는 방법

지시문으로 물체 종류와 사용할 손을 지정합니다. 같은 종류가 여러 개 놓여 있을 때는 첫 번째 ZED2i 영상의 초록색 박스가 집을 물체를 가리킵니다. 이 목표 영상은 시도 끝까지 고정하고, 정면과 양쪽 손목 영상은 추론할 때마다 갱신합니다.

| 첫 프레임의 목표 표시 | 6.5초 후 정면 영상 |
| --- | --- |
| ![앞줄 왼쪽 빵 봉투를 표시한 초록색 박스](docs/tray-bread-prompt.jpg) | ![왼손으로 빵 봉투를 들어 올린 모습](docs/tray-bread-lift.jpg) |
| `Pick up the bread bag with your left hand.` | [빵 봉투 시연 · 에피소드 0](https://huggingface.co/datasets/XYZPIT/261223_deux_bread_N_ricecake/blob/main/videos/chunk-000/observation.images.zed2i_left/episode_000000.mp4) |
| ![앞줄 가운데 찹쌀떡을 표시한 초록색 박스](docs/tray-mochi-prompt.jpg) | ![오른손으로 찹쌀떡을 들어 올린 모습](docs/tray-mochi-lift.jpg) |
| `Pick up the rice cake with your right hand.` | [찹쌀떡 시연 · 에피소드 3](https://huggingface.co/datasets/XYZPIT/261223_deux_bread_N_ricecake/blob/main/videos/chunk-000/observation.images.zed2i_left/episode_000003.mp4) |

위 사진은 [공개 파지 데이터셋](https://huggingface.co/datasets/XYZPIT/261223_deux_bread_N_ricecake)의 `zed2i_left_bbox_prompt`와 `zed2i_left` 영상에서 추출한 시연 장면입니다.

## 시나리오와 데이터셋

두 데이터셋 모두 LeRobot v2.1 형식이며, 30Hz로 영상과 로봇 상태·동작을 함께 기록합니다.

| 시나리오 | 목표와 동작 | 수집 규모 |
| --- | --- | --- |
| [빵 봉투·찹쌀떡 파지](https://huggingface.co/datasets/XYZPIT/261223_deux_bread_N_ricecake) | 앞줄 왼쪽은 왼손, 오른쪽은 오른손, 가운데는 왼손과 오른손으로 각각 집습니다. 지정한 물체를 들어 2초간 유지합니다. | 951개 초기 배치, 빵 900회·떡 900회, 총 421,200프레임 |
| [오른손 빵 봉투 포장](https://huggingface.co/datasets/XYZPIT/261224_deux_bread_bag_packing) | 앞줄과 뒷줄의 가운데·오른쪽 빵을 오른손으로 집어 상자 안에 세워 놓습니다. | 위치별 250회, 총 1,000회·623,176프레임 |

파지 시연에서는 트레이에 물체를 3~6개 놓습니다. 목표와 같은 종류를 뒷줄에도 하나 이상 배치합니다. 한 시연은 234프레임으로 7.8초입니다. 포장 시연에서는 상자를 기본 위치에서 로봇 오른쪽으로 6cm 옮깁니다.

## 시뮬레이터 실행

Linux에서 Python 3.12와 `uv`를 준비합니다. 아래 명령은 저장소 루트에서 실행합니다.

```bash
uv venv --python 3.12
uv pip install -r requirements.txt -r requirements-collect.txt -r requirements-policy.txt imageio-ffmpeg
```

**포장 시연**은 아래 명령으로 시작합니다. [브라우저](http://localhost:8923/)에서 **Run 오른손으로 빵·떡 담기**를 선택합니다.

```bash
TRAY_SEED=2
DEMO_PORT=8923
TRAY_SEED="$TRAY_SEED" ./tray-pick/ctl up --port "$DEMO_PORT"
```

**수집 장면 미리보기**를 실행한 뒤 [포트 8926](http://localhost:8926/)에서 에피소드 번호, 대상 물체, 사용할 손을 바꿔 보세요. **첫 프레임 bbox 보기**로 목표를 확인할 수 있습니다.

```bash
EPISODE=1
PREVIEW_PORT=8926
TRAY_MODE=collection TRAY_EPISODE="$EPISODE" ./tray-pick/ctl up --port "$PREVIEW_PORT"
```

포트 번호를 바꾸면 브라우저 주소도 해당 포트에 맞춥니다. 서버를 종료하려면 다음 명령을 실행합니다.

```bash
./tray-pick/ctl quit
```

## 파지 시연 수집

새 터미널에서 저장소 루트를 기준으로 시작합니다. 아래 명령은 첫 8개 에피소드를 수집하고 파지 결과를 검사한 뒤 LeRobot 형식으로 변환합니다.

```bash
source .venv/bin/activate
cd tray-pick
export PYTHONPATH=.:.. MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1
WORKERS=8
python collect_grasps.py --round 1 --pilot --workers "$WORKERS"
python check_auto_grasp.py
python export_grasps.py --pilot
```

전체 1,800개 시연을 수집하려면 같은 터미널에서 600개씩 세 회차를 실행합니다. 완료된 배치는 건너뜁니다.

```bash
python collect_grasps.py --round 1 2 3 --workers "$WORKERS"
python export_grasps.py --workers "$WORKERS"
```

결과는 `tray-pick/run/pick_fixed_wrist_seed0/` 아래에 저장됩니다. 시험 수집은 `pilot/`, 전체 데이터셋은 `dataset/`에서 확인합니다.

## 오른손 빵 봉투 포장 수집

파지 시연을 수집한 뒤 같은 환경에서 포장 시연을 생성합니다. 앞줄과 뒷줄의 가운데·오른쪽에서 각각 250개씩 수집합니다.

```bash
COUNT=1000
ROWS=both
PACKING_SEED=0
PACKING_DIR="run/right_bread_packing_${ROWS}_${COUNT}_shift6cm_seed${PACKING_SEED}"

python collect_bread_packing.py --count "$COUNT" --rows "$ROWS" --seed "$PACKING_SEED" --workers "$WORKERS"
python export_grasps.py --packing-source "$PACKING_DIR" --workers "$WORKERS"
```

`ROWS=front`로 바꾸면 앞줄만 수집합니다. `PACKING_SEED`는 포장 후보를 섞는 시드입니다. 포장 수집기는 파지 시드 0의 결과를 읽습니다.

수집 중에는 별도 터미널에서 위와 같은 `COUNT`, `ROWS`, `PACKING_SEED` 값을 사용해 아래 명령을 실행하고 [포장 화면](http://localhost:8928/)을 엽니다.

```bash
source .venv/bin/activate
cd tray-pick
COUNT=1000
ROWS=both
PACKING_SEED=0
MONITOR_PORT=8928
PACKING_DIR="run/right_bread_packing_${ROWS}_${COUNT}_shift6cm_seed${PACKING_SEED}"
PYTHONPATH=.:.. MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 python monitor_grasps.py \
  --run "$PACKING_DIR" --goal "$COUNT" --port "$MONITOR_PORT" --camera packing --box-shift-right .06
```

[상세 수집 절차와 녹화 방법](tray-pick/README.md)

## GR00T N1.7 파지 추론 및 평가

GR00T N1.7 환경과 학습된 체크포인트가 필요합니다. 아래 경로는 각 환경에 맞게 바꿉니다.

### 원하는 체크포인트로 추론 서버 실행

`CHECKPOINT_PATH`에 모델이 저장된 디렉터리의 절대 경로를 지정합니다. 이 명령은 GR00T 정책 서버를 단독으로 실행합니다.

```bash
GROOT_DIR=/path/to/Isaac-GR00T-1.7
CHECKPOINT_PATH=/path/to/checkpoint
POLICY_PORT=5555

cd "$GROOT_DIR"
.venv/bin/python -m gr00t.eval.run_gr00t_server \
  --model-path "$CHECKPOINT_PATH" --embodiment-tag new_embodiment \
  --host 127.0.0.1 --port "$POLICY_PORT"
```

### 파지 평가 UI 실행

별도 GR00T 작업 폴더의 `evaluation/bread_pick_timing/interactive.py`는 추론 서버와 UI를 함께 시작합니다. 이 실행기는 `--checkpoint`에 학습 스텝을 받아 `outputs/bread_pick_rows/checkpoint-<step>`에서 모델을 찾습니다. 위의 단독 서버를 미리 실행할 필요는 없습니다.

```bash
GROOT_DIR=/path/to/Isaac-GR00T-1.7
SIM_PYTHON=/path/to/deux-sim/.venv/bin/python
CHECKPOINT_STEP=40000
UI_PORT=8945
EXECUTE_STEPS=15

cd "$GROOT_DIR/evaluation/bread_pick_timing"
MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 ROBOSIMSTUDIO_RENDERER=tiled \
  EXECUTE_STEPS="$EXECUTE_STEPS" "$SIM_PYTHON" -Bu interactive.py \
  --checkpoint "$CHECKPOINT_STEP" --port "$UI_PORT"
```

브라우저에서 `http://localhost:<UI_PORT>/`를 엽니다. 물체를 직접 선택하거나 현재 배치의 앞줄을 차례로 시험합니다. 수동으로 뒷줄을 선택하면 파지 학습 데이터에 없던 위치도 확인할 수 있습니다.

현재 파지 모델은 양손의 손목 자세와 손가락 관절 목표를 30스텝씩 예측합니다. `EXECUTE_STEPS`는 1~30 사이에서 설정합니다. 기본값 15는 30Hz에서 0.5초마다 새 영상과 로봇 상태로 다시 추론하는 설정입니다. 손목 목표는 역기구학으로 팔 관절 명령으로 변환합니다.

### 성공 기준

- **파지 시연 수집**은 마지막 2초 동안 목표를 4.5cm 초과로 들어 지정한 손으로 유지하고, 물체 속도와 위치 변화 및 주변 물체 접촉까지 검사합니다.
- **파지 정책 평가**는 마지막 60프레임 내내 지정한 손이 목표에 닿고 목표가 초기 높이보다 4.5cm 넘게 올라가 있으면 성공입니다. 흔들림과 주변 물체 접촉은 결과에 별도로 기록합니다.
- **포장 시연 수집**은 손을 뗀 뒤 빵이 상자 바닥에 2초 이상 서 있는지 검사합니다. 주변 물체나 상자에 로봇이 닿은 시도는 제외합니다.
