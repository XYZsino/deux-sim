# DEUX 카페 시뮬레이터

DEUX 양팔 로봇으로 카운터의 콜라와 고피자를 집어 트레이에 놓는 시뮬레이터다. GUI와 ROS 2는 같은 물리 상태를 사용한다.

## 실행

Linux 호스트에 Python 3.12와 uv를 준비하고 저장소 루트에서 실행한다. 설치 시 GitHub에서 지정된 RoboSimStudio 커밋을 내려받는다. ROS 2 브리지를 사용할 때는 Docker도 필요하다.

```bash
uv venv --python 3.12
uv pip install -r requirements.txt
./ctl up --port 8922
```

브라우저에서 http://localhost:8922 를 연다. 기존 RoboSimStudio 환경을 사용할 때는 해당 인터프리터를 PYTHON으로 지정할 수 있다. GUI는 기본으로 tiled 렌더러를 사용한다. 종료 명령은 `./ctl quit`이다.

GUI의 Run 버튼을 사용하려면 두 번째 터미널에서 `./ros2/start`를 실행한다. Docker에서 ROS 2 브리지와 독립 Behavior Manager가 함께 시작된다. Manager에 연결되지 않으면 GUI는 실행 요청을 거절한다. [계획 실행과 복구](ros2/README.md#독립-behavior-manager와-ros-2-액션-클라이언트)를 참고한다.

## GUI에서 실행 중 계획 교체

오른쪽 **Live → Task Manager Simulator**를 열면 Manager 상태와 현재 revision, 다음 revision, 실행 중인 Skill이 표시된다.

1. **Skill**에서 `align_pick/right/cola`를 선택하고 **+ Add Skill**을 누른다. **New Plan**은 한 줄에 한 단계이며 직접 수정할 수 있다.
2. **Submit New Revision**을 누른다. 처음 제출하면 revision이 -1에서 0으로 올라간다.
3. 정렬이 끝나기 전에 **New Plan** 내용을 `align_pick/left/gopizza`로 바꾸고 다시 제출한다. 기존 Run 버튼으로 실행한 계획도 이 패널에서 교체할 수 있다.
4. 중단하려면 **Clear and Stop**을 누른다. 전송 전 실행 요청보다 정지가 우선한다. 이미 전송한 실행 요청이 있으면 응답 또는 3초 기한을 기다린 뒤 같은 세션·에피소드의 최신 revision으로 정지를 요청한다. 연결이 끊겼거나 응답이 미확인 상태라면 관제 웹에서 실제 종료 여부를 확인한다. 편집 중인 목록은 그대로 남는다. 이 명령은 Manager가 소유한 계획만 중단한다.

패널은 브리지를 통해 `/deux_sim/sync_skill_list`를 비동기로 호출한다. 접수 여부는 **요청 결과**에서, 실제 종료와 교체 이력은 [관제 웹](http://localhost:8930/)에서 확인한다. **New Plan**에는 [지원하는 JSON 단계](ros2/README.md#behavior-manager와-목록-동기화)도 한 줄씩 넣을 수 있다. 관제 웹의 **계획 실행 내역**에서 `deliver_order`를 펼치면 품목별 하위 단계와 최종 주문 검증이 보인다. `grasp`를 펼치면 정렬과 집기가 보인다. 실행 중인 단계와 실패한 단계는 자동으로 펼쳐진다.

## 조작

기본 장면은 **진열 설정**과 같은 3열 배치 규칙으로 고피자 2개, 콜라 2개, 빵 봉투 1개를 놓는다. 빵 봉투는 0~3개로 조절할 수 있고 선반 카메라에서 `breadbag`으로 인식된다. 빵 봉투는 양손으로 각각 집고 놓을 수 있다. 기본 `deliver_order`는 고피자와 콜라만 배달한다. 진열 수량을 바꿔도 로봇 시작 위치와 트레이 설정은 주문 파일을 따르며 콜라 이름은 `cola`, `cola_2`, `cola_3` 순서로 유지된다. 이전 고정 좌표가 필요하면 `DEUX_ORDER_FILE=order.json`을 지정해 시작한다.

**진열 설정**에서 [찹쌀떡 4종](assets/chapssaltteok/preview.png) 중 원하는 맛을 체크하고 **선택 수량으로 다시 진열**을 누르면 맛별로 한 개씩 추가된다. 기본값은 모두 꺼짐이다. 찹쌀떡은 중심 간격 100 mm로 진열되며 포장과 끈이 본체와 함께 움직이는 단일 강체다. 개별 Pick·Place는 블루베리 크림치즈만 지원한다. 기본 배달 주문에는 찹쌀떡이 포함되지 않는다.

**Run deliver_mochi**는 맛에 관계없이 찹쌀떡 두 개를 한 트레이로 옮긴다. 진열 설정에서 두 맛 이상을 선택하고 다시 진열한 뒤 양손과 트레이가 빈 상태에서 실행한다. 로봇에 가까운 두 개를 차례로 오른손, 왼손으로 집어 트레이 양쪽에 놓는다. Task Manager Simulator의 New Plan에도 `deliver_mochi` 한 줄로 요청할 수 있다. 관제 웹에서 펼치면 물체별 정렬·집기·운반·놓기와 마지막 안착 확인까지 9단계를 볼 수 있다.

**Live**에서 동작 폴더를 열고 `Object`(물체)와 `Hand`(손)를 선택한다. 각 폴더의 선택은 독립적이며 실행 버튼을 눌러야 동작한다. 진열 설정에 포함되고 동작을 지원하는 물체만 목록에 표시된다.

- **Run Pick**에서 `Align Pick`으로 정렬한 뒤 `Pick`으로 집는다.
- **Run Grasp**에서 `Grasp`를 누르면 집기 정렬과 집기를 연속 실행한다.
- **Run Place**에서 집을 때와 같은 물체와 손을 선택하고 `Align Place` → `Place` 순으로 실행한다.
- 기본 장면에서 수집된 초기 상태의 시연을 재생하려면 **Run Layout**에서 레이아웃과 동작을 선택한다.

**찹쌀떡 모방학습용 집기 구간**은 `pick/<손>/<물체>`의 시작부터 완료까지다. `align_pick`은 먼저 리프트 관절 목표를 −0.100 m로 맞추고 높이와 속도가 안정된 뒤 양팔을 몸 쪽으로 부드럽게 접는다. 베이스 정렬 후 집는 손만 곡선을 따라 물체 위로 뻗으며 손가락을 펼친다. `pick`은 베이스와 리프트 목표를 유지하고 하강, 파지, 연속 상승, 접촉 유지 확인을 수행한다. 50 Hz 기준 176프레임(3.52초)이다. 손목 하강이 끝나기 약 0.17초 전부터 손가락을 닫고 상승 중에도 손가락을 조절한다. 학습 동작에는 해당 팔 7축과 손 7축만 사용한다. `grasp`와 `deliver_mochi`에서 수집할 때는 하위 단계 `pick`만 잘라낸다. `place`에는 리프트 동작이 포함된다.

[찹쌀떡 위치 회귀 검사](tests/check_mochi_positions.py)는 별도 MuJoCo 장면에서 블루베리 한 개를 놓고 기존 정렬 경로가 열렸던 70개 위치의 138개 손·위치 조합을 검사한다. Align 이후 60 ms와 500 ms를 각각 기다린 뒤 Pick을 실행한다. 선택한 팔과 손 외의 목표가 변하지 않는지, 4초 안에 집고 1.5초 뒤에도 80 mm 이상 들고 있는지 검사한다. 혼합 진열 검사에서는 매 물리 스텝마다 양팔과 손이 선반이나 주변 상품에 닿지 않는지 검사한다. ASPIRE는 이 검사의 결과 집계에만 사용한다. 두 저장소가 같은 상위 폴더에 있을 때 아래 명령으로 실행한다.

```bash
PYTHONPATH=.:../ASPIRE/src .venv/bin/python tests/check_mochi_positions.py
# 혼합 진열에서 앞줄 블루베리를 치운 뒤 양손으로 귤 찹쌀떡을 각각 집고 주변 물체 위치를 확인한다.
PYTHONPATH=.:../ASPIRE/src .venv/bin/python tests/check_mochi_positions.py --mixed
```

**블루베리 크림치즈 찹쌀떡**은 진열 설정에서 선택하고 빈 트레이로 시작한다. 집고 오래 대기하면 미끄러질 수 있으므로 **Task Manager Simulator → New Plan**에 아래 세 줄을 입력하고 **Submit New Revision**으로 연속 실행하는 것을 권장한다.

```text
grasp/right/mochi_blueberry
align_place/right/mochi_blueberry
place/right/mochi_blueberry
```

왼손은 세 줄의 `right`를 모두 `left`로 바꾼다. 진열 직후 `PYTHONPATH=. .venv/bin/python tests/check_gui_breadbag.py run right mochi_blueberry`로 검사할 수 있다.

**빵 봉투**는 빈 트레이에서 시작한다. 오른손으로 집어 놓으려면 Run Grasp와 Run Place에서 각각 `빵 봉투`와 `right`를 선택한다. 진열된 봉투가 여러 개면 로봇 쪽의 첫 봉투를 선택한다. [실행 검사](tests/check_gui_breadbag.py)는 초기 상태에서 `PYTHONPATH=. .venv/bin/python tests/check_gui_breadbag.py run right`로 실행한다. 전용 시뮬레이터의 실행 폴더에 맞춰 `run`을 바꾸고 왼손은 `left`를 지정한다.

CLI로 오른손 콜라 집기와 놓기를 실행하려면 다음 명령을 순서대로 실행한다. 각 명령의 `how: finished`를 확인한 뒤 다음 단계로 넘어간다.

```bash
./ctl play grasp/right/cola --wait
./ctl play align_place/right/cola --wait
./ctl play place/right/cola --wait
```

다시 시도할 때는 `./ctl reset`으로 초기 배치를 복원한다. 외부 에이전트는 ROS 2로 같은 도구를 호출하거나 여러 단계를 계획으로 제출할 수 있다. [레벨별 도구 안내](ros2/README.md#레벨별-도구-안내) · [ROS 2 실행 및 서비스 예시](ros2/README.md#실행)

손목 카메라로 콜라의 위치를 찾을 수 있다. GPU 호스트에 cuRoboV2-Fast를 추가 설치하면 에이전트가 `plan_motion` 한 번으로 목표 손목 자세까지의 IK와 궤적 최적화를 수행하고, `execute_trajectory`로 결과를 실행할 수 있다. [관측과 팔 조작 서비스 및 Python 예제](ros2/README.md#관측과-팔-조작을-조합하는-서비스)

## 집기 에피소드 수집

패키지에 포함된 `layouts/<layout>/<side>_<object>` 하나를 헤드리스 시뮬레이터에서 재생해 LeRobot v2.1 데이터셋으로 저장한다. 기본 장면을 사용하고, Linux 호스트에 EGL과 `ffprobe`(FFmpeg)를 준비한다. 새 출력 디렉터리를 지정한다.

```bash
uv pip install -r requirements-collect.txt
MUJOCO_GL=egl .venv/bin/python collect_episode.py layout_1/right_cola run/collection-right-cola
```

여러 리플레이를 한 데이터셋으로 모으려면 레이아웃을 나열하고 `--workers`를 지정한다. 전체 24개에는 `all`을 쓴다. 에피소드 순서는 입력 순서를 따른다. 워커 기본값은 1이다.

```bash
MUJOCO_GL=egl .venv/bin/python collect_episode.py --workers 2 \
  layout_1/right_cola layout_1/left_gopizza run/collection-batch
```

빵·떡 트레이 스킬과 자동 파지·포장 수집은 [트레이 포장 시연](tray-pick/README.md)을 참고한다.

수집기는 50 Hz 원본 명령을 30 Hz에서 직전 목표값 유지 방식으로 재생한다. 각 행은 제어 직전의 관측과 이어지는 한 주기에 적용할 명령을 담는다. 관절 순서는 `meta/info.json`의 `names`를 따른다. 베이스 x·y와 리프트는 m, 나머지 축은 rad다.

| 필드 | 의미 |
|---|---|
| `action`, `observation.state` | 40축 절대 목표와 같은 시점의 실제 관절값 |
| `action.ee_{left,right}_base` | 목표 관절값의 순기구학으로 계산한 손목 자세 |
| `observation.ee_{left,right}_base` | 관측 관절값에서 얻은 손목 자세. EE 양쪽 모두 해당 자세의 `base_link` 기준이며 순서는 x, y, z, qx, qy, qz, qw |
| `observation.images.*` | 정면 RGB·깊이, 좌우 손목 RGB, 정면 목표 bbox. 같은 물리 상태에서 렌더링한 640×480 영상 5개 |
| `timestamp`, `frame_index` | 에피소드 시작부터의 시뮬레이션 시간(초)과 0부터 시작하는 영상 프레임 번호 |

깊이 영상은 0~5 m를 0~255 밝기로 변환한 H.264 시각화이며, 미검출 픽셀은 0이다. bbox는 매 프레임에서 보이는 목표 인스턴스의 영역을 둘러싼다. 목표가 완전히 가려진 프레임에는 상자를 그리지 않는다.

출력의 `data/`에는 Parquet, `videos/`에는 MP4가 저장된다. `meta/episodes.jsonl`의 `success`는 마지막 시점에 지정한 손이 목표 물체와 접촉하고 시작 높이보다 4.5 cm 넘게 들었는지 나타낸다. 실패 시연도 이 필드로 구분한다. 수집기는 저장 전 시간 간격, 쿼터니언 길이, Parquet 행 수와 영상별 디코딩 프레임 수를 검사한다.

## GR00T 정책으로 오른손 콜라 집기

정책 서버와 DEUX 시뮬레이터를 같은 호스트의 별도 Python 환경에서 실행한다. 서버는 `2sin0/deux_cola_clean500_bbox_tcfm`의 리비전 `766220a31d1fe5dd557b2605c3da383f9a6649a5`를 사용한다. 첫 실행에서는 체크포인트와 Cosmos 백본을 Hugging Face 캐시에 내려받는다.

서버 소스를 준비한다. 아래 명령은 프로젝트 루트 기준이다.

```bash
mkdir -p run
git clone https://github.com/NVIDIA/Isaac-GR00T.git run/Isaac-GR00T
git -C run/Isaac-GR00T checkout --detach 65cc4a192e6d084650d97747308b6a8deb790722
```

DGX Spark에서는 아래처럼 GR00T 환경을 준비하고 서버를 시작한다. 이미 동일 커밋의 GR00T 환경이 있으면 `GROOT_SRC`와 `GROOT_PYTHON`을 지정해 재사용할 수 있다. 다른 GPU의 설치 순서는 [해당 커밋의 배포 안내](https://github.com/NVIDIA/Isaac-GR00T/blob/65cc4a192e6d084650d97747308b6a8deb790722/scripts/deployment/README.md)를 따른다.

```bash
(cd run/Isaac-GR00T && bash scripts/deployment/spark/install_deps.sh)
source run/Isaac-GR00T/.venv/bin/activate
source run/Isaac-GR00T/scripts/activate_spark.sh
./gr00t_policy/server
```

서버가 준비되면 두 번째 터미널에서 아래 명령을 실행한다. 클라이언트는 헤드리스 시뮬레이터를 열고 30 Hz로 진행한다. 기본 포트는 로컬 5555이며 서버의 `GROOT_PORT`와 클라이언트의 `--port`로 변경할 수 있다.

```bash
uv pip install --python .venv/bin/python -r requirements-policy.txt
MUJOCO_GL=egl .venv/bin/python run_gr00t.py --layout layout_1/right_cola --steps 150 --horizon 10
```

정면과 두 손목 RGB는 매 요청마다 갱신하고, 초록 bbox가 있는 첫 정면 영상은 고정한다. 모델은 오른팔·손가락 7축씩과 base 기준 손목 `xyz + rot6d`를 관측한다. 서버는 30스텝의 절대 EE 자세와 손가락 목표를 반환한다. 클라이언트는 앞의 `--horizon`개만 IK와 관절 제어로 실행한 뒤 다시 관측한다. 마지막 JSON의 `queries`는 실제 추론 횟수, `lift_m`는 캔 높이 변화다. 마지막에 캔이 오른손과 접촉하고 4.5 cm 넘게 들렸을 때 `success`가 참이다.

독립 실행과 Manager의 `groot_pick`은 horizon을 생략하면 첫 모델 응답의 행동 개수를 사용한다. 기본적으로 실행 예정 행동이 horizon의 40% 이하로 남으면 다음 추론을 요청한다. CLI는 `--refill-steps N`, Manager는 `refill_steps`로 조정한다. 0이면 청크 소진 후 요청한다. 비동기 실행 예시인 `--horizon 20 --prefetch-steps 5`는 15스텝을 실행한 뒤 추론을 요청한다. 20스텝에서 응답이 준비되면 교체하고, 늦으면 기존 30스텝 청크의 남은 명령을 계속 사용한다. 기존 청크가 소진되면 시뮬레이션은 기다린다. 새 청크에서 건너뛰는 인덱스는 관측 이후 실제 실행한 스텝 수이며, 유효한 명령이 없으면 새 관측으로 재요청한다. 결과 JSON의 `chunk_boundaries`에는 관측·교체 프레임, 건너뛴 스텝 수, 직전 명령, 실측 손목, 기존 청크의 다음 목표, 새 청크의 첫 실행 목표가 담긴다. 자세는 베이스 기준 xyz(m)와 rot6d 순서다.

정책이 도달하기 어려운 자세를 내면 클라이언트는 IK 반복 중 관절 한계 안에서 잔차가 가장 작았던 해를 적용한다. 기존 수동 조작 도구의 IK는 도달 오차가 크면 오류를 반환한다.

DGX Spark에서 실제 가중치로 150스텝씩 실행했다. `layout_1/right_cola`에서 horizon 10으로 15회 추론했고, horizon 30으로는 레이아웃 1~6에서 각각 5회 추론했다. 7회 모두 마지막 파지 판정은 실패했다. 같은 클라이언트에 기록된 EE·손가락 목표를 입력한 대조 실행에서는 레이아웃 1의 캔을 11.4 cm 들어 올렸다.

## 랜덤 주문 배달

콜라와 고피자를 각각 0~4개에서 독립적으로 뽑고 선반 위의 좌우 슬롯을 섞는다. 물체마다 앞뒤 위치와 슬롯 안의 좌우 위치도 무작위로 정한다. 같은 시드로 수량과 배치를 함께 재현할 수 있다. 아래 명령은 기본 카페와 별도의 시뮬레이터를 연다.

```bash
seed=$RANDOM
echo "$seed"
DEUX_ORDER_SEED=$seed ./ctl --run-dir "$PWD/run/order-$seed" up --scene "$PWD/scene.py" --port 9142
./ctl --run-dir "$PWD/run/order-$seed" eval 'order["counts"]'
./ctl --run-dir "$PWD/run/order-$seed" play deliver_order --wait
./ctl --run-dir "$PWD/run/order-$seed" quit
```

`how: finished`는 모든 주문 물체를 놓은 후 1초 동안 트레이 또는 그 위 물체의 지지가 유지되고 각 물체의 이동이 3 mm 이내였음을 뜻한다. `error`로 종료된 주문은 배달 실패로 집계한다.

### 진열 재고에서 주문 수량만 배달하기

`order-4x3.json`의 `items`는 선반 재고(고피자 6개, 콜라 6개)이고 `counts`는 트레이에 담을 수량이다. 기본 예시는 앞줄에서 각각 1개를 집는다. 현재 집기 동작은 선반의 앞줄에 맞춰 보정되어 있다.

```bash
DEUX_ORDER_FILE=order-4x3.json ./ctl --run-dir "$PWD/run/display-4x3" up --scene "$PWD/scene.py" --port 9143
./ctl --run-dir "$PWD/run/display-4x3" play deliver_order --wait
```

[episode 291](http://127.0.0.1:3013/local/deux-cola-left-400/episode_291)의 캔 배치 예시는 `DEUX_ORDER_FILE=order-episode-291.json`으로 선택한다. 원본 메타데이터의 4×4 캔 중심과 회전각을 사용하며, 혼합 주문 시연을 위해 캔 열 밖에 고피자 하나를 추가했다.

### 집기와 놓기 조정

`deliver_order`는 선반의 두 RGB-D 영상에서 선반면보다 높은 픽셀을 연결 성분으로 분할한다. [인식기](shelf_perception.py)는 색·높이·형상을 함께 확인해 콜라와 피자를 분류하고 바닥 중심의 월드 좌표(m)를 구한다. 카메라 보정값, 선반 높이, 포장 치수를 알고 있다고 가정한다. 같은 종류의 물체들은 두 시야와 이전 관측의 위치를 일대일 대응시켜 추적한다. 이 ID는 주문 실행 중에 부여한 시각 추적 ID다. 잡아서 선반에서 제거한 ID는 재사용하지 않는다.

선반 인식만 반복해 보려면 아래 두 번째 명령을 여러 번 실행한다. 새 주문이나 리셋 후에는 첫 명령으로 추적기를 새로 만든다.

```bash
./ctl --run-dir "$PWD/run/order-$seed" eval 'from shelf_perception import ShelfTracker; tracker = ShelfTracker()'
./ctl --run-dir "$PWD/run/order-$seed" eval 'print(tracker.observe(sim, origin[2]+height))'
```

- [집기](primitive_pick.py)에서는 추정 좌표를 기준으로 손목 IK를 풀어 접근하고 손가락을 닫는다. 들어올릴 때는 어깨와 팔꿈치 쪽 관절 4개로 손을 올리고 끝쪽 손목 관절 3개의 실제 각도 변화를 검사한다. 파지 검증에는 시뮬레이터 접촉과 물체 높이를 사용한다.
- [이동](cafe_navigation.py)은 카페 가구와 카운터를 반영한 정적 2D 비용지도를 사용한다. 선반에서 관측한 물체의 집기 자세나 테이블의 접근 자세를 목표로 주면 현재 차체 위치에서 주행 경로를 구한다. 지도는 시뮬레이터 장면에서 구성한다.
- [운반과 놓기](primitive_place.py)에서는 물체 중심을 착지점 위에 맞추고, 리프트와 팔의 손목 IK를 사용해 내린다. 손가락을 열기 전에 트레이 바닥 또는 이미 안착한 물체가 하중을 받는 접촉을 확인한다. 운반 중에는 시뮬레이터의 물체 자세와 접촉 데이터를 피드백으로 사용한다.
- [주문 실행](delivery.py)은 이 기본 동작으로 구성한 집기·운반·놓기를 연결하고, 마지막 물체를 놓은 뒤 전체 주문의 지지와 안정성을 확인한다.

## 시뮬레이션 검증 결과

기본 3열 진열에서 GUI **Run deliver_order**는 고피자 2개와 콜라 2개를 배달한다. 하위 단계 29개와 최종 트레이 상태는 [전체 배달 검사](tests/check_gui_delivery.py)로 검증한다.

아래 표는 개별 ROS 2 서비스에 대한 기존 검증 기록이다. 각 손과 물체에 대해 복합 동작 `grasp`와 개별 단계 `align_pick → pick → align_place → place`를 각각 초기 상태에서 실행했다.

| 물체 | 왼손 | 오른손 |
|---|---|---|
| 콜라 | 집기 및 트레이 놓기 완료 | 집기 및 트레이 놓기 완료 |
| 고피자 | 집기 및 트레이 놓기 완료 | 집기 완료. 트레이 정렬 중 파지 상실 |

오른손 고피자는 트레이를 향해 베이스를 회전할 때 `Lost gopizza before placement.`로 중단됐다. 개별 서비스와 전체 계획에서 같은 실패가 재현됐으며, 이후 놓기 단계는 실행되지 않았다. 이 결과는 기본 배치에서의 시뮬레이션 관측이며 반복 성공률이나 실기 성능 측정치는 아니다.

시뮬레이터를 띄우기 전에는 다음 두 검사로 데이터와 계획 실행 로직을 확인할 수 있다.

```bash
.venv/bin/python check_skills.py
PYTHONPATH=.:ros2 .venv/bin/python tests/check_plan_executor.py
```

## 구성

- `scene.py`가 기본 주문 `order.json`의 수량과 진열 템플릿 `order-cans-4x3-pizzas-1x4.json`으로 초기 배치를 만든다. 로봇 모델과 카메라 보정값은 `assets/`, `ref/`에 있다.
- [도구 카탈로그](ros2/tool_catalog.py)가 GUI와 ROS에서 쓰는 40개 도구 ID를 정의한다. [집기](pick_tools.py)와 [놓기](place_tools.py), [빵 봉투와 블루베리 찹쌀떡](package_tools.py) 루틴이 시뮬레이터의 관절 목표와 접촉 상태를 다룬다.
- `skills/`에는 지시문당 100개씩 총 400개의 30 Hz 제어 궤적과 정렬용 초기 관절값이 있다. `layouts/`에는 GUI용 24개 재생 동작이 있다.
- `robosimstudio_real2sim_agent/`는 GUI 폴더와 ROS 제어에 필요한 로컬 변경을 포함한 라이브 서버다. 물리 엔진은 requirements.txt의 RoboSimStudio 리비전을 사용한다.
- `ros2/`에는 독립 Behavior Manager, Jazzy 브리지, DEUX 사용자 정의 메시지와 관제 웹 서버가 있다. Docker를 사용할 수 있는 환경에서 GUI를 먼저 열고 별도 터미널에서 `./ros2/start`를 실행한다. 기본 ROS_DOMAIN_ID는 80이다. 토픽 및 서비스는 [ROS 사용법](ros2/README.md)을 참고한다.

원본 RGB·depth·MCAP 데이터셋과 이전 실험용 스크립트는 배포 범위에서 제외했다. 실행 중 생성되는 URDF, 소켓과 로그는 run/에 기록한다. 라이선스와 고지는 [LICENSE](LICENSE)와 [NOTICE](NOTICE)를 참고한다. 로봇·카메라 모델의 출처와 확인이 필요한 자산은 [배포 자산 목록](assets/PROVENANCE.md)에 정리했다.
