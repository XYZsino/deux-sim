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

## 조작

1. Run Align에서 손과 물체에 맞는 지시문을 선택한다. 예를 들어 `Align: Pick up the coke with your right hand.`는 오른손에서 가장 가까운 콜라에 정렬한다.
2. 같은 손과 물체의 Pick을 실행한다. 성공하면 파지를 유지한다.
3. 같은 손과 물체의 Place 정렬을 실행한 뒤 Place를 실행한다.
4. 수집된 초기 상태에서 직접 시연을 재생하려면 Run Layout에서 레이아웃과 동작을 선택한다.

초기 장면에서 GUI의 Run Grasp를 선택하면 정렬과 집기를 연속 실행한다. CLI로 같은 작업을 수행하려면 다음 명령을 순서대로 실행한다. 각 명령의 `how: finished`를 확인한 뒤 다음 단계로 넘어간다.

```bash
./ctl play grasp/right/cola --wait
./ctl play align_place/right/cola --wait
./ctl play place/right/cola --wait
```

다시 시도할 때는 `./ctl reset`으로 초기 배치를 복원한다. 외부 에이전트는 ROS 2로 같은 도구를 호출하거나 여러 단계를 계획으로 제출할 수 있다. [레벨별 도구 안내](ros2/README.md#레벨별-도구-안내) · [ROS 2 실행 및 서비스 예시](ros2/README.md#실행)

손목 카메라로 콜라의 위치를 찾을 수 있다. GPU 호스트에 cuRoboV2-Fast를 추가 설치하면 에이전트가 `plan_motion` 한 번으로 목표 손목 자세까지의 IK와 궤적 최적화를 수행하고, `execute_trajectory`로 결과를 실행할 수 있다. [관측과 팔 조작 서비스 및 Python 예제](ros2/README.md#관측과-팔-조작을-조합하는-서비스)

## 랜덤 주문 배달

콜라와 고피자를 각각 0~4개에서 독립적으로 뽑고 선반 위의 좌우 슬롯을 섞는다. 물체마다 앞뒤 위치와 슬롯 안의 좌우 위치도 무작위로 정한다. 같은 시드로 수량과 배치를 함께 재현할 수 있다. 아래 명령은 기본 카페와 별도의 시뮬레이터를 연다.

```bash
seed=$RANDOM
echo "$seed"
DEUX_ORDER_SEED=$seed ./ctl --run-dir "$PWD/run/order-$seed" up --scene "$PWD/scene.py" --port 8932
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

기본 카페 장면에서 ROS 2 서비스로 확인한 결과다. 각 손과 물체에 대해 복합 동작 `grasp`와 개별 단계 `align_pick → pick → align_place → place`를 각각 초기 상태에서 실행했다.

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

- `scene.py`, `order.json`, `assets/`, `ref/`는 장면, 초기 배치, 로봇 모델과 카메라 보정값이다.
- [도구 카탈로그](ros2/tool_catalog.py)가 GUI와 ROS에서 쓰는 20개 도구 ID를 정의한다. [집기](pick_tools.py)와 [놓기](place_tools.py) 루틴이 시뮬레이터의 관절 목표와 접촉 상태를 다룬다.
- `skills/`에는 지시문당 100개씩 총 400개의 30 Hz 제어 궤적과 정렬용 초기 관절값이 있다. `layouts/`에는 GUI용 24개 재생 동작이 있다.
- `robosimstudio_real2sim_agent/`는 GUI 폴더와 ROS 제어에 필요한 로컬 변경을 포함한 라이브 서버다. 물리 엔진은 requirements.txt의 RoboSimStudio 리비전을 사용한다.
- `ros2/`에는 Jazzy 브리지와 DEUX 사용자 정의 메시지가 있다. Docker를 사용할 수 있는 환경에서 GUI를 먼저 열고 별도 터미널에서 `./ros2/start`를 실행한다. 기본 ROS_DOMAIN_ID는 80이다. 토픽 및 서비스는 [ROS 사용법](ros2/README.md)을 참고한다.

원본 RGB·depth·MCAP 데이터셋과 이전 실험용 스크립트는 배포 범위에서 제외했다. 실행 중 생성되는 URDF, 소켓과 로그는 run/에 기록한다. 라이선스와 고지는 [LICENSE](LICENSE)와 [NOTICE](NOTICE)를 참고한다. 로봇·카메라 모델의 출처와 확인이 필요한 자산은 [배포 자산 목록](assets/PROVENANCE.md)에 정리했다.
