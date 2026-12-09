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
