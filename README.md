# DEUX 카페 시뮬레이터

DEUX 양팔 로봇으로 카운터의 콜라와 고피자를 집어 트레이에 놓는 시뮬레이터다. GUI와 ROS 2는 같은 물리 상태를 사용한다.

## 실행

Linux, Python 3.12, uv 환경에서 레포 루트에서 실행한다.

```bash
uv venv --python 3.12
uv pip install -r requirements.txt
./ctl up --port 8922
```

브라우저에서 http://localhost:8922 를 연다. 기존 RoboSimStudio 환경을 사용할 때는 해당 인터프리터를 PYTHON으로 지정할 수 있다. GUI는 기본으로 tiled 렌더러를 사용한다. 종료 명령은 `./ctl quit`이다.

## 조작

1. Run align에서 손과 물체에 맞는 지시문을 선택한다. 예를 들어 `Align: Pick up the coke with your right hand.`는 오른손에서 가장 가까운 콜라에 정렬한다.
2. 같은 손과 물체의 Pick을 실행한다. 성공하면 파지를 유지한다.
3. 같은 손과 물체의 Place 정렬을 실행한 뒤 Place를 실행한다.
4. 수집된 초기 상태에서 직접 시연을 재생하려면 Run layout에서 레이아웃과 동작을 선택한다.

에이전트는 ROS 2 서비스 `/deux_sim/submit_plan`으로 순서가 정해진 전체 계획을 제출할 수 있다. 실행기는 각 도구의 성공을 확인한 뒤 다음 단계를 시작한다. [계획 제출 예시와 상태 메시지](ros2/README.md#에이전트의-전체-계획-실행)

## 구성

- `scene.py`, `order.json`, `assets/`, `ref/`는 장면, 초기 배치, 로봇 모델과 카메라 보정값이다.
- `skills/`에는 지시문당 100개씩 총 400개의 30 Hz 제어 궤적과 정렬용 초기 관절값이 있다. `layouts/`에는 GUI용 24개 재생 동작이 있다.
- `robosimstudio_real2sim_agent/`는 GUI 폴더와 ROS 제어에 필요한 로컬 변경을 포함한 라이브 서버다. 물리 엔진은 requirements.txt의 RoboSimStudio 리비전을 사용한다.
- `ros2/`에는 Jazzy 브리지와 DEUX 사용자 정의 메시지가 있다. Docker를 사용할 수 있는 환경에서 GUI를 먼저 열고 별도 터미널에서 `./ros2/start`를 실행한다. 기본 ROS_DOMAIN_ID는 80이다. 토픽 및 서비스는 [ROS 사용법](ros2/README.md)을 참고한다.

원본 RGB·depth·MCAP 데이터셋과 이전 실험용 스크립트는 배포 범위에서 제외했다. 실행 중 생성되는 URDF, 소켓과 로그는 run/에 기록한다. 모델과 메시지의 외부 재배포 시 각 원본 자산의 권리를 확인해야 한다.
