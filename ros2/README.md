# DEUX 라이브 GUI와 ROS 2

Jazzy 노드 `/deux_sim`이 열린 DEUX twin과 연결된다. 기본 도메인은 80이다. 같은 장면을 GUI에서 조작하거나 ROS에서 명령을 보낼 수 있다. 일시정지하면 일반 물리 스텝이 멈춘다. GUI나 ROS에서 도구를 실행하면 완료될 때까지 해당 루틴에 필요한 스텝이 진행된다.

## 레벨별 도구 안내

에이전트가 직접 결정할 동작의 범위에 따라 도구를 네 레벨로 구분한다. 레벨은 호출 순서를 뜻하지 않는다. 예를 들어 오른손으로 콜라를 집는 작업은 레벨 3의 `grasp` 한 번으로 실행할 수 있다. 아래 서비스 이름 앞에는 `/deux_sim/`을 붙인다.

| 레벨 | 도구 | 언제 사용하는가 |
|---|---|---|
| 1 · 기본 제어 | `solve_ik`, `execute_trajectory`, `close_gripper` | 관절 해만 구하거나, 준비된 관절 궤적을 실행하거나, 손을 닫을 때 사용한다. 손 닫기만으로 물체가 들렸는지는 확인할 수 없다. |
| 2 · 인식과 모션 계획 | `localize_object`, `plan_motion`, `move_to_pose` | 물체의 가시 표면 위치를 추정하고 에이전트가 목표 손목 자세를 정한다. 궤적을 먼저 검토하려면 `plan_motion`, 도달까지 한 번에 요청하려면 `move_to_pose`를 호출한다. |
| 3 · 카페 작업 | `align_pick`, `pick`, `grasp`, `align_place`, `place` | 손과 물체를 지정해 집거나 트레이에 놓는다. `grasp`는 집기 정렬과 집기를 연속 실행한다. 물체를 쥔 뒤에는 `align_place → place` 순서로 놓는다. |
| 4 · 계획 실행 | `submit_plan` | 여러 카페 작업을 한 번에 제출하고 진행·실패 상태를 확인한다. `steps`에는 레벨 3의 도구 ID를 실행 순서대로 넣는다. |

레벨 3의 도구 ID는 `동작/손/물체` 형식이다. 5개 동작, 2개 손(`left`, `right`), 2개 물체 종류(`cola`, `gopizza`)로 20개 조합이 있다. 오른손으로 콜라를 트레이에 놓는 계획의 예는 `[grasp/right/cola, align_place/right/cola, place/right/cola]`다. [개별 작업 서비스](#실행-완료를-기다리는-도구-서비스) · [관측과 팔 조작](#관측과-팔-조작을-조합하는-서비스) · [계획 제출](#에이전트의-전체-계획-실행)

## 제어 및 관측 토픽

| 방향 | 토픽 | 메시지 |
|---|---|---|
| 입력 | /arm/deux_arm_controller/joint_trajectory | trajectory_msgs/msg/JointTrajectory |
| 입력 | /mobile/cmd_vel | geometry_msgs/msg/Twist |
| 입력 | /lift/control | deux_lift_controller_interfaces/msg/LiftCommand |
| 입력 | /hand/{left,right}/cmd | deux_hand_msgs/msg/HandCtlMessage |
| 출력 | /arm/joint_states, /mobile/joint_states, /deux/joint_states | sensor_msgs/msg/JointState |
| 출력 | /mobile/deux_mobile_controller/odom | nav_msgs/msg/Odometry |
| 출력 | /deux/{left,right}/ee_pose | geometry_msgs/msg/PoseStamped, base_link 기준 |
| 출력 | /camera/image_raw, /wrist_left/image_raw, /wrist_right/image_raw | sensor_msgs/msg/Image, rgb8 |
| 출력 | /deux/zed2i_left/depth | sensor_msgs/msg/Image, 32FC1, m |
| 출력 | /camera/info, /wrist_left/camera_info, /wrist_right/camera_info | sensor_msgs/msg/CameraInfo |
| 출력 | /robot_description, /arm/robot_description, /mobile/robot_description | std_msgs/msg/String, transient local |
| 출력 | /deux_sim/plan_status | std_msgs/msg/String(JSON), transient local |
| 출력 | /clock, /deux_sim/tool_status | rosgraph_msgs/msg/Clock, std_msgs/msg/String(JSON) |

관절명은 DEUX 형식(예: arm_l_joint1)이며, 전체 상태에는 베이스·리프트·손가락도 포함된다. 팔은 부분 관절과 여러 위치 waypoint를 지원한다. 시간 기준은 수신 당시 시뮬레이션 시각에 대한 time_from_start이며 선형 보간한다. 위치 궤적 토픽 인터페이스이며 FollowJointTrajectory 액션 서버와 속도·가속도 추종은 구현하지 않았다. 모바일은 동체 좌표계의 x/y/yaw 속도를 평면 베이스 모델에 적용하고 1초 후 타임아웃된다. 리프트는 STOP=0, UP=1, DOWN=2를 사용한다. 손 단독 명령은 참조 레포에서 의미를 확인한 열기 프리셋(action_state=2)을 지원한다. 물체별 닫기는 기존 Pick 서비스의 관절별 파지 자세를 사용한다. 실기 손 드라이버의 모터 ID·제스처 프리셋은 에뮬레이션하지 않는다.

관측 타이머의 목표 주기는 30 Hz이다. 영상은 구독자가 있을 때 렌더링하며 같은 관측의 상태·영상에는 같은 시뮬레이션 시각이 붙는다. 렌더링이나 GUI 부하에 따라 발행률은 달라질 수 있다. 

## 실행

저장소 루트에서 `./ctl up --port 8922`로 GUI를 먼저 시작한다. 두 번째 터미널에서 브리지를 실행하고 계속 켜 둔다.

```bash
./ros2/start
```

이 스크립트가 저장소의 메시지·서비스 정의를 빌드하고 Jazzy 컨테이너를 시작한다. 세 번째 터미널에서 컨테이너에 접속해 관절 상태를 확인한다.

```bash
docker exec -it deux-sim-ros bash
source /ws/install/setup.bash
ros2 topic echo /arm/joint_states --once
```

아래 ROS 명령은 이 컨테이너 셸에서 실행한다. 외부 클라이언트는 브리지와 같은 `ROS_DOMAIN_ID`(기본 `80`)를 사용한다. 각 집기 예시는 손이 비어 있는 초기 장면에서 시작한다. 예시 사이에 초기화가 필요하면 호스트에서 `./ctl reset`을 실행한다.

| 호출 방식 | 호출자가 받는 응답 | 실행 결과 확인 |
|---|---|---|
| 동작별 서비스 (예: `/deux_sim/grasp`) | 실행 종료 후 `success`, `message` | 서비스 응답 |
| 도구 ID별 Trigger (예: `/deux_sim/grasp/right/cola`) | 시작 요청의 접수 여부와 실행 번호 | `/deux_sim/tool_status` |
| `/deux_sim/submit_plan` | 계획 접수 여부 | `/deux_sim/plan_status` |

### 실행 완료를 기다리는 도구 서비스

각 서비스는 `side`(`left`, `right`)와 `object`(`cola`, `gopizza`)를 받는다.

| 서비스 | ROS 타입 | 성공 시점 |
|---|---|---|
| `/deux_sim/align_pick` | `deux_sim_msgs/srv/Tool` | 집기 시작 자세에 정렬 완료 |
| `/deux_sim/pick` | `deux_sim_msgs/srv/Tool` | 같은 손·물체로 정렬한 뒤 파지 완료 |
| `/deux_sim/align_place` | `deux_sim_msgs/srv/Tool` | 물체를 쥔 상태로 트레이에 정렬 완료 |
| `/deux_sim/place` | `deux_sim_msgs/srv/Tool` | 같은 손·물체로 정렬한 뒤 트레이에 놓고 안정성 확인 |
| `/deux_sim/grasp` | `deux_sim_msgs/srv/Grasp` | 집기 정렬과 파지 모두 완료 |

오른손으로 콜라를 집어 트레이에 놓으려면 아래 명령을 순서대로 호출하고 각 응답의 `success`를 확인한다.

```bash
ros2 service call /deux_sim/grasp deux_sim_msgs/srv/Grasp "{side: right, object: cola}"
ros2 service call /deux_sim/align_place deux_sim_msgs/srv/Tool "{side: right, object: cola}"
ros2 service call /deux_sim/place deux_sim_msgs/srv/Tool "{side: right, object: cola}"
```

Python에서는 예를 들어 `node.create_client(Tool, "/deux_sim/place")`로 만든 클라이언트에 `Tool.Request(side="right", object="cola")`를 전달한다. 잘못된 인자나 다른 도구 실행 중의 요청은 즉시 거절하며, 실행 실패나 중단 사유는 `message`로 반환한다. 통신 오류로 결과를 확인할 수 없으면 재시도하기 전에 손과 물체 상태를 확인한다. 외부 ROS 워크스페이스에도 갱신된 `deux_sim_msgs`를 빌드하고 source해야 한다.

### 관측과 팔 조작을 조합하는 서비스

Python 에이전트에서 `deux_sim_msgs.srv`의 아래 타입으로 ROS 클라이언트를 만든다. 서비스 이름 앞에는 `/deux_sim/`을 붙인다. 각 응답의 `success`와 `message`를 확인한 뒤 다음 동작을 결정한다. 이 서비스들은 인자가 있는 개별 호출이며, `submit_plan.steps`는 기존 도구 ID 목록을 받는다.

| 서비스 (타입) | 입력 | 성공 시 결과 |
|---|---|---|
| `solve_ik` (SolveIK) | `side`, 손목의 목표 `target` (Pose) | cuRobo가 독립적으로 계산한 관절각 7개(rad). 팔은 움직이지 않는다. |
| `plan_motion` (PlanMotion) | `side`, 같은 `target` | IK 후보를 구하고 B-spline 궤적을 최적화해 각 웨이포인트의 관절각과 시간을 반환한다. 사전에 `solve_ik`를 호출할 필요가 없다. |
| `execute_trajectory` (ExecuteTrajectory) | `side`, `trajectory` (JointTrajectory) | 관절 한계, 속도, 시작 자세 및 현재 장면에서의 충돌을 확인한 뒤 시간 지정 경로를 실행한다. 최종 관절 오차가 각 0.035 rad 이내일 때 완료된다. |
| `localize_object` (LocalizeObject) | `object` 인스턴스 이름, `camera` | 가시 표면의 대표 위치(m)와 사용한 픽셀 수. 시뮬레이터의 인스턴스 분할 영상과 같은 프레임의 깊이를 사용한다. |
| `move_to_pose` (MoveToPose) | `side`, 같은 `target` | 같은 cuRobo 계획 및 실행 경로를 거친 후 관절 오차 및 측정한 손목 자세 오차(1 cm, 0.06 rad 이내)를 확인한다. |
| `close_gripper` (CloseGripper) | `side` | 손의 닫기 프리셋을 적용하고 손가락 자세 또는 대상 접촉을 확인한다. 물체가 들렸는지는 별도로 확인해야 한다. |

위치와 자세는 `base_link` 기준이다. 자세는 `/deux/{side}/ee_pose`와 같은 손목 프레임을 사용하며 방향은 단위 쿼터니언(x, y, z, w)이다. 팔 관절 순서는 선택한 팔의 1~7번이다. 계획 모델은 URDF의 관절 속도 한계와 0.8 rad/s 중 작은 값을 사용한다. 외부 위치 궤적은 1 rad/s(수치 허용치 1%), 시작 오차 0.05 rad 이내만 허용한다.

물체는 `cola`, `cola_2`, `gopizza`, `gopizza_2` 중에서 지정한다. 기본 카메라는 `right_wrist_rgb`이며 `left_wrist_rgb`와 `zed2i_left`도 지정할 수 있다. 물체가 가려져 유효한 깊이 픽셀이 없으면 실패한다. 예를 들어 초기 장면에서 왼쪽 손목 카메라로 콜라를 찾는 명령은 다음과 같다.

```bash
ros2 service call /deux_sim/localize_object deux_sim_msgs/srv/LocalizeObject "{object: cola, camera: left_wrist_rgb}"
```

#### cuRoboV2-Fast 설치와 계획 실행

`solve_ik`, `plan_motion`, `move_to_pose`는 **시뮬레이터 호스트**의 Python 환경에서 GPU를 사용한다. Linux aarch64, NVIDIA GB10, Python 3.12, CUDA 13에서 검증했다. 아래는 이 환경에서 저장소 루트의 Bash로 실행하는 명령이다. ARM64에서 휠이 없는 `embreex`는 선택적 CPU 광선 추적 모듈이며 이 계획 경로에서 사용하지 않는다.

```bash
uv pip install --python .venv/bin/python --index-url https://download.pytorch.org/whl/cu130 'torch==2.14.1+cu130'
uv pip install --python .venv/bin/python --excludes <(echo 'embreex; platform_machine == "aarch64"') -r requirements-planner-cu13.txt
```

호스트 시뮬레이터를 새로 시작하고 별도 터미널에서 브리지를 실행한다. `plan_motion → execute_trajectory`가 기본 호출 순서다. `plan_motion`은 시뮬레이터를 움직이지 않으며 `move_to_pose`는 한 요청에서 계획과 실행을 마친다. 첫 요청은 GPU 커널 컴파일 때문에 오래 걸릴 수 있다. [cuRoboV2-Fast 릴리스](https://github.com/NVlabs/curobo/releases/tag/v0.9.0)

플래너는 요청 시점의 리프트 자세를 기준으로 한쪽 팔의 경로를 계산한다. 카운터·트레이·반대쪽 팔은 충돌 박스로, 움직이는 팔과 손은 충돌 구로 표현한다. 파지가 확인된 물체는 손목과 함께 움직이는 충돌 형상으로 포함하고 질량·무게중심·관성을 갱신한다. 실행기는 최적화된 중간 웨이포인트와 시각을 받아 제어 틱 사이를 선형 보간한다. 계획 반환 전과 실행 시작 전에는 MuJoCo 장면에서도 경로를 샘플링해 접촉을 검사한다. 계획 이후 장애물이 계속 움직이는 상황에서의 회피는 검증 범위 밖이다.

#### 시뮬레이션 검증

기본 장면에서 ROS 2로 손목 방향을 유지하며 3.5 cm 상승을 요청했다. 고정한 의존성을 설치하고 시뮬레이터를 새로 시작한 실행에서 오른팔은 34개 웨이포인트(0.652초)를 따라갔고 최종 위치 오차는 3.8 mm였다. ROS 관절 상태를 첫 실행 샘플 시각에 맞춰 시간 보간한 계획과 비교한 RMS 오차는 0.0069 rad였다. 왼팔의 최종 오차는 4.2 mm였다. 기존 `grasp`로 오른손에 콜라를 집은 뒤에도 3.5 cm 상승을 계획·실행했고, 최종 오차 4.2 mm와 콜라 접촉 유지를 확인했다. 같은 장면에서 콜라를 오른손 경로의 시작점에 겹치게 한 검사에서는 동일 목표의 재계획이 실패했고, 장애물이 생기기 전에 만든 궤적도 실행 직전 손바닥과 콜라의 충돌 검사에서 거부됐다. 이 수치는 해당 장면의 개별 실행 결과다.

[Python 호출 예제 및 검증](../tests/check_manipulation.py)은 현재 손목 자세에서 3.5 cm 위로 이동하고 원위치로 돌아오며, 손가락 움직임과 물체 관측을 확인한다. 변경된 인터페이스는 브리지를 종료한 후 `./ros2/start`로 다시 빌드한다. 호스트의 저장소 루트에서 아래 명령을 실행한다.

```bash
./ctl reset
docker exec -i deux-sim-ros bash -c 'source /ws/install/setup.bash && python3 -' < tests/check_manipulation.py
```

### 접수 즉시 응답하는 도구 서비스

`grasp/right/cola`는 오른손 콜라 정렬과 집기를 한 도구로 실행한다. 정렬에 실패하면 집기를 시작하지 않는다. 서비스로 호출하려면 다음 명령을 사용한다.

```bash
ros2 service call /deux_sim/grasp/right/cola std_srvs/srv/Trigger '{}'
```

이 방식은 다섯 동작 모두에 적용된다. 응답의 `serial`과 `/deux_sim/tool_status`의 `last.serial`이 일치할 때 `last.how`가 `finished`인지 확인한다. GUI 루틴 실행 중에는 외부 관절 명령을 적용하지 않는다. 외부 제어는 `/deux_sim/release_control` (Trigger)로 해제한다.

계획의 `steps`에도 같은 도구 ID를 쓴다. 예를 들어 `[grasp/right/cola, align_place/right/cola, place/right/cola]`는 콜라를 집어 트레이에 놓는다. 계획 상태에서 `grasp`는 한 단계로 집계된다. 손은 `left` 또는 `right`, 물체는 `cola` 또는 `gopizza`를 지정한다.

### 라이브 MCAP 기록

호스트의 ROS 2 Jazzy 터미널에서 GUI와 같은 도메인을 지정하고 기록한다. Ctrl+C로 종료하면 현재 디렉터리에 bag이 저장된다.

```bash
ROS_DOMAIN_ID=80 ros2 bag record -s mcap -o deux_pick \
  /clock /deux/joint_states /deux/left/ee_pose /deux/right/ee_pose \
  /camera/image_raw /deux/zed2i_left/depth /wrist_left/image_raw /wrist_right/image_raw \
  /camera/info /wrist_left/camera_info /wrist_right/camera_info /deux_sim/tool_status
```

### 에이전트의 전체 계획 실행

에이전트는 `/deux_sim/submit_plan` 서비스(`deux_sim_msgs/srv/SubmitPlan`)에 고유한 `plan_id`와 실행 순서대로 정렬한 `steps`를 한 번 보낸다. 각 단계는 `grasp/right/cola`처럼 동작·손·물체를 포함한 도구 ID다. 에이전트의 ROS 환경에도 이 레포의 `ros2/src/deux_sim_msgs` 패키지를 빌드하고 source한다. 제공된 컨테이너에는 이미 설치되어 있다.

```bash
ros2 service call /deux_sim/submit_plan deux_sim_msgs/srv/SubmitPlan \
  "{plan_id: order-001, steps: [align_pick/right/cola, pick/right/cola, align_place/right/cola, place/right/cola]}"
ros2 topic echo /deux_sim/plan_status --qos-durability transient_local
```

서비스의 accepted는 전체 계획 접수를 뜻한다. 실행기는 모든 도구 이름을 먼저 검증하고 현재 단계의 물리 동작이 성공하면 다음 단계를 실행한다. 상태 토픽은 JSON 문자열로 최신 계획의 plan_id, state, 0부터 시작하는 step_index, step, completed, total, error를 제공한다. state는 running, preempting, succeeded, failed, interrupted 중 하나다. 실패하면 해당 단계에서 종료된다. 에이전트는 현재 물체·로봇 상태를 확인하고 수정된 단계를 새 ID로 제출할 수 있다.

GUI의 **Run** 버튼은 루틴을 계획(`gui-…`)으로 제출한다. **Run deliver_order**는 트레이에 부족한 품목마다 `detect → navigate → align → pick → transport → place → verify`를 실행하고 마지막에 `verify_order`로 수량과 안정성을 확인한다. 예를 들어 `pick/left/gopizza/2`는 두 번째 피자를 왼손으로 집는 단계다. 각 단계는 해당 계획 안에서만 유효하며 ROS 개별 명령으로 노출되지 않는다. 다른 Run 루틴은 단일 단계다.

실행 중 추가 클릭은 거절되며 GUI는 ROS revision을 올리지 않는다. 새 ROS revision은 GUI 계획을 교체할 수 있다. `./ctl play`는 기존 직접 재생 경로를 사용한다.

실행 중 일반 제출은 busy로 거절된다. 같은 `plan_id`, 같은 순서의 `steps`, 같은 `replaces_plan_id`로 재전송하면 중복 실행하지 않는다. ID 중복 검사는 현재 에피소드 안에서 적용된다. 이전 에피소드의 기록은 SQLite에서 조회할 수 있다. GUI에서 리셋 등으로 실행을 끊으면 interrupted가 된다. 프로세스 재시작 후에는 에이전트가 현재 장면을 확인해야 한다.

### Behavior Manager와 목록 동기화

브리지를 다시 빌드한 뒤 `/deux_sim/behavior_status`의 JSON에서 현재 `episode_id`와
`list_revision`을 읽는다. 단일 로봇 ID는 `deux`다. 초기 revision은 -1이며
에피소드마다 0 이상의 정수를 증가시킨다. 리셋, 장면 교체, 호스트 재시작 시 새 에피소드가 발급된다.

```bash
ros2 topic echo /deux_sim/behavior_status --once --qos-durability transient_local
# 위 출력의 episode_id로 교체한다.
episode=EPISODE_ID
ros2 service call /deux_sim/sync_skill_list deux_sim_msgs/srv/SyncSkillList \
  "{episode_id: '$episode', robot_id: deux, plan_id: pickup, list_revision: 1, mode: execute_list, steps: [align_pick/right/cola], skill_timeout_sec: 60.0}"
ros2 service call /deux_sim/sync_skill_list deux_sim_msgs/srv/SyncSkillList \
  "{episode_id: '$episode', robot_id: deux, plan_id: stop-2, list_revision: 2, mode: clear_and_stop, steps: []}"
ros2 service call /deux_sim/get_plan deux_sim_msgs/srv/GetPlan \
  "{episode_id: '$episode', plan_id: pickup}"
```

- 각 명령은 고유한 plan_id를 사용한다. 최신 명령의 동일한 재전송은 저장된 상태를 반환한다.
  과거 revision, 동일 revision의 다른 요청, 잘못된 에피소드는 거부한다.
- `execute_list`는 기존 계획의 제너레이터를 닫고 새 계획을 등록한다. 첫 실행 전에는
  `pending`이고 이때 교체되면 `superseded`로 끝난다. 실행 중 교체되면 `preempted`가 된다.
  `submit_plan`의 체크포인트 인계는 기존 방식으로 제출한 계획끼리 사용한다.
- `clear_and_stop`은 GUI를 포함한 호스트 스크립트 큐 전체와 ROS 어댑터의 보류 명령을 정리한다.
  응답은 소프트웨어 정리 결과다. 물리 속도가 0인지 별도로 관측해야 한다.
- `skill_timeout_sec`는 단계별 실제 경과 시간으로 0이면 비활성화된다. 제너레이터가
  제어권을 반환할 때 검사한다. 긴 동기 연산 중에는 정지와 시간 초과 처리가 지연될 수 있다.
- 정상 샘플은 약 10 Hz와 계획 상태 변경 시 발행된다. 2초 동안 샘플이 없으면 브리지가
  `unavailable`을 보고한다. 브리지 자체의 단절은 구독자가 마지막 수신 시각으로 감시한다.
- 실행 실패 후 `recovering`에서는 새 revision으로 재계획해야 한다. 새 동작 전에 유한한 물리 상태를
  검사하고 손 접촉 정보를 기록한다. 호스트 재시작 시 미완료 계획은 `interrupted`로 기록하고
  `faulted`로 차단한다. 장면을 확인하고 리셋한 다음 새 에피소드로 제출한다.
- 실행 기록은 호스트 실행 디렉터리의 `plans.sqlite3`에 보존된다. 실행 디렉터리는 호스트마다
  분리한다. 이력 자동 삭제는 없으므로 장기 운영 시 디스크 사용량을 확인한다.

단위 검증은 `PYTHONPATH=.:ros2 .venv/bin/python tests/check_behavior_manager.py`로 실행한다.
`tests/check_behavior_ros.py`는 전용 시뮬레이터의 새 에피소드와 ROS 브리지에서 실행한다.
오른팔 정렬을 시작하고 교체한 뒤 정지하므로 다른 작업이 없는 환경에서 사용한다.

### 공통 스킬 실행 인터페이스

두 계획 서비스의 `steps`는 문자열 배열이다. 기존 도구 ID와 인자가 포함된 JSON 문자열을
한 배열에 섞을 수 있다. Python 클라이언트에서 다음처럼 만든다.

```python
import json

steps = [
    json.dumps(dict(skill="navigate_to", x=4.91, y=-10.055, yaw=0.015)),
    json.dumps(dict(skill="navigate_to", x=4.94, y=-10.055, yaw=0.0)),
    json.dumps(dict(skill="set_gripper", side="right", close=False)),
    "align_pick/right/cola",
]
```

예제는 기본 카페 장면의 시작 위치로 돌아온 후 콜라를 정렬한다. 다른 장면에서는 도킹
위치와 물체 위치를 확인한다. `skill` 외의 필드는 해당 ROS 서비스 요청과 같은 단위와 구조를 쓴다.

| skill | 인자 |
|---|---|
| navigate_to | x, y, yaw (월드 좌표, m와 rad) |
| move_joints | side, joint_names, positions, seconds |
| move_wrist | side, target (base_link 기준 Pose), seconds |
| move_to_pose | side, target (cuRobo 계획 후 실행) |
| execute_trajectory | side, trajectory (JointTrajectory) |
| set_gripper | side, close (boolean) |
| close_gripper | side |
| groot_pick | target (콜라 인스턴스), steps (기본 150), horizon (1~30, 기본 10), port (기본 5555) |

GR00T는 호스트에 `requirements-policy.txt`를 설치하고 로컬 `gr00t_policy/server`를 실행한 뒤
`json.dumps(dict(skill="groot_pick", target="cola"))`로 요청한다. 현재 장면의 우측 팔과 손을
사용하므로 정면 카메라에 해당 캔이 보이고 양손이 비어 있어야 한다. 추론 대기 중에도 시뮬레이션이
진행된다. 마지막에 오른손 접촉과 4.5 cm 초과 상승을 함께 확인한다.

실행기는 전체 목록의 도구 ID와 인자 구조를 수락 전에 검사한다. 현재 위치, 경로 충돌, 접촉 등
장면 의존 조건은 실행 시점에 검사한다. 한 스크립트가 순차 실행하며 측정값을 반환한 단계는
`get_plan`의 `step_results`에서 0부터 시작하는 문자열 인덱스로 조회한다. 예를 들어
`step_results["1"]["measured"]`는 두 번째 이동의 최종 위치다. 실패한 단계 이후의 동작은 실행하지 않는다.
`plan_motion`과 `solve_ik`는 계산 결과만 반환하는 개별 ROS 서비스로 호출한다.

### 실행 중 계획 교체

새 요청의 `replaces_plan_id`를 현재 실행 중인 계획 ID로 지정한다. 일반 제출에서는 빈 문자열로 둔다. 서비스 정의가 바뀌었으므로 외부 에이전트도 최신 `deux_sim_msgs`를 다시 빌드하고 source해야 한다.

```bash
ros2 service call /deux_sim/submit_plan deux_sim_msgs/srv/SubmitPlan \
  "{plan_id: order-002, replaces_plan_id: order-001, steps: [align_place/right/cola, place/right/cola]}"
```

예시는 오른손에 콜라를 들고 이동 중일 때 사용한다. 실행기는 도구 이름과 ID를 검증한 뒤 기존 계획의 상태를 `preempting`으로 바꾸고 남은 도구를 차단한다. 동시에 대기 가능한 교체는 하나다. 같은 요청을 재전송해도 실행 횟수는 늘지 않는다.

- 집기 정렬이나 접촉 전 접근은 목표 자세를 유지하며 정지한다. 손이 물체와 접촉한 뒤에는 파지 성공 또는 실패까지 확인한다.
- 트레이 이동은 파지를 유지한 상태에서 위치 목표를 고정하고 베이스·리프트 속도가 안정될 때까지 기다린다. 고피자 운반 자세로 손목을 돌리는 중이면 해당 자세 전환을 먼저 마친다.
- 놓기 하강 중에는 지지 전이면 파지를 유지해 멈춘다. 트레이 지지를 감지해 손을 열기 시작한 뒤에는 놓기와 안정성 검사를 끝낸다.
- 교체 후 상태 메시지의 `previous`에는 기존 ID, `preempted`, 완료 개수, 마지막 단계와 양손 접촉 물체가 들어간다. 새 도구는 인계된 장면에서 자체 실행 조건을 검사한다. 손 접촉이나 정지 확인이 실패하면 기존 계획은 failed가 되고 새 계획은 시작하지 않는다. 이때 `replacement_id`와 `replacement_error`를 확인한다.


## 서비스 검증 재현

시뮬레이터와 브리지를 실행한 상태에서 **호스트의 저장소 루트**에서 실행한다. 두 검사는 오른손과 콜라를 사용한다. 각 테스트를 시작하기 전에 호스트에서 아래의 `./ctl reset`을 실행해 장면을 초기화한다.

```bash
./ctl reset
docker exec -i deux-sim-ros bash -c 'source /ws/install/setup.bash && python3 -' < tests/check_tool_services.py
./ctl reset
docker exec -i deux-sim-ros bash -c 'source /ws/install/setup.bash && python3 -' < tests/check_grasp_service.py
```

첫 검사는 네 개별 서비스의 완료 응답을 확인한다. 두 번째 검사는 복합 집기의 완료와 잘못된 손 이름, 실행 중 다른 요청, 물체를 쥔 상태의 재집기가 거부되는지 확인한다. 두 스크립트는 성공 시 종료 코드 0을 반환한다. [손·물체별 검증 결과](../README.md#시뮬레이션-검증-결과)

### 독립 호출 도구와 진열 GUI

각 서비스는 `/deux_sim/` 아래에 있다. 이동 서비스는 동작이 끝난 후 실측값을 반환한다.

| 서비스 | 요청 | 결과 |
|---|---|---|
| `observe_shelf` | 빈 요청 | RGB-D 시각 추적 ID, 종류, 월드 XYZ(m), 관측 시뮬레이션 시각(s). 리셋·장면 재구성 시 ID를 새로 부여한다. |
| `navigate_to` | 월드 x, y(m), yaw(rad) | 비용지도 주행 후 실측 x, y, yaw |
| `move_wrist` | side, base_link 상대 target(Pose), seconds | 로컬 IK와 관절 보간 후 실측 손목 Pose(base_link) |
| `set_gripper` | side, close(true/false) | 실제 손가락 관절값과 시뮬레이터 접촉 물체 이름. 접촉만으로 파지 성공을 판정하지 않는다. |
| `move_joints` | side, joint_names, positions, seconds | 선택한 팔 관절(예: arm_l_joint4, rad)과 lift_joint(m)를 동기 이동하고 요청 순서대로 실측값을 반환한다. 리프트 목표는 구간 내 등속이다. |
| `solve_ik` | side, base_link 상대 target(Pose) | 기존 cuRobo 서비스가 계산한 7개 팔 관절값. 로봇은 움직이지 않는다. |

`navigate_to`의 지도는 정적 가구와 차체를 모델링한다. `move_joints`와 `move_wrist`는 저수준 모션 명령이며 팔과 적재물에 대한 전역 충돌 회피를 수행하지 않는다. 궤적의 충돌 검사가 필요한 단일 팔 작업은 기존 `plan_motion`과 `execute_trajectory`를 사용한다.

```bash
ros2 service call /deux_sim/observe_shelf deux_sim_msgs/srv/ObserveShelf '{}'
ros2 service call /deux_sim/set_gripper deux_sim_msgs/srv/SetGripper '{side: left, close: false}'
```

시뮬레이터의 **진열 설정**에서 고피자 0~16개와 콜라 0~12개를 선택할 수 있다. 각 종류는 최대 3열이다. **선택 수량으로 다시 진열**을 누르면 장면을 재구성하므로 진행 중 동작과 트랙 ID가 초기화된다. 도구는 배달 순서나 트레이 안착을 자동으로 판단하지 않는다. 별도의 실행 디렉터리를 사용하면 브리지 실행 시 `DEUX_RUN_DIR`을 해당 디렉터리의 절대 경로로 설정한다.

### 고정 CCTV

GUI의 **Cameras → cctv → Look through**에서 선반·로봇·트레이를 함께 보는 고정 시점을 선택한다.
`/deux_sim/get_cctv` (`deux_sim_msgs/srv/GetCctv`)는 빈 요청을 받아 호출 시점의
`sensor_msgs/Image`를 반환한다. 응답의 `success`를 확인한 뒤 `image`를 읽는다.
영상은 922×960 RGB8이며 헤더에는 시뮬레이션 시각과 `cctv_optical` 프레임 ID가 들어 있다.
시뮬레이터의 eval에서도 `get_cctv()`로 같은 고정 카메라의 RGB 배열을 읽을 수 있다.

### Behavior Manager 대시보드

시뮬레이터와 ROS 브리지가 실행 중인 PC에서 저장소 루트 기준으로 실행한다.

```bash
.venv/bin/python ros2/dashboard.py
```

브라우저에서 http://127.0.0.1:8930/ 을 연다. 별도 인스턴스에서는
`--run-dir`, `--container`, `--port`를 지정한다. 기본 실행 디렉터리와 컨테이너 이름은
`ros2/start`의 `DEUX_RUN_DIR`, `DEUX_ROS_CONTAINER`와 같다. 대시보드는 해당 컨테이너에서
ROS 구독자를 실행하고, 호스트에서 SQLite를 읽는다. localhost에서만 접속할 수 있다.

- 실시간 화면은 `/deux_sim/behavior_status`와 DB 이벤트를 약 0.5초마다 확인한다.
  구조도에서 모듈을 선택하거나 상태 전이 화면에서 출발 상태를 바꿀 수 있다.
- 과거 에피소드를 선택한 후 계획 실행 내역에서 스킬 이름을 누르면 시작 시점으로, 이벤트를 누르면 해당 이벤트 시점으로 이동한다. 품목별로 단계를 접거나 펼칠 수 있다.
  재생은 기록된 이벤트 시각을 따른다. 로봇 제어 요청은 보내지 않는다. JSON 내보내기는
  선택한 에피소드의 계획, 이벤트와 관측된 수신 공백을 저장한다.
- `plans.sqlite3`의 `execution_events`는 계획 상태와 같은 트랜잭션으로 기록한다.
  도입 전 에피소드는 기존 최종 상태만 제공한다. 별도의 `dashboard.sqlite3`에는
  대시보드가 관측한 같은 에피소드의 2초 초과 ROS 정상 샘플 수신 공백을 저장한다.
  화면의 개별 수신 표시는 최근 정상 샘플 600개까지다.
- SQL 실행 시간은 계획 행의 INSERT/UPDATE 시간이며 커밋은 제외한다. VLA 시간은
  모델 요청부터 응답까지의 대기 시간이고 모션 계획 시간은 경로 검증을 포함한다.
  선점 지연은 ROS 수신에서 이전 계획 종료 기록까지의 시간이다. 물리 정지는 별도 측정한다.
- `docs/behavior-dashboard.html`을 직접 열면 예시 시나리오 7개를 오프라인에서 볼 수 있다.
  실행 로그와 수신 공백은 자동 삭제하지 않는다.

검증 명령은 `PYTHONPATH=.:ros2 .venv/bin/python tests/check_behavior_dashboard.py`다.
