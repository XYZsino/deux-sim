# DEUX 라이브 GUI와 ROS 2

Jazzy 노드 `/deux_sim`이 열린 DEUX twin과 연결된다. 기본 도메인은 80이다. 같은 장면을 GUI에서 조작하거나 ROS에서 명령을 보낼 수 있다. 시뮬레이션이 일시정지된 동안에는 물리 시간이 진행하지 않는다.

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
| 출력 | /clock, /deux_sim/tool_status | rosgraph_msgs/msg/Clock, std_msgs/msg/String(JSON) |

관절명은 DEUX 형식(예: arm_l_joint1)이며, 전체 상태에는 베이스·리프트·손가락도 포함된다. 팔은 부분 관절과 여러 위치 waypoint를 지원한다. 시간 기준은 수신 당시 시뮬레이션 시각에 대한 time_from_start이며 선형 보간한다. 위치 궤적 토픽 인터페이스이며 FollowJointTrajectory 액션 서버와 속도·가속도 추종은 구현하지 않았다. 모바일은 동체 좌표계의 x/y/yaw 속도를 평면 베이스 모델에 적용하고 1초 후 타임아웃된다. 리프트는 STOP=0, UP=1, DOWN=2를 사용한다. 손 단독 명령은 참조 레포에서 의미를 확인한 열기 프리셋(action_state=2)을 지원한다. 물체별 닫기는 기존 Pick 서비스의 관절별 파지 자세를 사용한다. 실기 손 드라이버의 모터 ID·제스처 프리셋은 에뮬레이션하지 않는다.

관측 타이머의 목표 주기는 30 Hz이다. 영상은 구독자가 있을 때 렌더링하며 같은 관측의 상태·영상에는 같은 시뮬레이션 시각이 붙는다. 렌더링이나 GUI 부하에 따라 발행률은 달라질 수 있다. 

## 실행

GUI를 실행한 뒤 별도 터미널에서 `./ros2/start`를 실행한다.

```bash
docker exec -it deux-sim-ros bash
source /ws/install/setup.bash
ros2 topic echo /arm/joint_states --once
ros2 service call /deux_sim/align_pick/right/cola std_srvs/srv/Trigger '{}'
ros2 topic echo /deux_sim/tool_status --once
```

Align 성공 후 같은 손·물체의 pick을 호출한다. 서비스의 success는 요청 접수이며 응답 JSON의 serial을 상태 토픽의 last.serial과 맞춰 last.how가 finished인지 확인한다. 서비스 이름은 /deux_sim/{align_pick,pick,align_place,place}/{left,right}/{cola,gopizza}이다. GUI 루틴 실행 중에는 외부 관절 명령을 적용하지 않는다. 외부 제어를 해제하려면 /deux_sim/release_control (std_srvs/srv/Trigger)을 호출한다.

### 라이브 MCAP 기록

호스트의 ROS 2 Jazzy 터미널에서 GUI와 같은 도메인을 지정하고 기록한다. Ctrl+C로 종료하면 현재 디렉터리에 bag이 저장된다.

```bash
ROS_DOMAIN_ID=80 ros2 bag record -s mcap -o deux_pick \
  /clock /deux/joint_states /deux/left/ee_pose /deux/right/ee_pose \
  /camera/image_raw /deux/zed2i_left/depth /wrist_left/image_raw /wrist_right/image_raw \
  /camera/info /wrist_left/camera_info /wrist_right/camera_info /deux_sim/tool_status
```

### 에이전트의 전체 계획 실행

에이전트는 `/deux_sim/submit_plan` 서비스(`deux_sim_msgs/srv/SubmitPlan`)에 고유한 `plan_id`와 실행 순서대로 정렬한 `steps`를 한 번 보낸다. 각 단계는 기존 도구 서비스에서 `/deux_sim/`을 뺀 이름이다. 에이전트의 ROS 환경에도 이 레포의 `ros2/src/deux_sim_msgs` 패키지를 빌드하고 source한다. 제공된 컨테이너에는 이미 설치되어 있다.

```bash
docker exec -it deux-sim-ros bash
source /ws/install/setup.bash
ros2 service call /deux_sim/submit_plan deux_sim_msgs/srv/SubmitPlan \
  "{plan_id: order-001, steps: [align_pick/right/cola, pick/right/cola, align_place/right/cola, place/right/cola]}"
ros2 topic echo /deux_sim/plan_status --qos-durability transient_local
```

서비스의 accepted는 전체 계획 접수를 뜻한다. 실행기는 모든 도구 이름을 먼저 검증하고 현재 단계의 물리 동작이 성공하면 다음 단계를 실행한다. 상태 토픽은 JSON 문자열로 최신 계획의 plan_id, state, 0부터 시작하는 step_index, step, completed, total, error를 제공한다. state는 running, preempting, succeeded, failed, interrupted 중 하나다. 실패하면 해당 단계에서 종료된다. 에이전트는 현재 물체·로봇 상태를 확인하고 수정된 단계를 새 ID로 제출할 수 있다.

실행 중 일반 제출은 busy로 거절된다. 같은 ID와 같은 단계 목록을 재전송하면 중복 실행하지 않는다. ID 기록은 현재 시뮬레이터 프로세스 수명 동안 유지된다. GUI에서 리셋 등으로 실행을 끊으면 interrupted가 된다. 프로세스 재시작 후에는 에이전트가 현재 장면을 확인해야 한다.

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
