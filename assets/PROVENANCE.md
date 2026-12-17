# 배포 자산과 출처

| 경로 | 확인한 출처와 범위 |
|---|---|
| `robot_source/deux_description/`, `deux_visuals/` | DEUX 로봇 설명과 원본·경량화 메시를 포함한다. 파일별 출처와 해시는 [복사 기록](robot_source/portability_manifest.json), [본체 메시 기록](deux_visuals/body_visual_manifest.json), [손 메시 기록](deux_visuals/hand-update-manifest.json)에 있다. DEUX 원본 패키지의 라이선스는 Apache-2.0이다. [원본 패키지](https://github.com/XYZ-WONO/DEUX/tree/533d791b6fa543bb1e223e379cbd10f98c08f42f/src/deux_description) · [원본 라이선스 사본](robot_source/deux_description/LICENSE) |
| `zed/meshes/zed2i.stl` | Stereolabs 원본 커밋의 메시와 바이트 단위로 일치한다. [원본 메시](https://github.com/stereolabs/zed-ros2-description/blob/22468247c1653d08a1e213809f3e9ce76291487d/meshes/zed2i.stl) · [원본 라이선스 사본](zed/meshes/LICENSE) |
| `zed/urdf/deux_fixed_zed2i.urdf` | DEUX 장면용 고정 베이스 모델이다. 파일에 기록된 ZED 장착 자세는 시뮬레이션용 임시값이다. |
| `../original_view/cafe/` | 카페 시설 메시와 색상표를 만드는 [생성 코드](../original_view/cafe/build.py)가 포함된다. |
| `tower*.obj`, `tower.json`, `wood_veneer.jpg`, `coca_cola_355ml/`, `gopizza_cheese/` | 장면·제품 메시와 텍스처다. 원 저작자와 재배포 조건을 확인할 자료가 필요하다. |
| `breadbag_model_v6/` | 제공된 `DEUX_mujoco/assets/breadbag_model_v6/mesh`의 OBJ, MTL, RGB 텍스처를 사용한다. 원본 `simulation.json`의 중심 오프셋을 적용해 충돌점 10개 구간을 볼록 껍질 OBJ로 변환하고 `sim/deux_conveyor.py`와 같이 두께 2 mm의 받침을 추가했다. 질량 80 g은 시뮬레이션 설정값이다. |
| `chapssaltteok/` | 제공된 IMG_3047.jpg, IMG_3052.jpg에서 손바닥 폭을 85 mm로 가정해 본체 약 72 × 60 × 40 mm, 포장 포함 약 159 × 60 × 42 mm로 추정했다. 제공된 4종 포장 도안을 wrappers.png로 저장하고 맛별 OBJ에 UV로 매핑했다. 충돌 형상은 본체와 양쪽 포장 끝의 볼록 껍질 3개이며 단일 강체의 질량은 80 g으로 가정했다. |

## ROS 인터페이스

- `deux_hand_msgs`와 `deux_sim_msgs`는 각 패키지의 메타데이터에 Apache-2.0을 명시한다. [손 인터페이스](../ros2/src/deux_hand_msgs/package.xml) · [시뮬레이터 서비스](../ros2/src/deux_sim_msgs/package.xml)
- `deux_lift_controller_interfaces`의 라이선스는 확인이 필요하다. 확인한 원본 버전에도 라이선스가 `TODO`로 남아 있다. [원본 패키지 선언](https://github.com/XYZ-WONO/DEUX/blob/533d791b6fa543bb1e223e379cbd10f98c08f42f/src/deux_lift/deux_lift_controller_interfaces/package.xml)
