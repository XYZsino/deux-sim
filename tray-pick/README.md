# DEUX 트레이 포장 시연

상위 저장소의 Python 3.12 환경과 카페, DEUX, 소금빵 에셋을 사용한다. 저장소 루트에서 `uv venv --python 3.12`와 `uv pip install -r requirements.txt`를 실행하면 된다.

```bash
cd tray-pick
TRAY_SEED=2 ./ctl up --port 8923
```

http://localhost:8923 의 **Run 오른손으로 빵·떡 담기**에서 검증한 4개 배치를 실행한다. DEUX는 몸통 높이를 유지하며 오른손으로 집는다. 떡은 트레이 쪽 열부터 정렬하고, 빵은 봉투를 세워 놓을 여유가 큰 빈칸에 담는다. 박스는 뚜껑을 연 상태로 고정돼 있다.

**Reset**은 같은 배치를 복원한다. 포장 모드에서 **무작위 재배치**를 누르면 빵과 떡을 포함해 총 2~4개를 다시 진열한다. **무작위 진열로 전환**은 별도의 8개 진열 모드를 연다. 서버를 종료할 때는 `./ctl quit`을 실행한다.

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

## 오른손 빵 포장 수집

`collect_bread_packing.py`는 기존 파지 데이터의 오른손 빵 타겟을 시드로 섞고, 저장된 파지 궤적의 마지막 상태에서 상자에 내려놓는 동작을 이어 수집한다. 손은 타겟 위에서 먼저 정렬하고 나서 하강한다. 방해 물체 접촉이 없고, 손을 뗀 뒤 빵 봉투가 상자 바닥에 2초간 선 경우를 `run/right_bread_packing_seed0/replays/`에 저장한다. `--pilot 12`로 무작위 후보 12개를 먼저 검증할 수 있다.

`export_grasps.py --packing --workers 4`는 성공 시연을 같은 폴더의 `dataset/`에 LeRobot v2.1로 저장한다. 기존과 동일한 정면·양손목 RGB와 첫 프레임 타겟 bbox를 포함한다.

앞줄·뒷줄의 중앙과 오른쪽을 각각 250개씩 수집하려면 `collect_bread_packing.py --count 1000 --rows both`를 사용한다. 원본은 `run/right_bread_packing_both_1000_shift6cm_seed0/`에 저장한다. 실시간 포장 화면은 아래 명령으로 열고, 변환할 때는 `export_grasps.py --packing-source run/right_bread_packing_both_1000_shift6cm_seed0 --workers 4`를 사용한다.

```bash
python monitor_grasps.py --run run/right_bread_packing_both_1000_shift6cm_seed0 --goal 1000 --port 8928 --camera packing --box-shift-right .06
```
