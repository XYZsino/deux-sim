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
