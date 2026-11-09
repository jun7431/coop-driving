# v3 초기 장면 — 등속 주행 데모

v3 프롬프트의 초기 배치를 직접 생성합니다. 기본 `simulate`는 Kit의 기존 데이터 장면을 선택하지 않습니다.

| 대상 | 초기 배치 |
|---|---|
| 도로 | 직선 3차로, 차로 중심 d = +3.5 / 0 / −3.5m |
| V1 | 2차로, s = 0m, v1 = 30m/s |
| 사고 차량 | 2차로, s = D_acc = 300m, 정지 |
| V2 | 1차로, s = −D_2 = −100m, v2 = 35m/s |

현재는 사용자가 요청한 **초기 속도 유지 예제**입니다. V1은 `controller.py`에서 가속도·곡률을 0으로 받고, V2는 초기 속도 그대로 로그를 재생합니다. 후보 6조합·협상·경로 추종·회피 기능은 아직 구현하지 않았습니다. 따라서 기본 장면에서 V1은 전방 사고 차량에 충돌하고 에피소드가 종료됩니다.

```bash
cd ~/AutonomousDriving/term_project
uv run coopmerge simulate --scenario v3 --gif
```

`outputs/episode/initial_scene.png`, `final_scene.png`, `episode.gif`, `metrics.json`, `trajectory.npz`가 생성됩니다. 영상 상단은 전체 배치, 하단은 V1 주변의 이동 뷰입니다. 차량 아이콘은 표시용이며 실제 충돌 검사는 차량 크기로 계산합니다.

값을 바꾸려면 다음처럼 실행합니다. 모르는 키는 에러로 처리합니다.

```bash
uv run coopmerge simulate --scenario v3 --set v1=28 --set D_acc=400 \
  --set D_2=80 --gif --out outputs/v3_demo
```

장면 파라미터 기본값과 출처는 `src/coopmerge/v3_scene.py`에 있습니다. `T_demo=15`는 이번 등속 데모의 최대 표시 시간이며 v3의 계획 길이 `T_plan`을 대신하는 값이 아닙니다. `D_turn=2000`은 장면 메타데이터에 남기고, 좌회전은 아직 실행하지 않습니다.

```text
term_project/
  .python-version       # Python 3.12
  pyproject.toml
  uv.lock
  src/coopmerge/
    controller.py       # 임시 예제: 초기 속도·진행 방향 유지
    cli.py              # 환경 확인 / 에피소드 실행
    v3_scene.py         # v3 초기 배치와 --set 파라미터
    v3_viz.py           # 전체 배치 + V1 확대 뷰
    sim/                # 예제의 운동 모델·관측·데이터·판정·시각화
    assets/fonts/       # 시각화용 폰트와 라이선스
  tests/                # 시뮬레이터 기본 검증
  notes/simulator_source.json
```

## 환경 확인

```bash
cd ~/AutonomousDriving/term_project
uv sync --extra dev
uv run coopmerge check --scenario v3
uv run --extra dev python -m pytest -q
```

`uv run`을 사용하면 가상환경을 따로 활성화할 필요가 없습니다. `check`는 제공된 장면 하나를 불러와 영 입력으로 한 스텝만 진행하는 연결 확인입니다.

## 개발 시작점

`src/coopmerge/controller.py`의 `compute_action(obs, env)`를 수정하면 다른 알고리즘으로 교체할 수 있습니다. 입력은 기본 271차원 관측과 현재 환경이며, 반환값은 `(env.num_envs, 2)` 모양의 PyTorch 텐서입니다.

| 출력 | 의미 | 정규화 범위 |
|---|---|---|
| `action[:, 0]` | 가속도 / `env.cfg.action.accel_scale` | −1 ~ 1 |
| `action[:, 1]` | 곡률 / `env.cfg.action.curv_scale` | −1 ~ 1 |

현재 예제 제어기로 바로 실행할 수 있습니다. 시뮬레이터는 첫 책임 충돌·도로이탈 또는 데모 시간 종료 시 에피소드를 끝냅니다.

```bash
uv run coopmerge simulate --scenario v3 \
  --out outputs/episode --gif
```

원본 Kit 장면을 명시적으로 선택할 때만 `--scenario kit --data ... --token ...`을 사용합니다.

```bash
uv run coopmerge simulate --scenario kit --data ../Physical_AI_Student_Kit/data \
  --token synth_s15500512_00003 --gif --out outputs/kit_example
```

Kit 장면은 원본처럼 0.1초, v3 초기 데모는 `dt_sim=0.01`초를 사용합니다. 기존 시뮬레이터 소스와 데이터 형식은 보존합니다. 가져온 파일의 출처와 해시는 `notes/simulator_source.json`에 기록되어 있습니다.
