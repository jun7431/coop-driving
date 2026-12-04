# coop — 두 차량 협력 궤적 계획

직선 3차로에서 통신하는 두 차량 E, O가 각자 후보 궤적을 최적화하고, 후보와 비용을 교환해 충돌 없는 쌍 가운데 합산 비용이 가장 낮은 쌍을 함께 고릅니다. 비통신 차량 S는 장애물로 다룹니다.

- 기준 장면(`docs/scenario.tex`): E는 2차로를 30 m/s, O는 1차로에서 100 m 뒤를 35 m/s로 주행합니다. 정지한 S는 E 앞 400 m, 2차로에 있습니다.
- 설계 기준은 `docs/`, 작업 규칙은 `AGENTS.md`, 구현 중 내린 결정은 `notes/decisions_log.md`에 있습니다.
- 좌회전 동작, 목표 지점 도착, 실차 안전성은 검증하지 않았습니다.

## 구성

| 단계 | 내용 | 코드 |
| --- | --- | --- |
| 모드 | 같은 차로 앞에 S가 있으면 OAP, 없으면 FCP | `scene.py` |
| FCP | 목표 속도 v_x,0 + jΔv 후보 j = −3..3 (QP) | `planners/fcp.py` |
| OAP | 좌·우 차선 변경 L/R (QP), 차로 유지 K (SOCP) | `planners/lane_change.py`, `planners/lane_keeping.py` |
| 선택 | 9쌍 충돌 판정, 최소 합산 비용, 동점 규칙, 가능한 쌍이 없으면 Fallback | `cooperation.py` |
| 추종 | pure pursuit + feedforward/PD | `control.py` |
| 폐루프 | 0.1 s마다 측정 상태에서 다시 계획, 12 s 실행 | `simulation.py` |

QP/SOCP는 cvxpy(기본 solver Clarabel)로 풉니다.

## 설치

Ubuntu(WSL2), Python 3.12, uv 환경에서 확인했습니다. GPU와 ffmpeg는 필요 없습니다.

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh    # uv가 없을 때만
git clone https://github.com/jun7431/coop-driving.git
cd coop-driving
uv python install 3.12
uv sync --locked --extra dev
uv run --locked coop check                         # "Simulation ready"가 나오면 정상
uv run --locked --extra dev python -m pytest -q
```

## 실행

```bash
uv run --locked coop simulate --out outputs/run1          # 기본 장면 12 s
uv run --locked coop simulate --gif --out outputs/run2    # 애니메이션 포함
```

- `--out`은 새 폴더나 빈 폴더여야 합니다. 기존 결과를 덮어쓰지 않습니다.
- 설계에서 정의하지 않은 상황(OAP–OAP 조합 등)이 생기면 오류를 출력하고 종료 코드 1로 멈춥니다.

| 파일 | 내용 |
| --- | --- |
| `metrics.json` | 전체 설정, seed, 초기 상태, 요약(최초 접촉·도로 이탈 시각, Fallback 시각, 선택 쌍 횟수) |
| `cycles.json` | cycle(0.1 s)별 모드, 후보와 비용·탈락 이유, 충돌 없는 쌍 F, 최소 비용 쌍 M, 선택 쌍, Fallback 여부 |
| `steps.npz` | step(0.01 s)별 E·O·S 상태, clip 전후 명령, 접촉·도로 이탈, cycle별 추종한 계획 궤적(`planned`)과 후보 궤적(`candidates`, infeasible·Fallback은 NaN) |
| `scene.png` | 주행 경로 |
| `states.png` | p_y, 속도, 가속도·곡률 명령 |
| `decisions.png` | cycle별 선택 후보와 모드 |
| `episode.gif` | E를 따라가는 실제 축척 애니메이션: 위에 차량별 mode 배지(OAP·FCP·Fallback), 가운데 확대 평면도(E 뒤 20 m ~ 앞 60 m, 추종 궤적과 1 s 간격 계획 위치), 아래 전체 범위 평면도 (`--gif`) |
| `candidates.gif` | 같은 화면에 cycle별 E·O의 feasible 후보 궤적(선택 쌍 굵은 선, 나머지 가는 연한 선, 두 평면도 모두 끝점 또는 화면을 벗어나는 지점에 라벨)과 후보별 비용을 표시한 애니메이션 (`--gif`) |

## 설정

기본값은 [`src/coop/configs/v3.toml`](src/coop/configs/v3.toml) 하나에 있습니다. 한 번만 바꾸려면 `--set 테이블.키=값`, 파일 전체를 바꾸려면 `--config 경로`를 씁니다. 모르는 키나 잘못된 값은 오류가 납니다.

| 테이블 | 내용 |
| --- | --- |
| `[scene]` | 초기 속도·위치, 차로, 차량 크기, 실행 시간 (`scenario.tex`) |
| `[randomization]` | 초기 조건 변동. 기본은 꺼짐(`enabled=false`), 켜면 실제 seed가 `metrics.json`에 기록됨 |
| `[planner]` | horizon, 속도·가속도 한계, 차선 변경·차로 유지 파라미터 (`simulation.tex` 3절) |
| `[selection]` | 충돌 판정 마진, 동점 허용오차 |
| `[solver]` | cvxpy solver, 부정확 해 허용 여부, 제약 재검증 허용치 |
| `[controller]` | lookahead, 피드백 게인, 입력 스케일 (`controller.tex`) |
| `[cost]` | 비용 가중치 `w_p`, `w_l`, `r_a`, `r_s`, `T_term` (튜닝 파라미터) |

```bash
--set cost.w_l=5                     # 가중치 변경
--set randomization.enabled=true     # 초기 조건 변동 켜기 (seed 무작위)
--set randomization.seed=42          # 같은 초기 조건 재현
```

설정 파일에서 `PROVISIONAL`로 표시된 값은 팀이 아직 확정하지 않은 잠정값입니다.

## 저장소 구조

| 경로 | 내용 |
| --- | --- |
| `docs/` | 설계 문서 (구현 기준) |
| `src/coop/` | 구현 |
| `tests/` | 테스트 |
| `notes/decisions_log.md` | 코드에서 내린 결정 기록 |
| `outputs/` | 실행 결과 (Git에서 제외) |

Kit 호환 모드만 외부 데이터가 필요합니다: `uv run --locked coop check --scenario kit --data <Kit data 폴더>`
