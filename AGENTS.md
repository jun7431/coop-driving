# AGENTS.md — term_project (`coop`)

이 저장소에서 일하는 코딩 에이전트(Codex, Claude Code 등)가 작업 전에 읽는 지침이다. 팀원이 읽어도 현재 상태를 알 수 있게 썼다.

- 마지막 갱신: 2026-11-10, 브랜치 `sim/v1-baseline`, 커밋 `248ff75` 기준
- **규칙 절(§1, §2, §8–§12)은 팀만 고친다.** 에이전트는 고치지 않는다.
- **상태 절(§3–§7, §13)은 사실을 적은 것이다.** 코드가 바뀌어 틀린 줄이 생기면 에이전트가 그 줄만 고치고 보고에 적는다.
- 이 파일은 에이전트 보고를 바탕으로 저장소 밖에서 썼다. 상태 절의 내용이 실제 코드와 다르면 코드가 맞다. 발견하면 고치고 보고한다.

## 코딩 원칙
- 요청한 문제와 범위만 해결한다. 관련 있어 보여도 요청하지 않은 기능이나 문제를 임의로 추가하지 않는다.
- 코드는 가능한 한 간결하고, 사람이 읽고 이해하기 쉽게 작성한다.
- 꼭 필요하지 않은 추상화, 일반화, 설정 옵션, 예외 처리는 추가하지 않는다.
- 범위를 넓혀야 할 이유가 있으면 먼저 핵심 작업을 마치고, 필요한 이유를 짧게 설명한다.

## 0. 무엇이 기준인가

서로 다르면 위에 있는 것이 이긴다.

1. 사용자가 이번 대화에서 준 지시
2. `docs/design_doc.md` — 팀이 쓴 Design Doc (2026-11-10 현재 저장소에 없음)
3. 이 파일
4. `notes/decisions_log.md`에서 `team`으로 표시된 행
5. 현재 코드의 동작

과거 프롬프트(`term_project_claude_code_prompt.md` v2.2, `term_project_claude_code_prompt_v3.md`)는 기준이 아니다. 팀이 2026-11-10에 "현재 구현을 기준으로 한다(B안)"고 정했다.

## 1. 프로젝트

- **수업:** Introduction to Autonomy Behaviors (Fall 2026). Term project.
- **팀:** 김준휘(코드 담당), Changyeon Rou(Design Doc 담당, 호칭 "창연이 형").
- **문제:** 직선 3차로 도로. V1은 2차선을 30 m/s로 달리는데 300 m 앞 같은 차로에 사고 차량이 서 있다. V1은 2 km 뒤 좌회전해야 해서 1차선(가장 왼쪽)을 선호한다. 1차선에는 V2가 100 m 뒤에서 35 m/s로 오고 있다.
- **접근:** 두 차량은 통신한다(지연 0, 손실 0). 각 차량이 공격적 후보(`progress`: 자기 진행 우선)와 양보적 후보(`yield`)를 1개 이상 만들어 서로 보낸다. 모든 조합 중 제약을 다 만족하는(feasible) 조합만 남기고, 비용이 가장 작은 조합을 고른다. 주기적으로 실제 상태에서 다시 계획한다. 고른 궤적은 pure pursuit로 따라간다.
- **비용의 뜻:** 시간 효율 + 승차감 + 안전. 구성 요소는 계획 구간 안의 진행 거리, 최종 속도, 가속도 크기, 종단 비용(차선 선호)이다.

## 2. 수업 규칙 (반드시 지킨다)

이 수업은 "코드는 팀이 쓴 Design Doc을 따르고, 다르면 문서에 이유를 남긴다"는 방식으로 채점한다. 리뷰에서는 교수가 팀원 한 명을 지목해 "코드가 내렸지만 문서에 없는 결정 하나를 말하라"고 묻는다. "AI가 했다"는 0점이다. 아래 규칙은 전부 여기서 나온다.

1. **Design Doc은 팀이 쓴다.** 에이전트는 Design Doc의 문장을 쓰거나 고치지 않는다. 초안도 쓰지 않는다. 요청받으면 비판만 한다(§12).
2. **결정은 팀이 한다.** 기준 문서에 없는 결정(기본값, 동점 처리, 경계 조건, 실패 뒤 행동, 가중치, 합격 기준)이 필요하면 임의로 정하지 않는다. 진행에 꼭 필요하면 임시값을 넣고 `# PROVISIONAL` 주석을 달고, `notes/decisions_log.md`에 적고, 보고한다.
3. **테스트 기대값은 사람이 정한다.** 에이전트가 계산한 수치를 기대값으로 쓴 테스트에는 `@pytest.mark.ai_expected`를 붙인다. 숨기려고 skip하지 않는다. 팀이 손으로 확인하면 그때 표시를 뗀다(§10).
4. **깨진 테스트를 기대값을 고쳐서 통과시키지 않는다.** 원인, 영향받는 테스트, 선택지를 보고하고 멈춘다.
5. **실패를 숨기지 않는다.** 계획·결정 함수는 상태를 반환한다. feasible 조합이 없으면 궤적을 반환하지 않는다. 검사하지 않은 궤적을 만들어 내지 않는다.
6. **한 번에 한 가지.** 기능 하나 → 그 테스트 → 커밋.
7. **합격 기준(gate)은 팀이 결과를 보기 전에 정한다.** 에이전트는 기준값을 채우지 않는다. 기준이 없으면 보고서에 "gate not set by team"으로 적는다.
8. **결과는 상황별로 따로 보고한다.** 여러 상황을 평균한 단일 점수를 만들지 않는다.
9. **결과 해석은 요청받을 때만 한다.** 스윕이나 비교 실험은 숫자와 조건만 표로 낸다.

## 3. 저장소와 환경

| 항목 | 값 |
| --- | --- |
| 경로 | `~/AutonomousDriving/term_project` (WSL2 Ubuntu) |
| 원격 | `github.com/jun7431/coop-driving` (`origin`) |
| 패키지 | `coop` (`src/coop/`) |
| Python | 3.12, `uv`로 관리 (`.python-version`, `pyproject.toml`, `uv.lock`) |
| 브랜치 | `main` = `06e9ef4` (초기 설정). 작업은 `sim/v1-baseline` |
| 상위 폴더 | `~/AutonomousDriving/`의 강의 자료·과제는 읽기 전용. 저장소로 복사하지 않는다 |

### 명령

```bash
# 테스트 (2026-11-10 기준 127 passed; 기존 수치 검사는 랜덤화 비활성화)
.venv/bin/python -m pytest -q

# 장면 점검
.venv/bin/python -m coop check

# t=0에 한 번 계획하고 실행
.venv/bin/python -m coop simulate --plan --gif --out outputs/<새 폴더>

# 1초마다 다시 계획하며 실행
.venv/bin/python -m coop simulate --replan --gif --out outputs/<새 폴더>

# 고정 기준 궤적 추종 데모
.venv/bin/python -m coop simulate --demo lane-change   # slowdown, combined

# 설정 덮어쓰기 (모르는 키는 에러)
.venv/bin/python -m coop simulate --plan --out outputs/<새 폴더> \
    --set v1=28 --set replanning.horizon=20 --set tracking.position_kp=0
```

- `--demo`, `--plan`, `--replan`은 함께 쓸 수 없다.
- `--plan`과 `--replan`은 **빈 출력 폴더**가 필요하다. 기존 결과 폴더를 덮어쓰지 않는다.
- `outputs/`, `*.gif`, `*.mp4`, `*.npz`는 git이 무시한다.
- 설정 키 이름은 `src/coop/configs/v3.toml`이 기준이다.

### 파일 구조

```
src/coop/
  configs/v3.toml          유일한 기본 설정 (장면 / tracking / planning / replanning)
  v3_scene.py              SceneConfig, TrackingConfig, TOML 읽기, --set 적용과 검증
  planning_config.py       CandidateSpec, PlanningConfig, ReplanningConfig
  v3_env.py                V3Env: V1·V2 적분, 접촉·도로 이탈 판정, get_state()
  v3_rollout.py            run_simulation, 상태·입력·이벤트 기록, SimulationStop
  controller.py            0 입력 훅 (compute_actions, compute_action)
  tracking.py              ReferencePath, SpeedProfile, TrackingController (pure pursuit + 종방향 피드백)
  feasibility.py           check_trajectories, check_execution, RuntimeSafetyMonitor, occupied_lanes
  planning.py              Candidate, CandidateMessage, vehicle_cost, evaluate_messages, plan_once, save_plan
  replanning_reference.py  현재 상태에서 후보 다시 만들기 (ConnectedSpeedProfile, ActionProgress)
  replanning.py            ReplanningController
  v3_viz.py, tracking_viz.py, planning_viz.py, replanning_viz.py   그림
  cli.py, __main__.py      명령줄 진입점
  sim/                     수업에서 받은 Kit 시뮬레이터 (출처: notes/simulator_source.json)
  assets/fonts/
tests/
  conftest.py  test_simulation.py  test_v3.py  test_tracking.py
  test_planning.py  test_replanning.py  test_cli.py
notes/
  decisions_log.md         코드가 쓰는 모든 값·규칙과 누가 정했는지
  simulator_source.json
outputs/                   실행 결과 (git 무시)
```

## 4. 현재 구현 사양

용어: **one-shot** = t=0에 한 번 계획(`--plan`). **재계획** = 주기마다 다시 계획(`--replan`). **Kit** = 수업에서 제공한 시뮬레이터.

### 장면과 차량 모델

- 직선 3차로. s = 종방향, d = 횡방향. 1차선이 가장 왼쪽이다. 사고 차량은 s=300, d=0(2차선)에 정지. 좌회전 지점은 s=2000.
- 차량 모델은 Kit의 가속도·곡률 입력 모델이다(팀 결정). kinematic bicycle이 아니다.
- 입력은 정규화된 `(2, 2)` 텐서, 행 순서는 V1, V2. 물리 명령을 정규화한 뒤 [−1, 1]로 자른다.
- 초기 배치는 기준값이다. `[randomization]`이 기본 활성화되어 환경 생성 때 속도·종방향 위치·사고 거리만 한 번 바뀐다. 정수 seed로 재현하며 `randomization.enabled=false`이면 기준값 그대로다. `env.base_scene`은 기준 설정, `env.scene`은 실제 설정이다. 추종·계획·재계획은 실제 설정을 사용한다.

### 후보와 메시지

- 차량마다 후보 목록을 가진다. 기본은 `progress`와 `yield` 2개씩(2×2). **개수는 고정이 아니다.** 설정의 `planning.v1_candidates`, `planning.v2_candidates`로 바꾼다.
- 기본 후보의 뜻: V1 `progress`는 속도를 유지하며 1차선으로 변경. V1 `yield`는 20 m/s로 감속하다 4초에 차선변경을 시작하는 고정 일정. V2 `progress`는 차로와 속도 유지. V2 `yield`는 `v2_slow`(20 m/s)까지 감속.
- 차선변경 기준 궤적은 4초짜리 quintic이고 양 끝의 횡속도·횡가속도가 0이다.
- 후보는 `CandidateMessage` 목록으로 메모리 안에서 주고받는다.

### Feasibility (제약 검사)

`check_trajectories`가 [0, horizon]을 `eval_dt`(0.01 s) 간격으로 표본해 검사한다.

- 회전한 차체끼리의 접촉(SAT): V1–V2, 차량–사고 차량
- 차로 점유와 안전 간격: `gap ≥ min_gap + time_headway × 뒤차 속도`
- 도로 여유
- 가속도, 횡가속도(`|v × yaw_rate|`), 속도, 곡률 한계

조합마다 feasible 여부, 위반한 제약 이름, 첫 위반 시각, 제약별 최소 여유를 낸다. 계획에서의 위반과 실제 실행에서의 위반은 따로 기록한다(`RuntimeSafetyMonitor`, `check_execution`).

### 비용과 선택

- `J = J_V1 + λ × J_V2`. 차량별 비용은 진행 거리와 최종 속도를 보상하고, 가속도 크기와 차선 오차에 벌점을 준다.
- feasible 조합 중 `J`가 가장 작은 것을 고른다.
- 허용오차 안의 동점은 `(V1 id, V2 id)` 사전순으로 푼다.
- 후보 목록의 순서를 바꿔도 결과가 같아야 한다.

### 상태값

| 상태 | 어디서 | 뜻 |
| --- | --- | --- |
| `SELECTED` | one-shot, 재계획 | feasible 조합이 있어 하나를 골랐다 |
| `INFEASIBLE` | one-shot | feasible 조합이 없다. 궤적을 반환하지 않고 입력도 넣지 않는다 |
| `RETAINED` | 재계획 | 새 조합이 전부 infeasible이지만, 이전 계획의 남은 부분을 다시 검사해 통과했다. 원래 만료 시각은 늘리지 않는다 |
| `FAILED` | 재계획 | 이어갈 계획이 없다. 다음 입력을 넣기 전에 실행을 끝낸다. 제동하지 않는다 |
| `COMPLETED` | 재계획 실행 전체 | 끝까지 실행했다 |

수업 자료의 상태 이름(`OK` / `VERIFIED_STOP` / `INFEASIBLE`)과의 대응은 팀이 정하지 않았다. **팀이 정할 때까지 이름을 바꾸지 않는다.**

### 재계획

- 주기 1 s, horizon 15 s.
- 매번 실제로 측정한 s, d, yaw, v, 가속도에서 후보를 다시 만든다. 차로 중심이나 yaw=0으로 투영하지 않는다.
- `ConnectedSpeedProfile`이 측정 상태에 quintic 속도 보정을 이어 붙인다. `ActionProgress`가 이미 시작한 차선변경 일정을 유지한다(매번 처음부터 다시 시작하지 않는다).
- 전환 벌점이나 hysteresis는 없다.

### 추종

- 횡방향: 차량 중심 기준 pure pursuit. lookahead = `clip(4 + 0.6v, 5, 30)` m.
- 종방향: `a = a_ref + speed_kp × (v_ref − v) + position_kp × (s_ref − s)`. `speed_kp` = 1.5, `position_kp` = 0.5.
- `position_kp`는 계획이 위치 타이밍 기준으로 검사되므로 위치 오차를 줄이려고 넣었다. 속도를 0.001 m/s 수준에서 흔든다. "속도가 정확히 유지된다"를 보는 테스트 3개는 `tracking.position_kp=0`으로 돌린다(팀 결정, 2026-11-10).

### 산출물 (출력 폴더)

`metrics.json`, `trajectory.npz`, 결정표(md/csv), `episode.gif`, 그림(초기·최종 장면, tracking, tracking_errors, candidate_comparison, gaps, inputs, `fig_st.png`). 재계획은 추가로 `plans/NNN/`, `replanning_history.json`·`.csv`, replanning 그림.

## 5. 현재 기본값

아래 초기 상태 수치는 랜덤화 전 기준값이다. 출처가 `AI-provisional`인 값은 팀이 정한 것이 아니다. 전체 목록과 정확한 키 이름은 `v3.toml`과 `notes/decisions_log.md`가 기준이다.

| 값 | 현재 | 출처 |
| --- | --- | --- |
| V1 초기 속도 `v1` | 30 m/s | team |
| V2 초기 속도 `v2` | 35 m/s | team |
| V2가 V1 뒤에 있는 거리 `D_2` | 100 m | team |
| 사고 차량까지 `D_acc` | 300 m | team |
| 좌회전 지점까지 `D_turn` | 2000 m | team |
| V2 양보 속도 `v2_slow` | 20 m/s | team |
| 차량 모델 | Kit 가속도·곡률 | team |
| 비용의 구성 요소 | 진행, 최종 속도, 승차감, 차선 | team |
| 비용 가중치, λ | `v3.toml` 참조 | AI-provisional |
| 최소 간격 `min_gap` | 5 m | AI-provisional |
| time headway | 0.8 s | AI-provisional |
| 가속도 한계 | ±3 m/s² | AI-provisional |
| 차선변경 시간 | 4 s | AI-provisional |
| 계획 horizon / 재계획 주기 | 15 s / 1 s | AI-provisional |
| 평가 간격 `eval_dt`, 시뮬 간격 `dt_sim` | 0.01 s | AI-provisional |
| lookahead, `speed_kp`, `position_kp` | 위 §4 | AI-provisional |
| 동점 처리 | ID 사전순 | AI-provisional |
| 초기 조건 랜덤화 | 활성화, seed="random"; 고정 정수 또는 비활성화 가능 | team: 요청 |
| 초기 속도 변동 범위 | 각 1 m/s; 속도 유효 구간 안에서 균등 표본(기본 V2는 34~35 m/s) | AI-provisional |
| 초기 위치·사고 거리 변동 범위 | 각 2 m | AI-provisional |

### 기본값 실행의 참고 수치 (2026-11-10, 기대값이 아님)

- one-shot: (V1 progress, V2 progress)는 간격 위반으로 infeasible, 첫 위반 12.49 s. (V1 yield, V2 progress)는 접촉·간격 위반으로 infeasible, 첫 위반 6.16 s. (V1 progress, V2 yield)가 feasible이고 선택된다.
- `--plan` 15초 실행: 충돌 0, 실행 중 위반 0, V1 최대 경로 오차 0.092 m.
- `--replan` 15초 실행: 충돌 0, 실행 중 위반 0, 결정 15회 중 선택 변경 6회, RETAINED 0회, 계획 CPU 시간 평균 9.8 ms / 최대 11.0 ms, V1 최대 경로 오차 0.060 m.

## 6. 범위

**V1에 포함:** 차량 2대, progress/yield 후보, 특징값 비용, one-shot과 재계획, pure pursuit, 결정표와 그림.

**범위 밖 (팀이 요청하기 전에는 만들지 않는다):**

- V1의 3차선 변경 후보(L3)
- 상수 reward 모드
- "s = D_turn에서 1차선"을 hard constraint로 검사하는 것. 차선 선호는 종단 비용으로만 다룬다
- Stanley 제어기, NMPC
- 스윕 전용 스크립트 (필요하면 `--set`으로 여러 번 실행한다)
- 차량 추가, 통신 지연·손실
- decisions_log를 수업의 다섯 분류로 재정리하는 것

## 7. 열린 문제 (팀 결정 대기)

아래는 **고치지 않는다.** 작업 중 이 부분을 건드려야 하면 먼저 보고한다.

1. **`target_speed = "initial"`의 뜻이 모드마다 다르다.** one-shot은 현재 속도(`planning.py:97`), 재계획은 에피소드 시작 속도(`replanning_reference.py:110`). 나중에 하나로 통일한다.
2. **FAILED 뒤의 행동이 없다.** decisions_log에는 "fallback 없음"이 팀 요청으로 적혀 있지만, Design Doc에는 fallback이 들어가야 한다. 팀이 정한다.
3. **상태 이름 대응.** §4의 다섯 상태와 수업의 `OK` / `VERIFIED_STOP` / `INFEASIBLE`.
4. **재계획에서 선택이 자주 바뀐다.** 기본값에서 15회 중 6회. 원인과 대책(전환 벌점, 약속 구간, 후보 추가)은 팀이 정한다.
5. **`--replan`의 V2 최종 속도 오차가 10.01 m/s로 나온다.** `--plan`에서는 0.0003 m/s. 지표 문제인지 추종 문제인지 조사 중.
6. **`ai_expected` 표시가 붙은 테스트.** 2단계 기준 함수 43개(수집 항목 111개 중 60개). 팀이 확인하면 표시를 뗀다.
7. **합격 기준이 없다.** 최대 경로 오차 한계, 계획 시간 한계, 최소 간격 여유 등.
8. **`docs/design_doc.md`가 없다.**

## 8. 작업 절차

### 시작할 때

1. `git status`, `git log --oneline -10`, `git branch`를 본다.
2. `notes/decisions_log.md`와, 있으면 `docs/design_doc.md`를 읽는다.
3. `.venv/bin/python -m pytest -q`로 기준선을 확인하고 통과 수를 기억한다.

### 멈추고 물어야 할 때

- 테스트 기대값을 새로 정하거나 바꿔야 한다
- 차량의 동작이 바뀐다 (선택 결과, 궤적, 상태 전이, 기본값)
- 기존 테스트가 깨진다
- §6의 범위 밖 항목이 필요해 보인다
- §7의 열린 문제를 건드려야 한다
- 새 의존성이나 시스템 설치가 필요하다
- 파일 삭제, 공개 함수·CLI 옵션·설정 키 이름 변경
- push, `main` 변경, 히스토리 재작성(rebase, reset --hard, force)

물을 때는 선택지를 2–3개로 정리하고, 권장안과 각각의 단점을 한 줄씩 적는다.

### 묻지 않고 진행해도 되는 것

- 그림·로그·지표 추가 (기존 출력의 값이 바뀌지 않을 때)
- 성질을 검사하는 테스트 추가 (수치 기대값이 없는 것, §10)
- `outputs/` 아래 새 폴더로 실행
- 사실과 달라진 README, 이 파일 상태 절의 수정

## 9. Git

- 작업 브랜치에서만 커밋한다. `main`은 PR로만 바뀐다. **push는 하지 않는다.** 끝에 사용자가 실행할 명령만 알려 준다.
- 커밋 하나에는 기능 하나와 그 테스트가 들어간다. 커밋에 들어갈 내용만으로 pytest가 통과해야 한다. 작업 폴더에 남은 미추적 파일에 기대지 않는다.
- 어쩔 수 없이 중간 커밋에서 무언가 깨지면 커밋 메시지에 무엇이 어느 커밋에서 고쳐지는지 적는다.
- 커밋 메시지는 영어, `feat(v3): …`, `test: …`, `docs: …`, `chore: …` 형식.
- 파일 이동·삭제는 `git mv`, `git rm`.
- 새 브랜치 이름은 `<영역>/<주제>` (예: `sim/v1-baseline`).

## 10. 테스트 규칙

테스트를 두 종류로 나눈다.

- **성질 테스트:** 기대값이 정의나 불변식에서 바로 나온다. 예: "후보 순서를 바꿔도 선택이 같다", "모르는 설정 키는 에러", "feasible 조합이 없으면 입력을 넣지 않는다", "A 설정의 오차가 B 설정보다 작다". 에이전트가 자유롭게 추가한다.
- **수치 기대값 테스트:** 특정 숫자와 비교한다. 예: "첫 위반 시각 = 12.49 s", "최대 오차 ≤ 0.1 m". 에이전트가 숫자를 정했다면 `@pytest.mark.ai_expected`를 붙인다.

규칙:

1. 새 수치 기대값이 필요하면 가능한 한 성질 테스트(상대 비교)로 바꿔 쓴다.
2. 팀이 수치를 손으로 확인했다고 말하면 표시를 떼고 테스트 위에 `# team-confirmed YYYY-MM-DD: <근거 한 줄>`을 단다. 에이전트가 스스로 떼지 않는다.
3. 테스트는 임시 출력 폴더를 쓴다. `outputs/`에 쓰지 않는다.
4. 난수를 쓰지 않는다. 같은 설정으로 두 번 실행하면 지표가 같아야 한다.
5. 보고에는 통과 수와 `ai_expected` 수를 함께 적는다.

## 11. 코드 규칙

- **수치는 전부 설정에 이름을 붙여 둔다.** 코드 안에 숫자를 직접 쓰지 않는다. 새 값을 추가할 때는 (1) config dataclass 필드, (2) `v3.toml` 기본값과 `# team` 또는 `# PROVISIONAL` 주석, (3) 검증, (4) decisions_log 행을 함께 넣는다.
- 모르는 설정 키와 잘못된 값은 에러로 거부한다. 오타가 조용히 새 설정이 되면 안 된다.
- **후보 개수를 2×2로 가정하지 않는다.** 차량 ID와 행 순서는 V1, V2.
- **`sim/`(Kit)의 인터페이스를 바꾸지 않는다.** Kit 경로의 `check`와 `simulate`가 계속 동작해야 한다.
- 공개 설정 함수(`configure`, `configure_all`, `configure_pipeline`, `configure_replanning`)와, 선택 표가 없는 예전 장면 파일 지원을 유지한다.
- 단위는 SI. 각도는 rad.
- 그림은 `Agg` 백엔드로 파일에 저장한다.
- 코드·주석·커밋 메시지는 영어, `notes/`와 보고는 한국어. 기존 파일의 언어를 따른다.

### decisions_log 쓰는 법

- 표의 열: `결정 | 위치(파일:줄) | 누가 정함(team / AI-provisional) | 문서 반영 여부`
- 코드가 내리는 결정이 새로 생기면 같은 커밋에서 행을 추가한다. 줄 번호가 바뀌면 고친다.
- `AI-provisional`을 `team`으로 바꾸는 것은 사용자가 그렇게 말했을 때만 한다.

## 12. 보고와 Design Doc 비판

### 보고 형식 (한국어, 짧게)

1. 무엇을 했나 (커밋 해시와 한 줄 설명)
2. pytest 결과 (통과 수, `ai_expected` 수)
3. 지시와 다르게 한 것과 이유
4. 팀이 정해야 할 것
5. 다음 단계

숫자에는 단위와 실행 조건(설정, 커밋)을 붙인다. 확인한 것과 추측한 것을 구분해 쓴다. 실행하지 않은 것을 실행한 것처럼 쓰지 않는다.

### Design Doc 비판을 요청받으면

문장을 고쳐 쓰지 않는다. 다음만 낸다.

- 가장 약한 가정 3개
- 처음 실패할 것 같은 상황 1개
- 문서에 없는데 코드가 내리는 결정 목록 (decisions_log 기준)
- 검사 방법이 없는 약속, 실험이 없는 가설

## 13. 진행 상황 (자주 바뀜)

- **마감:** Design Doc 2026-11-11 23:59 (2쪽). 발표 자료 2026-11-12 02:00 (V1 구현과 결과 6점, 설계 결정 4점).
- **끝난 것** (`sim/v1-baseline`, push 안 함):
  - `51bcdf3`–`1396729`: 환경·설정, 추종, one-shot 계획, 재계획, CLI·그림, 문서를 7개 커밋으로 정리
  - `2644956`: 수치 기대값 테스트에 `ai_expected` 표시
  - `711df85`: 종방향 위치 항 `position_kp`
  - `248ff75`: `fig_st.png`를 `--plan`, `--replan`에 추가
- **진행 중:** 상태값 표, `--replan` 스윕(horizon {10, 15, 20} × time headway {0.8, 1.2}), 약한 가정 3개와 첫 실패 상황, V2 속도 오차 원인 조사
- **공유 준비 변경 (미커밋):** 사용자 요청으로 패키지·import·실행 명령·시각화 표기를 `coop`/`COOP`로 통일, README 설치·권장 데모 순서 정리, 초기 조건 랜덤화·seed 기록 추가. 기존 118개 기대값은 랜덤화 비활성화로 보존했고 새 성질 검사 9개가 추가됐다(`ai_expected` 60개 유지). 기존 결과는 보존하고 생성 캐시·과거 패키지 metadata·빈 디렉터리만 정리했다.
- **push 명령 (사용자가 실행):** `git push -u origin sim/v1-baseline`
