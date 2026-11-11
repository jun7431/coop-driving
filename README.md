# coop — 두 차량 협력 주행 데모

직선 3차로에서 정지 사고 차량을 피하려는 V1과 옆 차로에서 접근하는 V2가 후보 궤적과 비용을 교환해 함께 경로를 고르는 데모입니다.

- 기준 장면: V1은 2차로를 30 m/s로 주행하고, V2는 1차로에서 100 m 뒤를 35 m/s로 주행합니다. 사고 차량은 V1 앞 300 m, 2차로에 있습니다.
- 설계 기준은 `docs/`, 작업 규칙은 `AGENTS.md`에 있습니다.
- 좌회전 동작, 목표 지점 도착, 실차 안전성은 검증하지 않았습니다.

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
uv run --locked coop simulate --demo combined --gif --out outputs/demo_combined
```

| 옵션 | 동작 |
| --- | --- |
| `--demo combined` | 정해진 참조를 추종합니다. V1은 2→1차로로 변경하고 V2는 20 m/s로 감속합니다. **첫 실행에 권장합니다.** |
| `--demo lane-change` | V1 차선 변경만 실행합니다. |
| `--demo slowdown` | V2 감속만 실행합니다. |
| `--plan` | t=0에 후보 조합을 한 번 평가해 선택합니다. |
| `--replan` | 실제 상태에서 주기적으로 다시 계획합니다. |
| (모드 옵션 없음) | 영 입력으로 실행합니다. `--action-v1`, `--action-v2`로 수동 입력을 줄 수 있습니다. |

- `--demo`, `--plan`, `--replan`은 함께 쓸 수 없습니다.
- `--plan`과 `--replan`은 새 폴더나 빈 `--out` 폴더가 필요합니다. `--plan`에서 가능한 조합이 없으면 `INFEASIBLE`로 끝납니다.

결과는 `--out` 폴더에 저장됩니다(`outputs/`는 Git에서 제외).

| 파일 | 내용 |
| --- | --- |
| `episode.gif` | 주행 영상 (`--gif` 사용 시) |
| `tracking.png`, `tracking_errors.png` | 목표 및 실제 경로·속도, 추종 오차 |
| `metrics.json` | 설정, seed, 초기 상태, 종료 이유, 지표 |
| `trajectory.npz` | 시간별 상태, 입력, 참조값 |
| `selection.json` | 계획 모드 전용. 후보별 비용, 탈락 이유, 선택 결과 |

## 설정

기본값은 [`src/coop/configs/v3.toml`](src/coop/configs/v3.toml)에 있습니다. 한 번만 바꾸려면 `--set 키=값`을 쓰고, 설정 파일을 바꾸려면 `--config 경로`를 씁니다. 모르는 키나 잘못된 값은 오류가 납니다.

| 항목 | 키 |
| --- | --- |
| 초기 속도 [m/s] | `v1`, `v2` (추종 목표 속도 `tracking.v1_target_speed`, `tracking.v2_target_speed`와는 별개) |
| 초기 위치 [m] | `s1`, `D_2`, `D_acc` (V2 = `s1-D_2`, 사고 차량 = `s1+D_acc`) |
| 초기 차로 | `lane1`, `lane2`, `accident_lane` (1차로가 가장 왼쪽) |
| 실행 시간 [s] | `T_demo`, `dt_sim` |
| 추종 | `[tracking]`: `lane_change_time`, `decel`, 제어 게인 |
| 계획 | `[planning]`: 가중치, `min_gap`, `time_headway`, `horizon` |
| 재계획 | `[replanning]`: `period`, `horizon` |

초기 속도, 위치, 사고 거리에는 실행마다 작은 균등 변동이 들어갑니다(기본 ±1 m/s, ±2 m). 실제 seed와 초기 상태는 `metrics.json`에 기록됩니다.

```bash
--set randomization.seed=42          # 같은 초기 조건 재현
--set randomization.enabled=false    # 변동 없이 기준값 그대로
```

설정 파일에서 `PROVISIONAL`로 표시된 값은 팀이 아직 확정하지 않은 임시값입니다.

## 저장소 구조

| 경로 | 내용 |
| --- | --- |
| `docs/` | 설계 문서 (구현 기준) |
| `src/coop/` | 구현 |
| `tests/` | 테스트 |
| `notes/decisions_log.md` | 코드에서 내린 결정 기록 |
| `outputs/` | 실행 결과 |

Kit 호환 모드만 외부 데이터가 필요합니다: `uv run --locked coop check --scenario kit --data <Kit data 폴더>`
