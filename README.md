# 두 차량 협력 주행 데모 (`coop`)

직선 3차로에서 사고 차량을 피하려는 V1과, 옆 차로에서 접근하는 V2의 협력 주행을 실험합니다. 환경 뼈대를 넘어 **두 차량 독립 제어 → 참조 경로·속도 생성과 추종 → 후보 조합 선택 → 반복 재계획**까지 구현한 데모 기준선입니다.

기준 장면은 V1이 2차로에서 30 m/s, V2가 1차로에서 100 m 뒤를 35 m/s로 주행하며, V1의 300 m 앞에는 정지 사고 차량이 있는 상황입니다. 초기 조건에는 아래 설명한 작은 랜덤 변동을 적용합니다. 기본 실행 길이는 15초이며, 2,000 m 뒤 좌회전은 선호 차로를 정하는 표식입니다. 좌회전 동작·목표 지점 도착과 실차 안전성은 검증 범위에 포함하지 않습니다.

## 1. 환경

명령은 Ubuntu 또는 WSL의 Ubuntu 터미널에서 실행합니다.

| 구분 | 내용 |
| --- | --- |
| 실제 확인한 환경 | Ubuntu 26.04.1 LTS / WSL2, Python 3.12.16, uv 0.13.7 |
| 프로젝트 Python 설정 | `.python-version`: 3.12, `pyproject.toml` 허용 범위: 3.11 이상 |
| 의존성 | `pyproject.toml`에 선언, `uv.lock`으로 버전 고정 |

다른 Ubuntu·Python 버전의 실행 여부는 별도로 확인하지 않았습니다. Linux/WSL에서는 CPU용 PyTorch를 설치하므로 CUDA나 GPU가 필요하지 않습니다. 그림과 GIF는 파일로 저장하므로 화면 서버·ffmpeg도 필요하지 않습니다.

## 2. 저장소 받기와 설치

Git·curl·uv가 없다면 먼저 설치합니다. uv 설치 방식은 [공식 안내](https://docs.astral.sh/uv/getting-started/installation/)를 따릅니다.

```bash
sudo apt update
sudo apt install -y git curl
curl -LsSf https://astral.sh/uv/install.sh | sh
export PATH="$HOME/.local/bin:$PATH"
```

저장소를 새로 받을 위치에서 다음을 실행합니다. 이 안내는 `sim/v1-baseline` 브랜치를 공유한 뒤 사용하는 절차입니다.

```bash
git clone https://github.com/jun7431/coop-driving.git term_project
cd term_project
git switch sim/v1-baseline
uv python install 3.12
uv sync --locked --extra dev
uv run --locked coop check
uv run --locked --extra dev python -m pytest -q
```

`uv`가 프로젝트 안에 `.venv`를 만들고 사용하므로 `source .venv/bin/activate`는 필요 없습니다. 처음 설치할 때는 패키지 다운로드를 위한 인터넷 연결이 필요합니다. `check`에서 두 차량의 초기 상태와 `Simulation ready`가 출력되면 환경을 실행할 수 있습니다.

## 3. 처음 실행할 권장 데모

```bash
uv run --locked coop simulate --demo combined --gif --out outputs/demo_combined
```

V1은 30 m/s를 목표로 2→1차로로 부드럽게 변경하고, V2는 20 m/s까지 감속한 뒤 유지합니다. 초기 속도·위치는 실행마다 조금씩 달라집니다. 이 모드는 정해진 참조를 추종하는 데모이며, 후보 조합을 선택하거나 반복 재계획하지 않습니다.

결과는 `outputs/demo_combined/`에 저장됩니다.

- `episode.gif`: 두 차량의 주행 영상.
- `tracking.png`, `tracking_errors.png`: 목표·실제 경로와 속도, 추종 오차.
- `metrics.json`: 사용한 설정·seed·초기 상태, 종료 이유와 지표.
- `trajectory.npz`: 시간별 실제 상태·제어 입력·참조값.

`outputs/`, 가상환경과 캐시는 Git에서 제외됩니다. 출력 폴더를 바꾸면 이전 결과를 보존할 수 있습니다.

## 4. 설정 변경

기본값은 **[`src/coop/configs/v3.toml`](src/coop/configs/v3.toml)**에서 관리합니다. `--set 이름=값`으로 한 실행만 변경하거나, 파일을 복사해 `--config 경로`로 지정할 수 있습니다. 모르는 키·잘못된 값은 오류로 처리합니다.

| 자주 바꾸는 항목 | 키와 단위 |
| --- | --- |
| 초기 속도 | `v1`, `v2` [m/s] |
| 종방향 초기 배치 | `s1`, `D_2`, `D_acc`, `D_turn` [m] |
| 초기 차로 | `lane1`, `lane2`, `accident_lane` [1/2/3], 1차로가 가장 왼쪽 |
| 실행 시간·간격 | `T_demo`, `dt_sim` [s] |
| 추종 목표·움직임 | `tracking.v1_target_speed`, `tracking.v2_target_speed` [m/s], `tracking.lane_change_time` [s], `tracking.decel` [m/s²] |
| 추종 제어 | `tracking.pp_base` [m], `tracking.pp_time` [s], `tracking.speed_kp` [1/s], `tracking.position_kp` [1/s²] |
| 후보·비용·안전 검사 | `[planning]`: 후보 목록, 가중치, `min_gap` [m], `time_headway` [s], `horizon` [s] |
| 반복 재계획 | `replanning.period`, `replanning.horizon` [s] |

기준 위치는 V1=`s1`, V2=`s1-D_2`, 사고 차량=`s1+D_acc`입니다. 초기 속도와 추종 목표 속도는 서로 다른 설정입니다. 예를 들어 `v1=28`만 바꾸면 초기 속도 기준값은 28 m/s가 되고, 추종 목표는 기존 30 m/s입니다. 실제 출발 속도에는 아래 랜덤화 설정을 적용합니다.

```bash
uv run --locked coop simulate --demo combined \
  --set tracking.lane_change_time=5 --set tracking.decel=1.5 \
  --out outputs/demo_changed
```

### 초기 조건 랜덤화

`[randomization]`의 기본값은 `enabled=true`, `seed="random"`입니다. 실행 시작 때 한 번만 추출하며, 같은 실행의 추종·후보 평가·재계획은 같은 초기 조건을 사용합니다.

| 변동 범위 키 | 기본값 |
| --- | --- |
| `v1_speed_range`, `v2_speed_range` | 1 m/s |
| `v1_position_range`, `v2_position_range` | 2 m |
| `accident_distance_range` | 2 m |

각 값은 기준값에 `Uniform(-범위, +범위)`를 더합니다. 속도는 이 구간과 `[0, v_max]`가 겹치는 구간에서 균등하게 추출합니다. 따라서 기본 V1은 29~31 m/s, 상한이 35 m/s인 V2는 34~35 m/s입니다.

V1·V2 위치는 각각 `s1+δ1`, `s1-D_2+δ2`로 독립적으로 바뀝니다. 사고 거리는 `D_acc+δacc`, 사고 위치는 **변경된 V1 위치 + 변경된 사고 거리**로 정하므로 사고 위치를 따로 다시 랜덤화하지 않습니다.

같은 설정과 정수 seed로 초기 조건을 재현할 수 있습니다. `metrics.json`에 실제 seed는 `initialization.seed`, 기준 설정은 `initialization.baseline_config`, 적용된 설정은 `parameters`, 실제 초기 상태는 `initial_state`로 기록합니다. 랜덤화를 끄면 기준값을 그대로 사용합니다.

```bash
# 같은 seed와 설정이면 같은 초기 조건
uv run --locked coop simulate --demo combined --set randomization.seed=42 \
  --out outputs/demo_seed42

# 기준값 그대로 실행
uv run --locked coop simulate --demo combined --set randomization.enabled=false \
  --out outputs/demo_fixed
```

## 5. 추가 실행

아래 명령도 저장소 최상위에서 실행합니다. `--demo`, `--plan`, `--replan`은 함께 사용할 수 없습니다. 계획 모드는 기존 결과와 섞이지 않도록 새/빈 출력 폴더가 필요합니다.

```bash
# V1 차선변경만
uv run --locked coop simulate --demo lane-change --gif --out outputs/lane_change

# V2 감속만: V1을 정지시켜 시험을 분리
uv run --locked coop simulate --demo slowdown --set randomization.enabled=false \
  --set v1=0 --gif --out outputs/slowdown

# 시작할 때 한 번 후보 조합을 평가하고 선택
uv run --locked coop simulate --plan --gif --out outputs/plan

# 실제 상태에서 주기적으로 다시 계획
uv run --locked coop simulate --replan --gif --out outputs/replan

# 수동 입력 시험: V2에 처음 2초 동안 정규화 가속도 -1을 적용
uv run --locked coop simulate --action-v2 -1 0 --action-v2-duration 2 \
  --out outputs/manual_brake
```

모드 옵션 없이 `simulate`만 실행하면 두 차량에 영 입력을 넣습니다. V1이 사고 차량을 향해 직진하다 접촉해 종료되는 **수동 입력 확인용 시험**이므로 첫 데모에는 `--demo combined`를 사용하세요. 수동 입력은 정규화된 가속도·곡률이며, 제동 적용 시간과 전체 실행 시간 `T_demo`는 별개입니다.

계획 모드는 후보별 비용·탈락 이유·선택 결과를 추가 저장합니다. `--plan`에서 가능한 조합이 없으면 `INFEASIBLE`로 실행을 시작하지 않으며, 초기 조건은 `selection.json`의 `initialization`에 기록합니다. 비용·안전 한계의 `PROVISIONAL` 값은 팀 확정 전 임시 설정입니다. 검사는 예측 구간의 표본에 한정됩니다. 사용할 계획이 없을 때의 종료는 차량의 안전 정지를 뜻하지 않습니다.

기존 Kit 데이터를 사용하는 호환 모드만 외부 데이터 폴더가 필요합니다. 위 V3 데모는 저장소만으로 실행할 수 있습니다.

```bash
uv run --locked coop check --scenario kit --data ../Physical_AI_Student_Kit/data
```
