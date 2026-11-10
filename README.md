# 두 차량 시뮬레이션 — 입력 실험·추종·후보 조합 선택

직선 3차로에서 V1과 V2를 각각 가속도·곡률 입력으로 움직입니다. 기본 실행은 영 입력, `--demo`는 고정 참조 추종, `--plan`은 한 번의 후보 선택, `--replan`은 실제 상태에서 주기적으로 후보를 재생성·평가·선택해 추종합니다. 연속 궤적 최적화·네트워크 협상은 이후 범위입니다.

| 대상 | 기본 초기 배치 |
|---|---|
| 도로 | 3차로, 중심 d = +3.5 / 0 / −3.5 m |
| V1 | 2차로, s = 0 m, 30 m/s |
| V2 | 1차로, s = −100 m, 35 m/s |
| 사고 차량 | 2차로, s = 300 m, 정지 |
| 좌회전 지점 | s = 2000 m의 정적 표식. `--plan`에서 종단 선호 차로 비용을 사용하나 좌회전 동작·도착 판정은 없음 |

V1·V2 모두 기존 Kit의 차량 중심 기준 운동식을 사용합니다. V2의 로그 재생은 제거했습니다. 기본 영 입력 실행에서는 V1이 사고 차량에 충돌합니다.

## 한 번의 후보 공유·평가·선택

```bash
uv run coopmerge simulate --plan --gif --out outputs/plan_default
uv run coopmerge simulate --plan --set D_2=40 --set v2=25 --gif --out outputs/plan_d40_v25
# 후보별 설정: 0부터 시작하는 배열 인덱스. 새 후보는 config 배열에 추가합니다.
uv run coopmerge simulate --plan --set planning.v1_candidates.1.lane_change_start=6 \
  --set planning.v2_slow=18 --out outputs/plan_changed
```

`--plan`은 수동 입력·`--demo`와 함께 쓸 수 없습니다. 이전 실행과 섞이지 않도록 새 파일이 없는 출력 디렉터리를 사용합니다. `planning.horizon >= T_demo`여야 하며 선택 이후 실행 중 재계획하지 않습니다. 전부 infeasible이면 `INFEASIBLE`을 저장하고 평가 파일만 생성합니다. 차량 모델의 `step()`이나 추종 제어기는 실행하지 않고 fallback도 없습니다.

기본 후보는 V1 진행 우선(초기 속도 유지, 즉시 차선변경), V1 양보(20 m/s로 감속, 4초에 변경 시작), V2 진행 우선(초기 속도 유지), V2 양보(`planning.v2_slow=20`까지 감속)입니다. 후보 수는 `planning.v1_candidates/v2_candidates` 배열 길이로 결정합니다. `target_speed`는 숫자·`initial`·`slow`, `target_lane`은 차로 번호·`initial`·`preferred`를 받습니다. 후보별 `decel`, `lane_change_start`, `lane_change_time`도 설정합니다. **목표·한계·가중치는 팀 확정 전 데모용 값입니다.**

기존 코사인 가속도 램프와 quintic 참조를 재사용합니다. 지연 후보는 시작 전 직선 경로를 추종해 Pure pursuit가 미리 차선을 바꾸지 않게 합니다. 초기 yaw=0만 지원하며, 정지 상태에서 불가능한 차선변경 등 생성할 수 없는 참조는 이유를 기록하고 탈락시킵니다. `slow` 목표가 초기 속도보다 높아 감속할 수 없는 후보도 탈락시킵니다. 숫자로 직접 지정한 목표는 일반 속도 프로파일입니다. 다른 참조로 자동 대체하지 않습니다.

계획 검사는 공통 `[0, planning.horizon]` 시간축의 두 끝을 포함합니다. 기본 `horizon=15 s`, `eval_dt=0.01 s`입니다.

- 회전된 직사각형 차체의 SAT로 세 쌍의 접촉을 검사합니다. 접촉도 충돌입니다. SAT 여유는 분리축의 최대 signed gap이며 유클리드 거리와 다릅니다.
- 차체의 횡방향 투영이 닿는 모든 차로를 점유합니다. 변경 중 두 차로를 점유할 수 있습니다. 두 차체가 하나라도 같은 차로를 점유할 때 `abs(Δs)−두 차체 종방향 반폭 합 >= g0+h·v_뒤차`를 요구합니다. 매 시각 s 순서로 뒤차를 다시 정하며 같은 s이면 두 속도의 최댓값을 사용합니다. 차량 간 및 사고 차량 쌍에 동일하게 적용합니다.
- 기본 `g0=5 m`, `h=0.8 s`, 도로 안쪽 여유 `0.1 m`, `|a|<=3 m/s²`, `|v·yaw_rate|<=3 m/s²`입니다. 차체 전체가 도로 사각형 안에 있어야 하며 모델의 속도·가속도·곡률 한계도 검사합니다. 가속도 한계는 설정값과 모델 한계의 작은 값입니다.
- 제약별 최소 여유·단위·첫 위반 시각을 따로 기록합니다. 비활성 간격 제약의 최소 여유는 null입니다. **샘플 사이, 평가 구간 밖, 실제 추종 안전을 보장하지 않습니다.** 실제 실행도 매 `dt_sim` 상태에서 별도 검사합니다. 안전 간격 위반은 진단이며 기존 접촉·도로이탈 종료 규칙을 유지합니다. 계획 도로 검사는 raster 허용치 대신 해석적인 차체 경계 검사를 사용합니다.

비용은 안전 검사를 통과한 조합끼리만 비교합니다.

```text
J_i = -wp_i*(s_i(H)-s_i(0)) - wv_i*v_i(H)
      + wa_i*integral_0^H(a_i(t)^2 dt) + wl_i*(d_i(H)-d_preferred_i)^2
J = J_V1 + lambda_v2*J_V2
```

feature 단위는 순서대로 m, m/s, m²/s³, m²입니다. 각각의 가중치 단위는 cost/m, cost·s/m, cost·s³/m², cost/m²이며 결합 λ는 무차원입니다. 양쪽 임시 가중치는 `wp=0.02, wv=1, wa=0.1, wl=2.5`, `lambda_v2=1`입니다. 진행거리·최종속도는 클수록 유리하고 가속도 불편함·종단 차로 이탈은 불리합니다. 선호 차로는 양쪽 1차로이며 좌회전까지의 거리에 따라 가중치를 바꾸지는 않습니다. 최소 결합 비용 + `tie_tolerance=1e-9` 이내는 동점으로 두고 `(V1 ID,V2 ID)` 사전순으로 선택합니다. 후보 나열 순서는 선택에 영향을 주지 않습니다.

통신은 t=0에 지연 0인 `CandidateMessage` 함수 인자로 후보·샘플·feature·개별 비용을 전달합니다. `selection.json`에 메시지와 모든 조합을 저장하고, `decision_table.csv/md`에도 표를 저장·콘솔 출력합니다. `candidates.npz`는 공통 time, 후보 참조 상태·가속도와 조합별 간격 배열입니다. `candidate_comparison.png`는 모든 후보를 비교합니다. 선택된 경우 기존 `tracking.png`, `tracking_errors.png`, `initial_scene.png`, `final_scene.png`, 선택적 `episode.gif`(`--gif`) 외에 `gaps.png`와 `fig_st.png`를 저장합니다. `fig_st.png`는 차로별 s–t 선도로, 실제 차체 구간(실선), 활성 참조 중심(점선), 요구 간격 띠(앞차 후미 − (min_gap + time_headway·뒤차 속도) ~ 앞차 후미)와 띠 안에 들어간 뒤차 앞범퍼(x)를 표시합니다. 띠의 활성·위반 판정은 `feasibility.pair_gap`과 같습니다. 실제 진단은 `metrics.json:metrics.runtime_checks`, 실제 간격·필요 간격·점유 활성 여부는 `trajectory.npz:runtime_pair_*`에 기록하며 쌍 순서는 V1:V2, V1:accident, V2:accident입니다.

## 반복 재계획 (15초 데모)

```bash
uv run coopmerge simulate --replan --gif --out outputs/replan_default
uv run coopmerge simulate --replan --set D_2=40 --set v2=25 --gif --out outputs/replan_changed
uv run coopmerge simulate --replan --set replanning.period=0.5 \
  --set replanning.horizon=15 --out outputs/replan_half_second
```

기존 `--plan`, `--demo`는 유지합니다. 세 모드는 서로 배타적이며 `--replan`도 새/빈 출력 폴더를 사용합니다. `[replanning]`의 **임시** 설정은 `period=1 s, horizon=15 s, connection_time=1 s, lane_tolerance=0.05 m, yaw_tolerance=0.01 rad`입니다. 주기·예측 길이는 `dt_sim`의 정수배이며 예측 길이는 주기 이상이어야 합니다. 15초 실행에서는 t=0,1,…,14초에 선택하고, 추가 입력이 없는 15초에는 선택하지 않습니다. 2000 m 도착은 검증하지 않았습니다.

후보는 실제 s,d,yaw,v에서 시작합니다. 현재 yaw에 맞춘 횡속도 `v*sin(yaw)`와 직전 실제 가속도·곡률로 계산한 횡가속도를 quintic 연결의 시작 조건으로 사용하고, 전체 중심 속도를 맞춰 종방향 위치를 적분합니다. 비영 yaw의 진행 중 차선변경을 지원하며 역방향을 바라보는 자세는 지원하지 않습니다. 차선 중심·속도를 상태에 강제 대입하지 않습니다. 물리 한계를 만족하지 못하는 연결은 기존 제약 검사에서 탈락합니다.

`target_speed="initial"`은 **에피소드 초기 config 속도를 목표로 한다**는 뜻입니다. 현재 속도로부터 연결하며 상태를 초기 속도로 바꾸지 않습니다. 같은 목표를 유지하면 이전 감속 프로파일의 시계를 이어 쓰고, 실제 속도·가속도와의 차이는 1초 quintic 보정으로 연결합니다. 목표가 바뀌면 현재 속도에서 새 프로파일을 만듭니다. 작은 속도 추종 오차의 보정은 허용합니다.

진행·대기 중인 차선변경은 선택된 목표 차로와 **전역 시작·종료 예정 시각**을 보존합니다. ID가 바뀌어도 같은 목표 차로의 일정은 재시작하지 않습니다. 예정 종료 후 남은 오차는 1초 연결로 복구합니다. 다른 목표 차로는 기존 동작 종료 시각이 지났고 실제 횡오차·yaw가 위 허용치 안에 들어온 뒤 선택할 수 있습니다. 제어기는 `현재 전역 시각−계획 생성 전역 시각`으로 속도·경로 참조를 함께 갱신합니다.

새 후보가 모두 infeasible이면 이전 선택의 목표·행동 시계·속도 프로파일을 보존해 실제 상태에 재연결하고 **원래 유효 종료 시각까지만** 검사합니다. 통과하면 RETAINED, 실패하거나 잔여 구간이 없으면 FAILED로 다음 입력 전에 논리적으로 실행을 종료합니다. 유효 구간 연장이나 임의 정지·최대 제동 입력은 없습니다. 이 종료는 안전 정지나 검증된 fallback이 아닙니다. 실제 안전 진단과 기존 접촉·도로이탈 종료 판정은 유지합니다.

`replanning_history.json/csv`는 매 시각의 실제 상태, 후보별 비용·제약·선택 이유, 선택 변경·유지·실패, CPU 계산 시간을 저장합니다. `first_violation_time`은 계획 상대 시각, `first_violation_global_time`은 전역 시각입니다. `plans/000`, `001`, …에 각 결정표·후보 NPZ를 저장하고 유지 검사는 `previous_remaining/`에 별도로 저장합니다. 계산 시간은 후보 생성·평가·유지 검사까지이며 파일·그림 저장은 제외합니다. 계산 중 시뮬레이션 시계는 멈추며 실시간 deadline은 보장하지 않습니다.

NPZ에는 시각별 활성 참조·추종 오차·안전 간격·입력, `active_plan_index`, `plan_selection_ids`, 각 계획의 경로를 저장합니다. 상태 시각의 참조는 다음 입력에 쓸 계획이며 마지막 상태만 마지막 계획을 표시합니다. GIF 점선도 활성 계획으로 갱신합니다. `replanning.png`는 선택·계산 시간, `inputs.png`는 입력, `gaps.png`는 실제 간격, `tracking.png`는 목표·실제 경로와 속도입니다. `fig_st.png`는 `--plan`과 같은 차로별 s–t 선도에 결정 시각(세로선)과 선택 변경(진한 세로선과 선택 조합 라벨)을 더합니다. 애니메이션은 두 모드 모두 `--gif`로 `episode.gif`를 저장합니다(ffmpeg가 없는 환경 기준, mp4는 만들지 않음).

기존 최소 비용·동점 규칙을 사용하며 switch penalty나 hysteresis는 추가하지 않았습니다. 기본 장면의 진행·양보 재선택을 그대로 기록합니다. 입력 변화량은 측정하되 jerk 한계나 허용 jump 판정값은 새로 정하지 않았습니다. 임시 결정과 안정화·fallback 논의는 `notes/decisions_log.md`에 있습니다.

## 자동 추종 데모

```bash
cd ~/AutonomousDriving/term_project

# V1 차선변경만: V1 30 m/s로 2→1차로, V2는 초기 35 m/s 유지
uv run coopmerge simulate --demo lane-change --gif --out outputs/demo_lane_change

# V2 감속만: 시험 분리를 위해 V1의 초기 속도를 명시적으로 0으로 설정
uv run coopmerge simulate --demo slowdown --set v1=0 --gif --out outputs/demo_slowdown

# 함께 실행: V1 차선변경 + V2 35→20 m/s 감속·유지
uv run coopmerge simulate --demo combined --gif --out outputs/demo_combined

# 설정 변경 예시
uv run coopmerge simulate --demo combined --set tracking.lane_change_time=5 \
  --set tracking.decel=1.5 --set tracking.pp_time=0.5 --out outputs/demo_changed
```

각 시험은 기본 15초이며 기존 접촉·도로이탈 종료 판정을 그대로 사용합니다. `slowdown` 모드가 V1을 자동으로 정지시키지는 않습니다. 위 명령의 `--set v1=0`을 실제 초기 상태와 결과 설정에 기록합니다. `lane-change`에서는 V2 목표를 초기 속도로, `slowdown`에서는 V1 목표를 초기 속도·차로로 둡니다. `--action-v1/v2`를 함께 주면 해당 수동 입력이 추종 입력보다 우선합니다.

기본 config의 `[tracking]`에서 설정합니다. 속도·목표 차로는 요청값이고 아래 제어·프로파일 값은 **PROVISIONAL**입니다.

| 키 | 기본값 | 의미 |
|---|---|---|
| `v1_target_speed`, `v2_target_speed`, `target_lane` | 30, 20 m/s, 1 | 활성 동작의 목표 |
| `lane_change_time` | 4 s | 참조 차선변경 시간 |
| `decel`, `speed_ramp_time` | 2 m/s², 1 s | 참조 가속도 크기와 양 끝 코사인 램프 시간 |
| `pp_base`, `pp_time` | 4 m, 0.6 s | lookahead = base + time·현재 속도 |
| `pp_min`, `pp_max` | 5, 30 m | lookahead 범위 |
| `speed_kp` | 1.5 /s | 속도 오차 피드백 게인 |
| `position_kp` | 0.5 /s² | 시간 기준 위치 오차 게인 k_s (PROVISIONAL) |

V1 횡방향 참조는 quintic 곡선으로 양 끝 횡속도·횡가속도가 0입니다. 모델의 `v`가 차량 중심의 전체 속도이므로 `ds/dt = sqrt(v_ref² − (dd/dt)²)`를 적분합니다. V1이 30 m/s를 유지할 때 참조 차선변경은 4초입니다. Pure pursuit의 미리보기 때문에 실제 경로·도착 시각에는 추종 오차가 있습니다.

V2 속도 프로파일은 가속도를 0→−2→0 m/s²로 부드럽게 바꿉니다. 기본값에서는 감속 참조가 8.5초에 20 m/s에 도달한 뒤 유지됩니다. 감속량이 작으면 램프를 줄입니다. `decel`은 참조 프로파일의 크기이며 실제 제어 입력 한계는 기존 `accel_scale`입니다.

Pure pursuit는 **모델의 차량 중심 위치와 방향**에서 목표점을 구하고 `곡률 = 2·목표점의 차량 좌표계 횡거리 / 실제 목표점 거리²`를 직접 출력합니다. rear-axle 위치나 축거·조향각으로 바꾸지 않습니다. 종방향은 `a = a_ref + speed_kp·(v_ref−v) + position_kp·(s_ref−s)`입니다. `s_ref`는 같은 시각의 참조 종방향 위치이고, `--replan`에서는 결정마다 참조가 실제 s에서 다시 시작합니다. `trajectory.npz:s_error`(실제 s − 참조 s)와 `metrics.tracking.*.max_s_tracking_error_m`에 기록합니다. 물리 단위 입력을 `[accel_scale, curv_scale]`로 나누고 [-1,1]로 제한해 매 스텝 기존 모델에 전달합니다.

출력에는 기존 상태·입력·사건 기록과 다음이 추가됩니다.

- `tracking.png`: 두 차량의 목표/실제 경로와 목표/실제 속도 비교.
- `tracking_errors.png`: 경로·속도 오차, 참조/실제 가속도.
- `episode.gif` (`--gif`): 참조 경로 점선, 실제 궤적 실선, 현재/참조 속도.
- `trajectory.npz`: `reference_states`, `reference_acceleration`, `path_V1/V2`, `path_error`, `speed_error`.
- `metrics.json`: 해석된 전체 추종 설정과 차량별 최대 경로 오차, 최대 속도 추종 오차, 최종 목표 속도 오차, 최종 차로 중심 오차.

경로 오차는 **실제 차량 중심에서 참조 polyline까지의 최소 유클리드 거리**입니다. 속도 추종 오차는 같은 시각의 참조와 비교하고, 최종 속도 오차는 최종 목표(예: 20 m/s)와 비교합니다. 조기 종료 때 둘을 구분합니다. `reference_complete`는 기록 시간이 참조 동작 길이를 덮는다는 뜻이며 안전성이나 실제 추종 성공 판정이 아닙니다.

이 데모는 처음 정한 참조를 따라가며 장애물이나 상대 차량에 반응해 경로를 바꾸지 않습니다. 초기 거리·속도를 바꾸거나 실행을 늘리면 충돌할 수 있으며, 기존 판정에 따라 종료합니다.

## 환경과 실행

현재 프로젝트는 Python 3.12를 사용합니다. `uv run`을 쓰면 별도 가상환경 활성화는 필요 없습니다. TOML은 표준 라이브러리로 읽으며 추가 패키지는 필요하지 않습니다.

```bash
cd ~/AutonomousDriving/term_project
uv run coopmerge check --scenario v3
uv run coopmerge simulate --scenario v3 --gif --out outputs/dual_zero

# V2에 처음 2초만 제동한 뒤 영 입력. 전체 실행 한도는 15초
uv run coopmerge simulate --scenario v3 --set T_demo=15 \
  --action-v2 -1 0 --action-v2-duration 2 --gif --out outputs/dual_brake_v2

# V1에 처음 2초만 제동한 뒤 계속 주행
uv run coopmerge simulate --scenario v3 --set T_demo=15 \
  --action-v1 -1 0 --action-v1-duration 2 --out outputs/dual_brake_v1

# 두 차량 정지
uv run coopmerge simulate --scenario v3 --set v1=0 --set v2=0 \
  --set T_demo=1 --out outputs/dual_stopped

uv run --extra dev python -m pytest -q
```

`--action-v1 ACCEL CURVATURE`, `--action-v2 ACCEL CURVATURE`는 해당 차량에 적용할 **정규화 입력**입니다. 값은 [-1, 1]로 클립됩니다. `--action-v1-duration` / `--action-v2-duration`을 생략하면 끝까지 적용하고, 지정하면 t=0부터 지정한 시간까지만 적용한 뒤 해당 차량의 입력을 0으로 둡니다. duration은 0 이상인 `dt_sim`의 정수배여야 합니다. 옵션을 생략한 차량은 `controller.compute_actions(state)`의 입력을 사용합니다. 이 함수는 현재 두 차량 모두 0을 반환합니다.

위 V2 제동 명령은 0≤t<2초 동안 −6 m/s²로 35→23 m/s까지 감속하고, 2초부터 영 입력으로 23 m/s를 유지합니다. `T_demo`는 전체 실행 한도이며 제동 시간과 별개입니다. 현재 V1은 회피 제어가 없어 30 m/s로 계속 진행하고 약 9.85초에 사고 차량과 접촉해 종료됩니다. 20 m/s 목표 속도를 유지하는 제어는 없습니다.

## 단일 config

기본값의 유일한 원본은 **`src/coopmerge/configs/v3.toml`**입니다. 패키지에 포함되므로 다른 작업 디렉터리에서도 기본 설정을 읽습니다.

```bash
uv run coopmerge simulate --config src/coopmerge/configs/v3.toml \
  --set s1=10 --set D_2=80 --set lane1=3 --set lane2=1 \
  --set D_acc=400 --set accident_lane=2 --set D_turn=2500 \
  --set v1=0 --set v2=20 --out outputs/dual_configured
```

다른 실험 설정은 이 파일을 복사해 `--config 경로`로 지정합니다. 파일에는 기존 장면 키가 모두 있어야 하며 `--set`이 파일 값을 덮어씁니다. `[tracking]`, `[planning]`, `[replanning]` 절은 생략·부분 지정이 가능하고 생략한 값은 같은 기본 TOML에서 읽습니다. 후보 배열을 명시하면 해당 배열 전체를 대체합니다. 따라서 이전 장면 파일도 사용할 수 있습니다. `--set tracking.speed_kp=2`처럼 추종 설정을 바꿉니다. 모르는 키·잘못된 타입·음수 속도는 오류입니다.

- 모든 위치는 차량 중심 기준입니다. V1의 위치는 `s1`, V2는 `s1-D_2`, 사고 차량은 `s1+D_acc`, 좌회전 지점은 `s1+D_turn`입니다. `D_2`를 음수로 지정하면 V2가 앞에 놓입니다.
- `lane1`, `lane2`, `accident_lane`은 1/2/3입니다. 횡위치는 차로 중심에 배치하며 초기 방향은 `yaw1`, `yaw2`, `accident_yaw` [rad]로 지정합니다.
- `v1=0`, `v2=0`을 허용합니다. 초기 속도가 `v_max`를 넘으면 오류이며, 상한도 바꾸려면 명시적으로 설정해야 합니다.
- `dt_sim`, `T_demo`, 차로·차량 크기, 입력 스케일, 속도 상한, 지도 해상도와 종료 옵션도 같은 파일에 있습니다. `T_demo`는 실행 시간이며 계획 길이가 아닙니다.
- 후보·비용·검사 설정은 `[planning]`, 재계획 설정은 `[replanning]`에 있습니다.

## 현재 상태와 제어 입력 인터페이스

```python
from coopmerge.v3_scene import configure
from coopmerge.v3_env import V3Env

env = V3Env(configure())
state = env.get_state()               # 불변 WorldState; 차량·사고 차량·도로·현재 시각
result = env.step([[0, 0], [-1, 0]])  # 행 V1/V2, 열 가속도/곡률
state = result.state                 # 입력 적용 후 실제 상태
```

`WorldState.vehicles`에는 V1/V2의 `s, d, yaw, v, length, width`가 들어갑니다. `accident`는 정지 차량, `road`는 차로 중심·폭·범위·좌회전 지점입니다. 미래 로그·참조 궤적은 없으며 거리 제한 없이 현재 상태를 제공합니다. 객체는 불변이고 `to_dict()`는 독립된 복사본을 반환합니다. 점유 차로는 계획·실행 진단 모듈에서 차체 크기와 방향을 바탕으로 계산합니다.

`controller.py`의 `compute_actions(state)`는 영 입력 실행의 v3 진입점입니다. `--demo`에서는 `tracking.py`의 `TrackingController`가 같은 불변 현재 상태를 받아 (2, 2) 입력을 갱신합니다. 직접 `step()`에 입력하거나 이 함수를 교체할 수 있습니다. 운동식은 다음과 같습니다.

```text
a = clip(u_accel, -1, 1) * accel_scale
k = clip(u_curvature, -1, 1) * curv_scale
v_next = clip(v + a*dt, 0, v_max)
distance = (v + v_next)*dt/2
s_next = s + distance*cos(yaw + k*distance/2)
d_next = d + distance*sin(yaw + k*distance/2)
yaw_next = yaw + k*distance
```

이는 축거·조향각 입력 모델이 아닙니다. Kit 원본 운동식과의 비교 테스트가 있습니다. 두 차량 상태는 같은 시각의 입력으로 함께 갱신됩니다.

## 출력과 진단

출력 디렉터리에 `metrics.json`, `trajectory.npz`, `initial_scene.png`, `final_scene.png`를 저장하며 `--gif` 지정 시 `episode.gif`도 저장합니다. 영상의 위치와 속도는 두 차량의 실제 실행 상태입니다. 차량 아이콘은 실제 크기·방향을 나타내지 않습니다.

영상 오른쪽 카드는 현재 속도와 직전 입력 구간의 실제 가속도(Δv/dt)이며, 첫 프레임에는 아직 가속도가 없어 초기 상태로 표시합니다. Reference now는 같은 시각의 참조값이고, 참조가 없으면 Initial speed로 초기값을 표시합니다. 아래 뷰는 V1을 따라 움직입니다. GIF는 마지막 상태를 1초 유지한 후 반복합니다.

`metrics.json`은 적용된 전체 설정, 초기·최종 현재 상태, 입력 덮어쓰기, 접촉 쌍, 도로이탈 차량, 최초 발생 시각, 종료 이유와 배열 형식을 기록합니다. **v3에는 Kit score·return·progress_ratio나 새로운 평가 점수가 없습니다.**

`trajectory.npz`의 N은 실제 실행한 입력 개수입니다.

| 키 | 형태·의미 |
|---|---|
| `vehicles` | (N+1, 2, 4), V1/V2의 실제 [s, d, yaw, v] |
| `time` / `input_time` | 상태 시각 N+1개 / 입력 적용 시작 시각 N개 |
| `requested_actions` | (N, 2, 2), 클립 전 정규화 입력 |
| `actions` | (N, 2, 2), [-1, 1]로 클립한 정규화 입력 |
| `inputs` | (N, 2, 2), 스케일 적용 후 가속도 명령 [m/s²]·곡률 [1/m] |
| `effective_acceleration` | (N, 2), 속도 상하한 적용 후 실제 Δv/dt |
| `states` | 이전 형식 유지: V1의 [s, d, yaw, v] |
| `V2` / `accident` | 이전 열 형식 유지: [s, d, yaw, vx, vy]. V2는 실제 실행값 |
| `vehicle_ids` | 차량 축 순서: V1, V2 |

`inputs[k]`는 `vehicles[k]`에서 `vehicles[k+1]`로 진행할 때 적용됩니다. 정지 후 제동 명령을 계속 주면 가속도 **명령**은 음수지만 `effective_acceleration`은 0입니다.

임시 실행 규칙으로 세 접촉 쌍(V1–V2, V1–사고, V2–사고)을 검사하고, 두 차량의 도로이탈을 확인합니다. 기본값은 어느 차량이든 접촉·도로이탈 시 종료입니다. 초기 접촉도 기록하며 이 경우 입력 기록은 0개입니다. 검사 간격은 `dt_sim`이고 연속 시간 충돌 검사는 아닙니다. `--plan`의 추가 안전 진단은 위에서 별도로 설명했습니다. 임시 결정은 `notes/decisions_log.md`에 기록했습니다.

## 기존 Kit 호환

```bash
uv run coopmerge check --scenario kit --data ../Physical_AI_Student_Kit/data
uv run coopmerge simulate --scenario kit --data ../Physical_AI_Student_Kit/data \
  --token synth_s15500512_00003 --gif --out outputs/kit_example
```

Kit 모드는 기존 `controller.compute_action(obs, env)`, 271차원 관측, 로그 기반 다른 차량, 기존 결과 형식과 Kit 지표를 유지합니다. v3의 `--config`, `--set`, `--action-v1/v2`, `--demo`, `--plan`, `--replan`은 Kit 모드에서 오류로 처리합니다. `src/coopmerge/sim/`의 기존 코드는 수정하지 않았습니다.
