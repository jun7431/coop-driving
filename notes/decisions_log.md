# 두 차량 시뮬레이션과 추종 데모의 결정 기록

범위: 두 차량 모델·config·현재 상태 조회·실행 기록, 고정 참조 추종, 한 번의 후보 선택, 실제 상태 기반 반복 재계획. Design Doc과 def.md는 작성·수정하지 않았습니다.

## 공유 준비와 초기 조건 랜덤화 (2026-11-10)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 패키지·import·실행 명령·시각화 표기를 `coop`/`COOP`로 통일. 기존 코드·실험 결과는 보존하고 생성 캐시·옛 패키지 metadata·빈 디렉터리만 정리 | `src/coop/`, `pyproject.toml`, `uv.lock`, `README.md` | team: 공유 준비·명칭 변경 요청 | README |
| 기준 config를 보존하고 환경 생성 때 한 번만 초기 조건 샘플링. 실행마다 새 seed, 정수 seed로 재현, 비활성화하면 기존 기준값 그대로 사용 | `v3_scene.py:RandomizationConfig/sample_scene`, `v3_env.py:V3Env.__init__` | team | README |
| 속도 범위 각 1 m/s, 위치·사고 거리 범위 각 2 m. 각 기준값에 독립 Uniform offset을 더함. 속도 offset 구간은 [0,v_max]를 벗어나지 않게 제한하므로 기본 V2는 34~35 m/s. 값 clipping·재샘플링은 하지 않음 | `configs/v3.toml:[randomization]`, `v3_scene.py:sample_scene` | team: 작은 Uniform 변동·유효 초기 조건; AI-provisional: 제안 범위·경계 구간 처리 | README |
| V1 s'=기준 s1+δ1, V2 s'=기준 s1−기준 D_2+δ2, 실행 D_2'=V1 s'−V2 s'. 사고 거리'=기준 D_acc+δacc, 사고 위치=V1 s'+사고 거리'. 사고 절대 위치에 잡음을 다시 더하지 않음. 좌회전은 기존 V1 상대 거리 D_turn 유지 | `v3_scene.py:sample_scene/SceneConfig` | team: 독립 위치·사고 거리 변동; AI-provisional: 기존 거리 이름 유지 | README |
| 추종·후보·재계획에 env.scene의 실제 초기 조건 공유. 실제 seed와 기준 설정은 metrics.json의 initialization, 유효 설정은 parameters, 실제 상태는 initial_state에 기록. one-shot 전부 infeasible이면 selection.json.initialization에 동일 정보 기록 | `cli.py:main/_simulate_v3`, `planning.py:save_plan` | team: 단일 샘플·실제 조건 기록 | README |
| 기존 수치 회귀검사는 randomization.enabled=false를 명시. 기존 기대값·ai_expected 표시를 유지하며 새 검사는 고정 seed와 성질 비교를 사용 | `tests/test_*.py`, `tests/test_randomization.py` | team: 기준값 회귀·seed 검증 요청 | README |

이전 초기 장면 데모의 V2 등속 로그 재생, 초기 속도에 따른 자동 상한 변경, v3 Kit 점수 기록은 이번 단계에서 교체했습니다. 기존 v3 프롬프트의 고정 3×2·one-shot 협상·특정 추종기는 최신 팀 계획의 확정 사항으로 사용하지 않습니다.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 3차로, V1 (0 m, 2차로, 30 m/s), V2 (−100 m, 1차로, 35 m/s), 사고 차량 (300 m, 2차로), 좌회전 2000 m | `src/coop/configs/v3.toml` | team | README |
| 두 차량에 같은 가속도·곡률 입력 모델, 기본 입력 0, 속도 0 허용 | `v3_env.py:V3Env.step`, `controller.py:compute_actions` | team: 이번 요청 | README |
| TOML 파일이 기본값의 유일한 원본, 표준 tomllib 사용. 완전한 파일 로드 후 --set 적용, 잘못된 키/타입 거부 | `v3_scene.py:configure` | AI-provisional: 의존성 없는 구현 형식 | README |
| Python 3.12 실행 환경 유지 | `.python-version` | 기존 프로젝트 설정 | README |
| s1 절대 위치, s2=s1−D_2, 사고 위치=s1+D_acc, 좌회전=s1+D_turn. D_2는 부호 허용 | `v3_scene.py:SceneConfig` | AI-provisional: 기존 CLI 거리 이름 보존 | README |
| 차로 번호 1~3, 초기 중심 위치=(2−lane)W. yaw는 rad. 차선변경 점유 집합은 아직 정의하지 않음 | `v3_scene.py:SceneConfig`, `v3_env.py:WorldState` | 기존 좌표 정의 및 AI-provisional 범위 제한 | README |
| W=3.5, L_veh=4.5, W_veh=1.8은 세 차량 공통. dt_sim=0.01, T_demo=15 | `configs/v3.toml` | AI-provisional: 이전 데모 값 유지 | 팀 확정 전 |
| 입력 스케일 6 m/s², 0.25 1/m. 두 차량 속도 범위 [0,v_max], 기본 v_max=35. 초기 속도 초과 시 오류 | `configs/v3.toml`, `v3_env.py:V3Env.step` | AI-provisional: 기존 모델, 상한 명시화 | README·팀 확정 전 |
| V1/V2 행별 정규화 입력을 동시에 적용. --action-v1/v2는 고정 입력 실험용이며 제어기 종류를 정하지 않음 | `cli.py:_simulate_v3` | AI-provisional: 검증용 진입점 | README |
| 제동 시간과 전체 실행 한도 분리. --action-v1/v2-duration은 t=0부터 해당 입력을 적용할 시간이며 이후 영 입력. 생략 시 기존처럼 끝까지 적용. 시간은 dt_sim의 정수배 | `cli.py:main`, `_simulate_v3` | team: 2초 제동 후 장애물 근처까지 계속 관찰; AI-provisional: CLI와 시간격자 처리 | README |
| get_state()는 불변 현재 값만 반환. 거리 필터 없음, 센서 오차·통신 모델 없음. 미래 로그는 생성하지 않음 | `v3_env.py:WorldState` | team: 현재 상태 인터페이스; AI-provisional: 완전한 현재 정보 | README |
| 좌회전 위치를 포함한 유한 직선 지도. 시작 경계=min(초기 차량·사고·좌회전 위치)−map_margin, 끝 경계=max(...)+v_max*T_demo+map_margin | `v3_env.py:V3Env.__init__` | AI-provisional: 정적 지도 크기 | 기록 완료 |
| raster_res=0.25, map_margin=50, 횡방향 지도 여백 map_margin/10, offroad_tol_px=1 | `configs/v3.toml`, `v3_env.py:_make_road_bank` | AI-provisional: 기존 raster 판정 유지 | 팀 확정 전 |
| v3는 모든 접촉 쌍과 양쪽 차량 도로이탈을 현재 시각마다 진단. 책임 판정 없음. 기본값은 접촉/도로이탈 시 종료 | `v3_env.py:_diagnostics`, `_is_done` | AI-provisional: 실행 종료 규칙; 안전 제약·fallback 아님 | README·팀 확정 전 |
| 초기 접촉/도로이탈도 진단. 종료 후 step()은 오류. 종료된 초기 장면은 상태 1개·입력 0개 기록 | `v3_env.py:V3Env`, `v3_rollout.py:run_simulation` | AI-provisional | README |
| 상태 N+1개, 입력 N개. 요청·클립·물리 단위 명령과 실제 Δv/dt를 구분. 접촉 쌍/도로이탈 차량별 최초 사건 기록 | `v3_rollout.py:run_simulation` | team: 실제 상태·입력 기록; AI-provisional: 출력 스키마 | README |
| v3 결과는 평가 점수 없음. Kit 명령·원본 코드·출력은 유지 | `cli.py:_simulate_v3`, `_simulate_kit` | team | README |
| 전체 배치와 V1 주변 뷰, 10fps GIF. 아이콘은 크기·방향을 표현하지 않음 | `v3_viz.py:render_scene` | AI-provisional: 기존 표시 방식 유지 | README |
| V1은 30 m/s로 2→1차로, V2는 35→20 m/s 감속 후 유지. 기존 모델·판정 그대로 사용 | `tracking.py:TrackingReferences`, `TrackingController` | team: 이번 요청 | README |
| --demo lane-change/slowdown/combined. 기본 영 입력·수동 입력·Kit 실행 유지. 수동 입력을 같이 주면 수동 입력 우선 | `cli.py:_simulate_v3` | AI-provisional: 실행 인터페이스 | README |
| 감속 단독 시험은 --set v1=0을 명시해 설정·초기 상태에 기록. 차선변경 단독에서는 V2 초기 35 m/s 유지 | 실행 명령 및 `tracking.py:TrackingReferences` | team: 시험 분리 허용; AI-provisional: 분리 방법 | README·결과 JSON |
| [tracking]은 기존 TOML에 추가. 이전 파일에 없는 추종 값은 기본 TOML에서 읽고 해석된 전체 값을 저장 | `v3_scene.py:configure_all` | AI-provisional: 이전 config 호환 | README |
| V1 목표 차로 1, 목표 속도 30, V2 목표 속도 20 | `configs/v3.toml:[tracking]` | team | README |
| 참조 차선변경 4초 quintic, 양 끝 횡속도·횡가속도 0. 전체 중심 속도를 맞추기 위해 종방향 속도 sqrt(v²−d_dot²)를 적분 | `tracking.py:_vehicle_reference` | AI-provisional: 참조 형상·시간 | README·팀 확정 전 |
| 참조 가속도 크기 2 m/s², 코사인 램프 1초. 기본 감속 참조 길이 8.5초. 속도 변화가 작으면 램프를 줄임 | `tracking.py:SpeedProfile`, `configs/v3.toml` | AI-provisional | README·팀 확정 전 |
| Pure pursuit 기준점은 모델의 차량 중심. 곡률은 2*y_local/거리², 축거·rear-axle 변환 없음 | `tracking.py:pure_pursuit_curvature` | team: 모델 기준 일치; AI-provisional: 구현 | README·기하 테스트 |
| lookahead=clip(4+0.6*v,5,30)m. 종가속도 a_ref+1.5*(v_ref−v)+k_s*(s_ref−s). 물리 입력을 기존 스케일로 정규화하고 [-1,1] 제한 | `configs/v3.toml`, `tracking.py:TrackingController` | AI-provisional: 제어 게인·lookahead | README·팀 확정 전 |
| 종방향 위치 항 k_s=`tracking.position_kp`=0.5 /s². speed_kp=1.5와 함께 오차식 ë+1.5ė+0.5e=0이 약간 과감쇠(ζ≈1.06, 극 −0.5·−1)가 되도록 고름. s_ref는 참조 states의 s를 시간 보간 | `configs/v3.toml:[tracking]`, `tracking.py:TrackingController` | team: 위치 항 추가(2026-11-10); AI-provisional: 게인 값 | README·팀 확정 전 |
| k_s 도입으로 '속도를 정확히 유지'하던 기존 테스트 3개는 position_kp=0으로 실행해 원래 기대값을 유지. k_s 효과는 같은 장면 max abs(s_ref−s) 상대 비교로만 검증 | `tests/test_tracking.py`, `tests/test_replanning.py` | team (2026-11-10) | 해당 없음 |
| fig_st.png: 차로별 패널(1차로 위), 실제 차체 s 구간·활성 참조 중심·요구 간격 띠·띠 진입 표시, 재계획은 결정 시각·선택 변경 표시. 띠·점유는 feasibility의 pair_gap/occupied_lanes와 같은 정의. 계획 궤적 전체(예측 구간)는 그리지 않음 | `st_viz.py:render_st/lane_st_bands`, `cli.py:_simulate_v3` | team: 그림 요청(2026-11-10); AI-provisional: 표현 방식 | README |
| 애니메이션은 기존 `--gif`(episode.gif, 10 fps)를 --plan/--replan에서 그대로 사용. 기본 생성으로 바꾸지 않음(실행당 약 11초·10 MB 추가). ffmpeg 없음 → mp4 경로 미구현 | `cli.py`, `v3_viz.py:render_scene` | AI-provisional: 범위 해석 | README |
| 경로 오차는 참조 polyline 최소 거리. 최종 속도 오차는 최종 목표 기준, 같은 시각 참조 오차도 별도 기록. reference_complete는 참조 시간 도달 여부 | `tracking.py:TrackingReferences.compare` | AI-provisional: 지표 정의 | README·결과 JSON |

## 후보 파이프라인 추가 결정 (모두 별도 팀 확정 필요)

아래 수치는 요청된 최소 파이프라인을 실행하기 위한 **AI-provisional 데모 값**입니다. 팀의 최종 Design Doc 결정으로 취급하지 않습니다. 이전 표의 '점유 차로 미정' 등은 이번 계획·진단 모듈에 한해 아래 규칙으로 보완했습니다.

| 결정 | 위치 | 근거·구분 |
|---|---|---|
| 후보 배열을 공유하고 Cartesian product 평가. 기본 2×2이나 배열 길이 제한 없음 | `configs/v3.toml:[planning]`, `planning.py:CandidateMessage/evaluate_messages` | team: 최소 2×2 및 확장 가능; AI-provisional: 타입·ID·메모리 전달 형식 |
| 진행 후보는 초기 속도, 양보 후보는 차량별 slow 목표. V1 slow=20 m/s, V2 slow=20 m/s. 후보 감속 2 m/s², 공통 코사인 램프 1 s | `planning_config.py:CandidateSpec`, `configs/v3.toml` | V2 20은 팀 양보 후보안; V1 목표·프로파일은 AI-provisional |
| V1 진행 변경 시작 0 s, 양보 4 s, 변경 시간 각각 4 s, 선호 차로 양쪽 1. V2는 초기 차로 유지 | `planning.py:generate_candidates` | team: 행동 종류; AI-provisional: 시간·V2 선호 차로 |
| 지연 후보는 시작 전 별도 직선 경로로 Pure pursuit의 미리 차선변경을 억제. 시작 후 기존 기하 추종 | `tracking.py:TrackingController` | AI-provisional: 참조 시작 시각의 실제 실행 해석 |
| 초기 yaw=0 참조만 지원. 속도 0 등으로 만들 수 없는 변경, 초기 속도보다 높은 slow 목표는 generation error로 탈락. 숫자 목표는 일반 속도 프로파일. 자동 대체 없음 | `planning.py:generate_candidates` | AI-provisional: 기존 참조 생성기의 지원 범위·감속 후보 의미 명시 |
| 공통 평가 [0,15] s, 0.01 s 간격, 양 끝 포함. 실행은 평가 구간 안에서만 허용 | `planning.py:evaluation_time/plan_once`, `cli.py` | AI-provisional: horizon·격자. team: 구간 밖 안전을 주장하지 않음 |
| 회전 차체 SAT 접촉, 세 쌍 모두 검사. SAT 여유 <=0은 접촉. 여유는 분리축 간격이며 실제 최소 유클리드 거리 아님 | `feasibility.py:sat_margin` | AI-provisional: 기존 Kit 접촉 정의와 비교 검증 |
| 점유 차로는 회전 차체의 횡방향 투영이 닿는 모든 차로. 차로 공유 시 종방향 투영 bumper gap 요구 | `feasibility.py:occupied_lanes/pair_gap` | AI-provisional: 변경 중 복수 차로 점유를 보수적으로 사용 |
| required gap=5 m+0.8 s×뒤차 속도. 매 샘플 s 순서로 뒤차 갱신, 동위치에는 최대 속도. 사고 차량에도 같은 규칙 | `feasibility.py:pair_gap` | AI-provisional: 안전 간격·추월 중 순서 교환 정의 |
| 차체 전체 도로 안쪽 여유 0.1 m, abs(a)<=3 m/s² 및 모델 한계, abs(v*yaw_rate)<=3 m/s², 모델 속도·곡률 한계 | `feasibility.py:check_trajectories` | AI-provisional. 도로 경계는 해석 사각형이며 기존 raster 허용치와 구별 |
| 제약별 최소 여유·단위·첫 위반 시각. 비활성 간격은 null, 단위가 다른 여유를 하나의 raw 최솟값으로 합치지 않음 | `selection.json`, `decision_table.csv` | AI-provisional: 보고 스키마. 샘플 사이·구간 밖·추종 오차 안전 보장 없음 |
| J_i=−wp·Δs−wv·v(H)+wa·∫a²dt+wl·(d(H)−d_pref)². Feature 단위 m, m/s, m²/s³, m²; 양쪽 가중치 .02,1,.1,2.5. J=J1+λJ2, λ=1 | `planning.py:vehicle_cost`, `[planning]` | team: 요소·부호·결합 형태; AI-provisional: 식 세부·단위별 가중치. 좌회전 거리 가중 변화 없음 |
| feasible 비용만 비교. 최소값+1e−9 이내는 동점, (V1 ID,V2 ID) 사전순. 목록 순서와 독립 | `planning.py:select_combination` | AI-provisional: 동점 허용치·규칙 |
| 지연 0의 t=0 함수 인자 메시지로 후보 참조·비용 공유. 단 한 번 선택 후 기존 제어기로 실행 | `planning.py:CandidateMessage`, `cli.py` | team: 이번 구현 범위. 네트워크·협상 반복 없음 |
| 전부 infeasible이면 INFEASIBLE 반환 및 평가 파일만 저장. step/제어기 실행·fallback 없음 | `cli.py:main` | team: 명시 요청 |
| 계획 보고와 실제 상태 진단 분리. observer가 초기·매 step·종료 상태에서 접촉/간격을 즉시 검사. 전체 동역학 여유는 종료 후 실제 기록으로 요약. gap 위반은 진단이며 기존 충돌·도로이탈 종료 규칙 유지 | `feasibility.py:RuntimeSafetyMonitor/check_execution`, `metrics.json:metrics.runtime_checks` | team: 실제 진단; AI-provisional: gap 위반 후 즉시 정지는 이번에 추가하지 않음 |
| --plan은 새/빈 출력 폴더 요구, 수동 입력과 배타적 | `cli.py` | AI-provisional: 이전 영상과 미실행 결과 혼동 방지·선택 참조 그대로 실행 |

팀은 후보 종류·수치, 비용 정규화와 가중치·λ, 간격/점유 정책, 한계·여유, 평가 길이와 검사 해상도, 추종 오차 허용 범위, 실행 중 위반 대응, 검증할 fallback, 협상·재계획을 확정해야 합니다. 현재 구현은 유한 후보를 비교하는 단일 선택 데모이며, 연속 궤적 최적화나 안전 보장을 제공하지 않습니다.

## 반복 재계획 추가 결정 (AI-provisional, 팀 확정 전)

- `--replan`은 기존 `--plan`, `--demo`와 별도 모드이며 모델·비용·제약·정규화 입력 변환을 재사용한다. 범위는 15초 데모이고 2000 m 목표 도달은 검증하지 않았다.
- `[replanning]`의 period=1 s, horizon=15 s, connection_time=1 s, lane_tolerance=0.05 m, yaw_tolerance=0.01 rad는 임시값이다. 주기·예측 길이는 dt_sim 정수배, horizon>=period로 둔다. t=0~14에서 15회 결정하고 마지막 무입력 상태 t=15에서는 결정하지 않는다.
- 참조는 실제 s,d,yaw,v 및 직전 실제 가속도·적용 곡률에서 시작한다. 횡속도 v*sin(yaw), 횡가속도 a*sin(yaw)+v²*k*cos(yaw)를 quintic 시작 조건으로 둔다. 전체 중심 속도 보존식을 재사용한다. 역방향을 바라보는 자세는 이 생성기의 지원 범위 밖이다. 연결 불능·물리 제약 위반은 후보 탈락으로 기록한다.
- `initial` 목표 속도·차로는 에피소드 초기 config 값이다. 현재 상태는 초기값으로 되돌리지 않는다. 같은 속도 목표는 기존 프로파일의 상대 시계를 이어 쓰고 실제 속도·가속도 오차를 1초 quintic 보정으로 연결한다. 다른 목표는 현재 속도에서 새 프로파일을 만든다. 실제 속도가 목표를 조금 밑도는 추종 오차는 보정할 수 있다.
- 차선변경 목표와 전역 시작·예정 종료 시각, 대기 횡위치를 선택 시 기억한다. 같은 목표는 후보 ID가 바뀌어도 일정을 재시작하지 않는다. 다른 차로 목표는 일정 종료 후 실제 횡오차/yaw가 설정 허용치 이내일 때만 가능하다. 예정 종료 뒤 남은 횡오차는 connection_time으로 복구하며 기존 행동 시작 시각을 바꾸지 않는다.
- 계획별 원점은 현재 전역 시각이고 후보·검사 시간은 상대 시각이다. 제어기는 전역 시각에서 원점을 빼 속도와 경로를 함께 갱신한다. 판단 시각은 정수 step으로 관리한다. 관찰자는 매 실제 상태를 기록하며 입력은 구간마다 한 번만 적용한다.
- 새 후보 전부 infeasible이면 이전 선택의 목표·일정·속도 프로파일을 유지해 현재 상태에서 잔여 궤적을 재연결하고 다시 검사한다. 이전 원래 유효 종료 시각까지의 구간만 검사하며 연장하지 않는다. 다음 결정 시점보다 유효 구간이 먼저 끝나면 그 만료 시각에 재평가한다.
- 유지 검사 통과는 RETAINED, 새 계획·검사한 이전 잔여 계획 모두 없으면 FAILED로 다음 입력 전에 종료한다. 기존 입력을 추가 재생하거나 정지·최대 제동을 임의 생성하지 않는다. 이는 논리적 시뮬레이션 종료이며 안전 정지나 검증된 fallback이 아니다. 최종 fallback·실차 대응은 팀 결정 사항이다.
- CPU perf_counter로 후보 생성·평가·유지 검사 시간을 재고 저장/렌더링은 제외한다. 동기식이며 계산 동안 시뮬레이션 시간은 정지한다. CPU 계산 시간과 재계획 주기 비교는 실시간 보장이나 통신 지연 모델을 뜻하지 않는다.
- 비용·ID 동점 규칙을 유지하고 switch penalty, 최소 유지 시간, hysteresis는 도입하지 않았다. 기본 장면에서 V2 진행/양보 재선택이 반복되는 현상을 숨기지 않는다. 입력의 매-step/재계획 경계 변화량은 보고하되 jerk·jump 허용값은 정하지 않았다. 억제 정책과 비용 가중치 재설계는 후속 팀 결정이다.
- `replanning_history.json/csv`, `plans/NNN/`에 현재 상태·조합표·이유·선택/유지/실패·시각·계산 시간을 기록한다. outgoing 입력에 사용할 활성 참조를 각 상태 인덱스에 기록하고 종료 상태는 마지막 활성 계획을 쓴다. 초기 실패는 상태 1개·입력 0개이며 실패 당시 속도를 보존한다.
- one-shot 비교에서는 동일한 실제 0~15초 상태·가속도에 기존 비용식을 적용한 진단값을 별도로 계산한다. 미래 구간이 다른 rolling 예측 비용과 직접 비교하지 않는다. 경로 오차는 각 모드 자신의 활성 참조 기준이므로 참조 차이도 고려해야 한다.

## 시뮬레이션 설계 문서 결정 (2026-11-11)

`docs/simulation.tex` 초안을 사용자 요청으로 작성하면서 정한 내용입니다. 코드는 바꾸지 않았고, 현재 코드와 다른 점은 `simulation.tex` 머리말 주석에 적었습니다. 컴파일은 확인하지 못했습니다.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 0.1초 재계획 때 모든 후보 문제는 측정 상태에서 출발(이전 계획의 k=1 점이 아님). p_x,0=p_x, v_x,0=v·cosψ, p_y,0=p_y, v_y,0=v·sinψ | `docs/simulation.tex` 1절 3단계 | team: 측정 상태·잠정 표시 | simulation.tex [Provisional]. planner 문서 확정 전 |
| F=∅로 Fallback Mode에 들어가면 실행 끝까지 유지하고 재계획하지 않음. 두 차량은 정지할 때까지 감속 후 정지 유지 | `docs/simulation.tex` 1절 4단계 | team | simulation.tex. 코드에는 Fallback 없음 |
| 접촉·도로 이탈은 매 step 기록만 하고 실행은 T_sim까지 계속 | `docs/simulation.tex` 2절 Checks | team | simulation.tex. 코드 기본값은 즉시 종료 |
| 차량 모델 속도 상한 v_max = 계획 상한 v_x^max = 40 m/s (값 하나) | `docs/simulation.tex` 3절 | team | simulation.tex. config는 35 |
| planner 문서에 값이 없는 파라미터는 물리량만 잠정값을 두고, 가중치(w_p, w_l, r_a, r_s)와 T_term은 TODO(team)로 남김 | `docs/simulation.tex` 3절 | team: 방침 | simulation.tex |
| 잠정값: a_x^max=6, a_x^soft=2, Δa_x=1, a_x^set=1 m/s²; Δv_A=Δv_D=3 m/s, k_target=30; a_y^max=3, a_y^soft=1 m/s², v_y^max=1.5 m/s; ε_y=0.1, d_1=0.8, m_y=0.5, d_2=2.5 m; m_x=d_x^margin=10, d_safe=15 m | `docs/simulation.tex` 3절 표 | AI-provisional: 실차 기준(UN R79, ISO 15622 등)과 scenario.tex 조건을 참고한 값. 근거는 머리말 주석 | simulation.tex [Provisional]. 팀 확정 전 |
| 도로 이탈 판정: 차체 가장자리가 도로 밖, abs(p_y) > 1.5·W_lane − W/2. heading은 무시(접촉 판정과 같은 방식) | `docs/simulation.tex` 2절 Checks | AI-provisional: 다른 문서에 정의가 없어 추가 | simulation.tex [Provisional] |
| 계산 시간은 모델링하지 않음. t_m에서 만든 계획을 t_m부터 바로 적용 | `docs/simulation.tex` 1절 | AI-provisional: 루프 구조에서 따라온 가정 | simulation.tex. 팀 확인 필요 |
| 차량 모델 이산 갱신식은 기존 코드의 식을 그대로 문서화 | `docs/simulation.tex` 2절, `v3_env.py:V3Env.step` | AI-provisional: 기존 모델 유지 | simulation.tex |

미결: 가중치와 T_term, 동점 규칙, 측정 상태가 k=0 경계를 넘을 때의 처리, 3절 값들의 config 키.

## docs 기반 QP 스택 구현 — 0단계: 의존성과 config (2026-11-11)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| QP/SOCP solver로 cvxpy 사용(의존성 추가). 기본 solver는 Clarabel(QP와 SOCP 모두 지원) | `pyproject.toml`, `configs/qp.toml:[solver].name` | team: cvxpy; AI-provisional: Clarabel | 해당 없음 |
| 기존 코드는 docs 기준으로 바로 교체 | 전체 | team | 해당 없음 |
| 비용 가중치 w_p, w_l, r_a, r_s, T_term은 config 튜닝 파라미터. agent가 값을 바꿀 수 있고, 비용 식 형태는 설계 결정으로 유지. E·O가 같은 값을 공유("equal cost scales") | `configs/qp.toml:[cost]` | team: 튜닝 대상; AI-provisional: 초기값 1, 10, 1, 10, 1 s와 공유 방식 | simulation.tex 3절 |
| solver 상태가 optimal_inaccurate여도 해가 docs 제약을 constraint_tol 이내로 만족하면 feasible로 인정 | `[solver].accept_inaccurate`, `constraint_tol` | team: 규칙; AI-provisional: 허용치 1e-6 | 반영 필요(팀) |
| joint cost 동점은 절대 허용오차로 판정: abs(J−J_min) ≤ tie_atol | `[selection].tie_atol` | team: 절대 허용오차; AI-provisional: 1e-6 | 반영 필요(팀) |
| 전환 기간에는 새 config를 `configs/qp.toml`에 두고 새 로더 `coop/config.py`를 사용. 기존 스택을 삭제하는 8단계에서 v3.toml을 대체 | `src/coop/config.py`, `configs/qp.toml` | AI-provisional: 전환 중 기존 테스트 유지 | 해당 없음 |
| 모든 table·key 필수, 모르는 키·누락 키·잘못된 타입/범위는 오류. `--set table.key=value` 형식 | `config.py:load_config` | AI-provisional(기존 규칙 유지) | 해당 없음 |

## docs 기반 QP 스택 구현 — 1단계: 장면과 차량 모델 (2026-11-11)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 초기 조건 randomization 기능은 유지하되 기본값은 꺼 둠(enabled=false). scenario.tex 4절 재현성 Commitment와의 충돌 해소 | `configs/qp.toml:[randomization]`, `scene.py:sample_scene` | team | scenario.tex open item(범위·실행 횟수) 미결 |
| randomization 범위는 기존 값(속도 ±1 m/s, 위치·D_obs ±2 m)과 기존 샘플링 방식(속도 구간 절단, E·O 위치 독립, S=E+D_obs) 유지 | 같은 곳 | AI-provisional(기존 팀 결정 계승) | 팀 확정 전 |
| current lane 경계: p_y > W/2이면 1차로, p_y < −W/2이면 3차로, 그 외 2차로. 경계값은 2차로 쪽(scenario.tex 3절 "p_y > W/2" 문구에 맞추고 3차로에도 대칭 적용) | `scene.py:current_lane` | AI-provisional: 3차로 쪽 경계 처리 | 반영 필요 여부 팀 확인 |
| 차량 모델은 float64로 계산(기존 Kit 호환 float32 아님) | `vehicle.py:step_vehicle` | AI-provisional: docs에 정밀도 규정 없음 | 해당 없음 |
| 접촉 판정은 닫힌 사각형(경계에서 닿음 = 접촉, docs의 ≤) | `scene.py:boxes_touch` | docs 그대로 | 해당 없음 |

## docs 기반 QP 스택 구현 — 2단계: FCP QP (2026-11-11)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 후보 C는 QP를 풀지 않고 a=0으로 직접 생성(fcp.tex 3절 "can be generated directly"의 선택지 사용). 비용이 해석적으로 정확함 | `planners/fcp.py:FcpPlanner.plan_one` | docs 허용 범위 내 선택 | 해당 없음 |
| J_opt는 solver 목적값이 아니라 solver의 a, s로 동역학을 다시 적분해 numpy로 계산. 같은 궤적으로 제약 재검증(Q1)과 비용 계산 | `planners/fcp.py:objective/violation`, `planners/common.py:integrate/accept` | AI-provisional: 재검증과 비용을 같은 궤적에서 계산 | 해당 없음 |
| solver가 해를 돌려주지 않거나(infeasible 등) 상태 규칙(Q1)을 통과하지 못하면 후보 탈락, 이유 기록 | `planners/common.py:accept` | team(Q1) | 반영 필요(팀) |
| A, D QP는 cvxpy Parameter로 한 번만 만들고 초기 상태만 바꿔 다시 풂(동작 동일, 계산 시간 단축: 후보당 약 2 ms) | `planners/fcp.py:FcpPlanner._build` | AI-provisional: 구현 방식 | 해당 없음 |
| FCP 궤적의 p_y는 측정 p_y와 무관하게 현재 차로 중심(fcp.tex 그대로). v_y, a_y는 0 | `planners/fcp.py` | docs 그대로 | 해당 없음 |

## docs 기반 QP 스택 구현 — 3단계: 차선 변경 QP (2026-11-11)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| Q4: k=0 측정 상태가 범위를 벗어나면 투영. LC는 p_y0=clip(p̂, p_min, p_max), v_y0=clip(v̂, ±v_y^max). LK는 v_x0=min(v̂, v_steady) | `planners/lane_change.py:plan_one` | team | ocp_lane_change.tex, ocp_lane_keeping.tex 4절/2절 |
| Q5: 목표 차로가 없으면(1차로의 L, 3차로의 R) 후보를 만들지 않고 탈락, 이유 "no target lane" | `planners/lane_change.py:plan_one` | team | 반영 필요(팀) |
| 현재 차로와 장애물 분류(center/target/무시)는 측정 p_y(투영 전)와 scene.current_lane으로 판정 | `planners/lane_change.py:setup` | AI-provisional: scenario.tex 3절 current lane 정의 재사용 | 해당 없음 |
| corridor와 window 분리 제약을 k별 p_y 상·하한 벡터로 합쳐 QP를 한 번만 만듦(docs 제약과 동치). 재검증은 docs 원래 식으로 따로 함 | `planners/lane_change.py:_build/violation` | AI-provisional: 구현 방식 | 해당 없음 |
| LC 궤적의 a_x,k=(v_{x,k+1}−v_{x,k})/h. 고정 종방향 프로파일은 연속식이라 t_s가 걸친 한 구간에서만 구간 상수 가속도 모델과 위치가 조금 다름(≤ a_set·h²/8 = 1.25 mm) | `planners/lane_change.py:longitudinal_profile` | AI-provisional: controller.tex 입력 형식에 맞춤 | 팀 확인 필요 |
| 3단계 이슈 1 해결: LC corridor의 현재 차로 쪽 경계를 p_cen ∓ W_lane/2로 넓힘(L: p_min=p_cen−W_lane/2, R: p_max=p_cen+W_lane/2). 측정 p_y는 항상 현재 차로 안이라 p_y 투영이 일어나지 않음(차선 변경 도중 R 궤적이 실제 위치에서 시작). 반대쪽 차로로 차체가 최대 W_E/2 넘어갈 수 있으나 그 차로의 비통신 차량은 검사하지 않음(현재 시나리오에는 없음) | `planners/lane_change.py:setup` | team | ocp_lane_change.tex 1절 |
| 위 변경으로 `test_initial_state_is_projected`(p_y0=−0.01→0 투영 기대)를 docs에 맞게 `test_measured_position_in_current_lane_is_not_projected`, `test_lateral_speed_is_projected`로 교체 | `tests/test_lane_change.py` | team(docs 변경) | 해당 없음 |

## docs 기반 QP 스택 구현 — 4단계: 차로 유지 QCQP (2026-11-11)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 초기 속도 투영 v_x0=min(v̂, v_steady) | `planners/lane_keeping.py:plan` | team(Q4) | ocp_lane_keeping.tex 2절 |
| 제동 파라미터 a_brake=min(a_soft+jΔa_x, a_max)를 j=0부터 a_max에 도달할 때까지 차례로 풀고, 처음 인정(Q1 규칙)된 해를 사용. a_max에서도 안 되면 탈락 | `planners/lane_keeping.py:brake_levels/plan` | docs 그대로, "infeasible" 판정은 Q1 규칙 | 해당 없음 |
| 종단 제동 제약 u²≤2a_b(p_obs,N−p_N−d_safe)를 u²≤c1−c2·p_N(c1=2a_b(p_obs,N−d_safe), c2=2a_b)로 동치 변형. cvxpy DPP 조건을 맞춰 재컴파일 없이 다시 풂 | `planners/lane_keeping.py:_build` | AI-provisional: 구현 방식(동치) | 해당 없음 |
| 재검증에서 u_N은 가능한 최솟값 max(v_N−v_obs, 0)을 사용(u_N이 존재하는지와 동치) | `planners/lane_keeping.py:violation` | AI-provisional: 구현 방식 | 해당 없음 |
| LK planner는 선행 비통신 차량 하나를 인자로 받음. 어느 차량을 선행 차량으로 줄지는 7단계 루프에서 정함(현재 시나리오는 S 하나) | `planners/lane_keeping.py:plan` | AI-provisional: 인터페이스 | 7단계에서 확인 |

## docs 기반 QP 스택 구현 — 5단계: 협력 선택 (2026-11-11)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| Q6: OAP–OAP 조합이면 선택을 하지 않고 오류(`UnsupportedSelection`)로 중단 | `cooperation.py:select_pair` | team | docs TODO 유지 |
| FCP–FCP tie-breaking은 앞차 후보를 먼저 비교 | `cooperation.py:break_tie` | team | cooperative_decision_making.tex 4절 |
| FCP–FCP에서 tie-breaking이 필요한데(\|M\|>1) 두 차량 p_x가 같으면 오류로 중단. 동점이 없으면 p_x와 무관하게 진행 | `cooperation.py:break_tie` | team(오류 중단); AI-provisional(동점일 때만 적용) | 반영 필요(팀) |
| M은 절대 허용오차로 판정: J−J_min ≤ tie_atol(Q2) | `cooperation.py:select_pair` | team(Q2) | 반영 필요(팀) |
| 충돌 판정은 k=0..N 전 구간, 닫힌 사각형(경계에서 닿음 = 충돌). 두 궤적의 시간 격자(N, h)가 다르면 오류 | `cooperation.py:collision_free` | docs 그대로; 격자 검사는 AI-provisional | 해당 없음 |
| 선택 함수는 두 차량이 공유한 같은 데이터로 같은 결과를 냄(후보 순서와 무관). 후보 label이 모드에 맞지 않으면 오류 | `cooperation.py:select_pair/VehiclePlan.feasible` | AI-provisional: 입력 검증 | 해당 없음 |

## docs 기반 QP 스택 구현 — 6단계: 추종 제어기와 Fallback 참조 (2026-11-11)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| Fallback은 decision 단이 참조 궤적으로 만들고, 제어기는 다른 궤적과 똑같이 추종(제어기에 Fallback 분기 없음) | `cooperation.py:fallback_trajectory`, `control.py:control` | team | controller.tex 4절에서 Fallback 문구 삭제 |
| Q8: Fallback 참조의 p_y^cen은 Fallback 진입 시점의 현재 차로 중심으로 고정 | `cooperation.py:fallback_trajectory`(인자), 7단계 루프에서 고정값 전달 | team | 반영 필요(팀) |
| Q9: Fallback 참조는 매 cycle 측정 상태에서 다시 생성(후보 계획·선택은 하지 않음) | 7단계 루프 | team | 반영 필요(팀) |
| Fallback 참조의 a_x,k=(v_{x,k+1}−v_{x,k})/h, p_x는 planner 동역학으로 적분(docs는 v_x만 정의). 정지하는 step에서는 감속이 a_x^max보다 작음 | `cooperation.py:fallback_trajectory` | AI-provisional | 팀 확인 필요 |
| 새 제어기는 전환 기간 동안 `control.py`에 둠. 기존 `controller.py`(영 입력 placeholder)는 기존 CLI·테스트가 쓰므로 8단계에서 정리 | `src/coop/control.py` | AI-provisional | 해당 없음 |
| 길이 0인 segment는 polyline에서 제거. 모든 점이 같으면 +x 방향으로 연장(docs provisional 규칙 그대로) | `control.py:Polyline` | docs 그대로 + 중복 점 처리 AI-provisional | 해당 없음 |
| lookahead 점이 차량 위치와 같으면 κ=0(분모 0 방지) | `control.py:pure_pursuit` | AI-provisional: 퇴화 경우 처리 | 해당 없음 |
| 참조 구간 index: t_k에서는 구간 k를 사용, t0+Nh에서는 k=N−1, τ=h. [t0, t0+Nh] 밖의 t는 오류 | `control.py:longitudinal_reference` | AI-provisional: 경계 처리 | 해당 없음 |
| controller.tex 4절 notes(Commitment 3개, Hypothesis 2개) 전체 삭제. 제어기 테스트 3개(읽기 전용, 내부 상태 없음, feedforward 재현)는 docs 근거 없는 구현 성질의 회귀 테스트로 유지 | `tests/test_control.py` | team(삭제); AI-provisional(테스트 유지) | controller.tex 4절 |
| 117 삭제에 따라 추종 오차 δ_x, δ_y 기록은 필수 검증이 아니라 접촉 발생 시 원인 분석용으로만 사용. 최종 판정은 scenario.tex 4절 접촉 검사 | 9단계 | team | 해당 없음 |

## docs 기반 QP 스택 구현 — 7단계: 폐루프 시뮬레이션 (2026-11-11)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 센서 거리 제한 없음(scenario.tex 3절 가정 그대로). 양산 센서 조사 결과(전방 약 200–300 m, 후방·측방 약 80 m)는 보고만 하고 미적용 | `simulation.py:Planners.plan` | team | scenario.tex open item 유지 |
| Q10: LK 선행 차량은 같은 current lane에서 앞에 있는 비통신 차량 중 가장 가까운 차량 | `simulation.py:leading_obstacle` | team | 반영 필요(팀) |
| Q11: LC에는 모든 비통신 차량을 넘기고, planner가 현재·목표 차로만 남김(거리 제한 없음) | `simulation.py:Planners.plan` | team | 반영 필요(팀) |
| Q7: CLI는 `coop simulate --out --config --set --gif`로 폐루프 실행, 기존 모드 옵션은 삭제. 출력은 metrics.json, steps.npz, cycles.json, 새/빈 폴더만 허용 | `simulation.py:save_outputs` | team | 해당 없음 |
| CLI 연결은 8단계로 미룸. 기본 경로를 지금 바꾸면 삭제 승인 전 테스트(test_cli, test_randomization)가 깨짐 | `cli.py` | AI-provisional: 순서 조정 | 해당 없음 |
| 측정 상태에서 출발: v_x0=v cosψ, v_y0=v sinψ, current lane·p_cen은 측정 p_y로 판정 | `simulation.py:Planners.plan` | docs 그대로(simulation.tex 3단계) | 해당 없음 |
| Fallback 진입 cycle부터 끝까지 후보 계획·선택 없이 Fallback 참조만 매 cycle 생성 | `simulation.py:run_simulation` | team(Q8·Q9) | 해당 없음 |
| OAP–OAP 등 UnsupportedSelection은 실행을 중단(예외 전파), 부분 결과는 저장하지 않음 | `simulation.py:run_simulation` | AI-provisional: Q6 적용 방식 | 해당 없음 |
| 버그 수정: 매우 작은 속도에서 v²가 0으로 언더플로되어 κ_max 계산이 0으로 나눔 → v²==0이면 κ_scale | `control.py:pure_pursuit` | 구현 오류 수정 | 해당 없음 |
| Fallback 정지 판정은 v ≤ 1e-9 m/s. 정지 직전 참조가 v_ref=0이 되어 a=−k_v v만 남고 속도가 0에 지수적으로 접근 | `tests/test_simulation_loop.py` | AI-provisional: 판정 허용치 | 팀 확인 필요 |

## docs 기반 QP 스택 구현 — 8단계: 기존 코드 정리, CLI, 시각화 (2026-11-11)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 기존 데모 스택 15개 모듈 삭제(planning·replanning·feasibility·tracking·controller·v3_env·v3_rollout·v3_scene 및 시각화 4개, v3_viz) | `src/coop/` | team(승인) | 해당 없음 |
| 기존 테스트 삭제: test_planning, test_replanning, test_st_viz, test_randomization, test_tracking·test_v3 전체, test_cli의 v3 테스트 6개. 새 테스트로 옮기지 않은 성질 중 "정지 후 재가속", "위치 피드백이 오차를 줄임"은 새로 추가 | `tests/` | team(승인) | 해당 없음 |
| 기본 config는 `configs/v3.toml`(새 스키마). 전환용 `qp.toml` 삭제 | `configs/v3.toml`, `config.py:DEFAULT_CONFIG` | 계획대로 | 해당 없음 |
| CLI: `coop check`/`coop simulate`(v3)는 새 config와 폐루프 사용. 옵션은 --config, --set, --out, --gif. `--out`은 새/빈 폴더만 허용(실행 전 검사). UnsupportedSelection이면 종료 코드 1, 출력 없음 | `cli.py` | team(Q7) | 해당 없음 |
| Kit 경로(`--scenario kit`, `sim/`, test_simulation)는 변경 없이 유지. Kit 영 입력 hook은 삭제된 controller.py에서 cli.py의 `kit_zero_action`으로 옮김 | `cli.py` | team(유지) | 해당 없음 |
| 시각화는 저장된 출력(steps.npz, cycles.json, metrics.json)만 읽어 scene.png, states.png, decisions.png, episode.gif(--gif) 생성. 색은 검증된 분류 팔레트 1·2번(E 파랑, O 주황), S는 중립 회색 | `viz.py` | AI-provisional: 표현 방식 | 해당 없음 |
| GIF와 확인용으로 cycle별 추종 계획 궤적을 결과(`planned`)와 steps.npz에 추가 | `simulation.py` | AI-provisional | 해당 없음 |
| cvxpy "Solution may be inaccurate" 경고는 CLI에서 숨김. 부정확 해 인정 횟수는 metrics.json 요약(`accepted_inaccurate_candidates`)에 기록 | `cli.py` | AI-provisional | 해당 없음 |

## scenario.tex 축소 수정 후 점검 (2026-11-11)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| scenario.tex 3절 일부·4절·Open items 삭제로 근거가 사라진 테스트(접촉 없음, 재현성, LK·LC t=0 첫 결정)는 당분간 그대로 유지 | `tests/test_simulation_loop.py`, `tests/test_lane_keeping.py`, `tests/test_lane_change.py` | team | 미반영(docs 근거 없음) |
| 초기 조건 randomization 기능(기본 off)은 당분간 그대로 유지 | `configs/v3.toml:[randomization]`, `scene.py:sample_scene` | team | 미반영(docs 근거 없음) |
| scenario.tex 표의 "(Sec. 3)" 참조와 simulation.tex의 scenario.tex 4절·open items 참조가 끊긴 문제는 팀이 추후 정리 | `docs/scenario.tex`, `docs/simulation.tex` | team | 팀 처리 예정 |

## CLI 출력 폴더 자동 번호 (2026-11-11)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| `coop simulate`에서 `--out`을 생략하면 `outputs/epN`에 저장. N은 기존 `outputs/ep<숫자>` 폴더 중 최댓값+1(없으면 ep1, 빈 번호는 채우지 않음). 번호는 실행이 끝나 저장 직전에 정하므로 실패한 실행은 폴더를 만들지 않음. Kit 경로도 동일 | `cli.py:next_episode_dir` | team | 해당 없음 |
| `--out`을 직접 지정하면 기존처럼 새/빈 폴더만 허용. 기존 `outputs/episode`는 그대로 둠 | `cli.py:main` | team | 해당 없음 |

## 후보 궤적 GIF (2026-11-11)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| `--gif`는 episode.gif와 함께 candidates.gif도 생성(새 CLI 옵션 없음) | `viz.py:render_all`, `cli.py` | team | 해당 없음 |
| cycle별 후보 궤적 (p_x,p_y)를 steps.npz `candidates`(cycle, E/O, 슬롯, k=0..N, 2)로 저장. 슬롯 순서는 cycles.json `candidates`와 같고, 빈 슬롯·infeasible·Fallback cycle은 NaN | `simulation.py:candidate_paths` | AI-provisional: 저장 형식 | 해당 없음 |
| 표시: feasible 후보 모두 그림, 선택 쌍은 실선, 나머지는 흐린 점선, 끝점에 라벨. 비용은 제목 둘째 줄(* 선택, x infeasible). Fallback cycle은 Fallback 참조를 점선으로 표시 | `viz.py:render_candidates_gif` | team(표시 방식) / AI-provisional(세부 배치) | 해당 없음 |
| candidates.gif에 S 예측 경로 추가: cycle 시작 시점의 S에서 등속·p_y 고정으로 계획 horizon(k=0..N) 동안 이동한 경로를 회색 점선, 끝점은 세로 막대로 표시. 후보 점선은 실선과 겹쳐도 보이도록 실선보다 굵게(3.2 vs 1.8) | `viz.py:render_candidates_gif` | AI-provisional: 표현 방식 | 해당 없음 |

## 계획 시간 budget (50 ms) — 시뮬레이션 반영 방식 (2026-11-11)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 시뮬레이션에서 50 ms budget 초과는 실제 wall-clock 계산 시간으로 판정하고 동작에 반영. 결과의 비결정성 허용 | `simulation.py:run_simulation` | team(1-b) | 반영(`simulation.tex:29` "computation time of planner is considered", "nothing in the loop is random" 삭제; `system_overview.tex` Execution and replanning) |
| 계산 시간은 deadline 판정에만 반영. 50 ms 이내면 새 궤적을 t_m부터 적용(계산 지연 τ는 반영하지 않음), 초과면 이전 궤적 유지 | `simulation.py:run_simulation` | team(1-a) | 해당 없음 |
| 한 대라도 초과하면 두 차량 모두 이전 선택 궤적 유지 | `simulation.py:run_simulation` | team(2-a) | 기록으로 갈음(`system_overview.tex` "each vehicle" 문구) |
| 연속 초과로 이전 궤적의 horizon이 끝나면 Fallback 진입 | `simulation.py:covers_next_period` | team(3-a) | 해석상 반영("no previous trajectory is available") |
| deadline으로 들어간 Fallback도 Step 4처럼 run 끝까지 유지(재계획 없음) | `simulation.py:run_simulation` | team(4-b) | 기록으로 갈음(팀: simulation.tex에 넣지 않아도 됨) |
| 시간은 차량별로 측정: 자기 후보 생성 시간 + 공동 선택 시간을 50 ms와 비교. 통신 시간은 0 | `simulation.py:run_simulation` | team(5-a) | 해당 없음 |
| cycles.json에 차량별 `compute_time`, `deadline_missed`, `kept_previous`, metrics.json에 `deadline_missed_cycles`(E, O, any), `kept_previous_cycles`, `max_compute_time_s`, `fallback_cause` 기록 | `simulation.py:summary` | team(6-a) / AI-provisional(필드 이름) | 기록으로 갈음 |
| 이전 궤적을 따를 때는 그 궤적의 원래 t₀로 추종. `simulation.tex` Step 5의 "t₀ = t_m"은 새 궤적이 선택된 cycle에 대한 문장으로 해석 | `simulation.py:run_simulation` | team(Step 5-a) | 기록으로 갈음 |
| 새 config 키 `planner.time_budget = 0.05` [s], `run_simulation(config, clock=time.perf_counter)` 시계 인자 추가 | `config.py:PlannerConfig`, `configs/v3.toml`, `simulation.py` | team(승인) | 해당 없음 |
| `time_budget`은 0 < time_budget ≤ h 이어야 함(주기보다 긴 budget 거부) | `config.py:PlannerConfig` | AI-provisional | 미반영 |
| 계산 시간 = budget인 경우는 "within"으로 보아 초과 아님(초과는 > budget) | `simulation.py:run_simulation` | AI-provisional | 미반영 |
| deadline을 넘긴 cycle의 선택 결과는 F=∅(Fallback 판정)를 포함해 모두 버림. cycles.json에는 기록하지만 `selected_pair_counts`에서는 제외 | `simulation.py:run_simulation`, `summary` | AI-provisional | 미반영 |
| "이전 궤적이 남아 있음" 판정: 다음 추종 구간 [t_m, t_m+h] 전체가 이전 궤적의 [t₀, t₀+Nh] 안에 있어야 함. cycle 단위로 비교하므로 cycle 0의 궤적은 cycle N−1까지 유지되고, 계속 초과하면 t = Nh에서 Fallback | `simulation.py:covers_next_period` | AI-provisional | 미반영 |
| 시각화: deadline 초과 cycle은 제목에 "deadline missed: previous pair kept", decisions.png는 이전 쌍을 이어서 표시, candidates.gif는 선택 쌍 강조 없이 추종 중인 이전 궤적을 점선으로 표시 | `viz.py:_applied_pair`, `_status` | AI-provisional: 표현 방식 | 해당 없음 |
| 계산 시간 그래프 `compute_time.png`를 기본 출력에 추가(새 CLI 옵션 없음): cycle별 E·O 계산 시간(계획+선택, ms)을 cycle 동안 일정한 계단선으로, budget을 점선으로, deadline 초과 cycle을 점으로, Fallback 구간을 음영으로 표시. 제목에 최대 시간과 초과 cycle 수 | `viz.py:render_compute_time`, `render_all` | team(요청) / AI-provisional(표현 방식) | 해당 없음 |
| 실제 계산 시간이 가끔 50 ms를 넘어(pytest 첫 실행에서 t=0 E 64 ms, cycle 90 O 52.7 ms 관측) `test_same_configuration_reproduces_the_run` 등 기본 실행 테스트가 간헐적으로 실패할 수 있음. 설계상 허용된 비결정성(1-b)으로 보고 테스트 수정 없이 커밋 | `tests/test_simulation_loop.py` | team | 해당 없음 |

## 차량 모델: kinematic bicycle (rear axle 기준) 전환 (2026-11-11)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| config 변경: `controller.curv_scale` 삭제, `controller.delta_max = 0.5` 추가, 새 `[vehicle]` 테이블에 `wheelbase = 2.8`(L), `l_r = 1.4` | `config.py:ControllerConfig, VehicleConfig`, `configs/v3.toml` | team(추천안 승인) | `controller.tex` 표의 "config: TODO" 주석은 미갱신 |
| `delta_max`는 0 < delta_max < π/2(tan δ가 유한해야 함), `wheelbase` > 0, `l_r` ≥ 0만 검사. l_r ≤ L 같은 추가 조건은 두지 않음 | `config.py` | AI-provisional | 미반영 |
| `VehicleState`에 중심 속도 `v_x`, `v_y` 추가. 생략하면 δ = 0일 때의 값 v(cos ψ, sin ψ)로 채움(t = 0 초기 상태와 같음). 차량 모델은 항상 두 값을 계산해서 넣음 | `scene.py:VehicleState` | AI-provisional: 기존 생성자 호환 | 해당 없음 |
| 차량 상태는 중심 위치로 저장하고 rear axle은 p − l_r(cos ψ, sin ψ)로 매 step 계산. step 동안 δ 일정 | `vehicle.py:step_vehicle, rear_axle` | AI-provisional: 구현 방식(동작 동일) | 해당 없음 |
| Fallback 기준 궤적의 초기 속도도 측정 중심 속도 v_x 사용(기존 v cos ψ) | `simulation.py:run_simulation` | AI-provisional: Step 3과 같은 규칙 적용 | 미반영 |
| 로그의 "before clipping" δ는 δ_lim 적용 후 값(Sec. 2의 명령), "after"는 Sec. 4 적용 후. 기존 κ 로그와 같은 구조 | `simulation.py`, `control.py:Command` | AI-provisional | 미반영 |
| 로그 상태 열은 (p_x, p_y, ψ, v) 4개 유지. v_x, v_y는 기록하지 않음 | `simulation.py:astuple_state` | AI-provisional: 출력 형식 유지 | 해당 없음 |
| contact: ψ만큼 회전한 L_i × W_i 사각형의 분리축 검사. 맞닿음(경계 일치)도 contact로 셈(기존 `<=` 규칙 유지) | `scene.py:contacts, bodies_overlap` | AI-provisional | 미반영 |
| `boxes_touch`(축 정렬 검사)는 더 이상 쓰이지 않지만 공개 함수라 남겨 둠 | `scene.py:boxes_touch` | AI-provisional | 해당 없음 |

## 시각화: 차체를 실제 비율로 표시 (2026-11-11)

원인: 차량 크기 값은 docs대로(L=5 m, W=2 m) 들어가 있었으나, GIF 축이 가로 2.4 px/m, 세로 12.1 px/m로 세로가 5배 확대되어 있어 5×2 m 차체가 화면에서 가로 12 px × 세로 24 px로 그려졌음. 시뮬레이션·검사 결과와는 무관한 표시 문제.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| episode.gif, candidates.gif를 두 단으로 구성. 위: 기존 개요(300 m 구간, 횡축 확대, 궤적·후보 표시, 차량은 원형 위치 마커). 아래: 실제 비율(1:1 축) 150 m 구간(E 뒤 110 m, 앞 40 m), 차체는 L×W 사각형을 ψ만큼 회전해 표시(접촉 검사와 같은 `scene.body_corners` 사용), 추종 중인 계획은 점선 | `viz.py:_animate/_body` | AI-provisional: 표현 방식 | 해당 없음 |
| scene.png는 횡축 확대 그림이므로 차체를 그리지 않음. 차체처럼 보이던 사각 마커를 원형 위치 마커로 바꾸고 축 라벨에 축척이 아님을 표기 | `viz.py:_point/render_scene` | AI-provisional: 표현 방식 | 해당 없음 |
| GIF 크기 810×234 → 1200×404(candidates는 1200×424) px. 구간·크기는 `viz.py` 상단 상수로 둠 | `viz.py` | AI-provisional | 해당 없음 |

## 시각화: GIF 디자인 정리, 개요에도 차체 사각형 (2026-11-11)

요청: 위(전체)·아래(확대) 두 단 구성은 유지하고 디자인을 다듬을 것, 위에도 축척대로 사각형을 그릴 것. 시뮬레이션·검사 결과와 무관한 표시 변경.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 개요(위)에서도 E, O, S를 원형 마커 대신 L×W 사각형(ψ 회전, `scene.body_corners`)으로 그림. 좌표는 축 단위 그대로이므로 횡축이 확대된(기본 설정에서 ×3.6) 개요에서는 세로로 길어 보임. 확대 배율은 패널 제목에 표기 | `viz.py:_bodies/_animate` | team(요청) / AI-provisional: "축척대로"를 "축 단위 그대로"로 해석 | 해당 없음 |
| 제목 줄을 헤더로 분리: 시각, 차량별 모드·선택 후보(Fallback이면 굵게 Fallback). candidates.gif는 둘째 줄에 후보별 비용(선택은 굵게, infeasible은 글자로 표기). 기존 `*`, `x` 표기는 없앰 | `viz.py:_header/_cost_slot` | AI-provisional: 표현 방식 | 해당 없음 |
| 패널 제목(Overview / Close-up)과 선 범례를 패널 위에 두고, 개요 아래쪽 여백에 확대 구간을 표시 | `viz.py:_panel_title/_closeup_bracket` | AI-provisional: 표현 방식 | 해당 없음 |
| 후보 끝점 라벨은 테두리 칩(선택은 채움). 겹칠 때만 위아래로 옮기고 선택 라벨은 끝점에 둠 | `viz.py:_chips` | AI-provisional: 표현 방식 | 해당 없음 |
| candidates.gif 확대 패널의 추종 계획은 선택 후보와 같은 실선. Fallback cycle은 후보가 기록되어 있어도 추종 중인 Fallback 참조를 두 패널에 점선으로 그림(이전: 후보 기록이 없는 cycle에서만) | `viz.py:render_candidates_gif` | AI-provisional: 표현 방식 | 해당 없음 |
| 도로 색·차선 표기, 글자 크기 단계, 제목 굵기를 공통 스타일로 조정(scene/states/decisions.png에도 적용). 글꼴은 DejaVu Sans 유지(matplotlib 내장, 환경과 무관하게 같은 결과). GIF 크기 1200×446(candidates 1200×476) px | `viz.py:_style/_road` | AI-provisional | 해당 없음 |

## origin/main 기준 동기화 후 로컬 작업 재적용 (2026-11-11)

배경: 로컬 main(93e17df와 커밋하지 않은 작업)과 origin/main(805cf44)이 kinematic bicycle 전환을 따로 구현해 갈라짐. 로컬 작업 전체를 `backup/local-bicycle-wip-20261111`(afea4e9)에 보관하고 main을 origin/main에 맞춘 뒤, 원격에 없는 로컬 작업만 다시 적용.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 차량 모델·제어기·config·50 ms budget은 원격 구현을 그대로 사용. 같은 내용을 다르게 구현한 로컬 코드(`BicycleState`/`measure`, `[controller]`의 `wheelbase`·`l_r`, `Command.a_raw`/`delta_raw`)와 그에 맞춘 test_control·test_scene 재작성본은 가져오지 않음 | `vehicle.py`, `control.py`, `config.py`, `simulation.py` | team(원격 기준 선택) | 해당 없음 |
| 위 두 "시각화" 섹션의 GIF 작업(2단 구성, 헤더, 끝점 칩, L×W 차체 사각형, 공통 스타일)을 원격 `viz.py`에 합침. 원격의 `compute_time.png`와 decisions.png의 이전 쌍 이어 그리기는 그대로 둠 | `viz.py` | team(요청) | 해당 없음 |
| deadline 초과 cycle의 GIF 표시를 새 헤더에 맞춤: 차량별 선택 자리에 굵게 "previous kept", 그 오른쪽에 "deadline missed: 초과한 차량". candidates.gif는 원격과 같이 선택 강조 없이 추종 중인 이전 궤적을 두 패널에 점선으로 그리고 범례에 "kept previous trajectory" 추가. 원격의 제목 문구("deadline missed: previous pair kept", `_status`)는 헤더로 대체 | `viz.py:_header`, `_applied_pair`, `render_candidates_gif` | AI-provisional: 표현 방식 | 해당 없음 |
| steps.npz에 중심 속도 배열 `E_vel`, `O_vel`(v_x, v_y) 추가. `E`, `O`의 4열(p_x, p_y, ψ, v)은 그대로. 위 "v_x, v_y는 기록하지 않음" 행을 대체 | `simulation.py:StepLog` | AI-provisional: 로그 형식(로컬 작업 재적용) | 해당 없음 |
| 테스트 재적용: test_viz.py(새 파일), test_simulation_loop.py 3개(플래너 초기값=측정 중심 속도, 입력 제한, 중심 속도 로그), test_config.py(controller.tex 1절 기본값, 거부되어야 하는 값 5개). `wheelbase`·`l_r`는 원격의 `[vehicle]` 키로 바꿔 씀 | `tests/` | AI-provisional: docs에 있는 성질 확인 | 해당 없음 |
| 가져오지 않음(backup 브랜치에만 있음): `v3.toml`의 `D_obs = 200`, `v_obs = 10`(scenario.tex 기본값 400, 0과 다른 로컬 값), 로컬 docs 수정본(`Appendix.tex` 포함), 로컬 기록 "차량 모델: unicycle → bicycle (docs)"와 "kinematic bicycle 모델 구현" 섹션 | — | team 확인 필요 | 해당 없음 |

미해결:
- 명령 로그의 "before clipping" δ가 원격은 δ_lim 적용 후 값, 로컬 구현은 적용 전 값(arctan 결과)이었음. `simulation.tex` 2절 Log 문구만으로는 정해지지 않음. 현재는 원격 방식.
- 기본 실행 테스트가 실제 계산 시간 때문에 실패함. 이 작업 전 origin/main에서도 같음(전체 실행 5회 모두 1개 또는 4개 실패, test_simulation_loop.py만 실행 3회 중 2회 실패). 원인을 확인한 실행에서는 모두 기본 실행의 cycle 0에서 E의 계산 시간이 63–85 ms로 50 ms를 넘어 t = 0에 Fallback(cause = deadline)으로 들어감(따로 실행하면 cycle 0은 약 21 ms). 전체 실행에서는 `test_same_configuration_reproduces_the_run`의 두 번째 실행에서 발생. 시계를 고정하면 163개 모두 통과.

## 시각화: GIF를 실제 축척 평면도 하나로 재구성 (2026-11-11)

요청: 차량 비율이 맞을 것, 한눈에 다 들어올 것. 시뮬레이션·검사 결과와 무관한 표시 변경. 위 "차체를 실제 비율로 표시", "GIF 디자인 정리" 섹션의 2단 구성(횡축 확대 개요 + 실제 비율 확대)을 대체.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| episode.gif, candidates.gif를 E를 따라가는 평면도 하나로 통합. 두 축의 축척이 같아(등축) 차체(L×W, ψ 회전), 차로 폭, 거리, 궤적이 모두 실제 비율. 횡축 확대는 하지 않음 | `viz.py:_animate`, `_layout` | team(요청: 비율, 한눈에) / AI-provisional: 등축 단일 패널로 해석 | 해당 없음 |
| 화면 범위(E 뒤, 앞 거리)는 run 전체에서 한 번 정해 모든 프레임에 동일. E·O 차체와 그려지는 모든 궤적(추종 궤적, 후보)이 들어가는 범위에 여유 6 m를 더해 5 m 단위로 올림, 상한은 뒤 150 m, 앞 250 m. 기본 장면은 뒤 110 m, 앞 180 m | `viz.py:_view` | AI-provisional | 해당 없음 |
| GIF 폭 1800 px(18 in, 100 dpi). 높이는 화면 범위에 따라 정해짐: 기본 장면 episode 1800×345, candidates 1800×381 px, 축척 약 5.9 px/m(차체 30×12 px, 차로 21 px) | `viz.py:ANIM_WIDTH`, `_layout` | AI-provisional | 해당 없음 |
| 가로축 눈금은 E 기준 상대 거리(50 m 간격). 차선은 도로에 고정된 위치(도색 3 m, 간격 9 m)에 그려 화면이 E를 따라가면 뒤로 흘러감 | `viz.py:_ruler`, `_road` | AI-provisional: 표현 방식 | 해당 없음 |
| 추종 궤적 위에 그 프레임 시각부터 1 s 간격의 계획 위치를 점으로 표시. 이전 궤적을 유지한 cycle에서는 유지된 궤적에서 현재 시각 이후의 위치 | `viz.py:_animate` (`mark`) | AI-provisional: 표현 방식 | 해당 없음 |
| 헤더에 E·O의 속도 v 추가. 화면 밖에 있는 차량은 헤더에 거리와 차로를 글로 표기(예: "outside the view: S 400 m ahead in lane 2") | `viz.py:_header`, `_outside` | AI-provisional: 표현 방식 | 해당 없음 |
| 아래에 타임라인 추가: run 전체에서 E·O가 cycle마다 추종한 후보를 막대로, 프레임 시각을 세로선으로 표시하고 이후 구간은 흐리게. Fallback은 회색 막대, deadline 초과로 이전 쌍을 유지한 cycle은 막대 위 눈금 | `viz.py:_timeline`, `_driven_labels` | AI-provisional: 표현 방식 | 해당 없음 |
| 후보 끝점 라벨이 겹치면 위아래가 아니라 진행 방향으로 밀어 끝점과 같은 차로에 둠 | `viz.py:_chips` | AI-provisional: 표현 방식 | 해당 없음 |
| S가 run 내내 정지해 있으면 범례의 "S predicted" 생략. 애니메이션 글자 크기를 키움(시각 14 pt, 본문 10.5 pt). 도로 색을 조금 어둡게, 차선을 흰색으로 변경(scene.png에도 적용) | `viz.py:render_candidates_gif`, 상단 상수 | AI-provisional: 표현 방식 | 해당 없음 |

한계: 기본 장면은 약 290 m 구간을 등축으로 그리므로 도로가 얇은 띠로 보임(차로 약 21 px). O(초기 100 m 뒤)와 5 s 계획 끝점(최대 172 m 앞)을 한 화면에 넣으면서 실제 비율을 지키려면 피할 수 없음. 화면을 더 좁히거나 횡축을 확대하는 방식은 택하지 않음.

## 시각화: GIF를 확대 평면도 + 전체 범위로 재구성, 타임라인 삭제 (2026-11-12)

요청: 차량이 너무 작고 그림이 가로로 너무 김, 아래 타임라인은 필요 없음, 각 차량의 mode만 확실하게 표시할 것. 세 가지 시안(A 확대 1단, B 확대 + 전체 범위, C 차량별 2단) 중 B를 선택. 시뮬레이션·검사 결과와 무관한 표시 변경. 위 "GIF를 실제 축척 평면도 하나로 재구성" 섹션의 단일 평면도·타임라인을 대체.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| episode.gif, candidates.gif를 헤더 + 확대 평면도 + 전체 범위 평면도로 구성. 두 평면도 모두 E를 따라가고 등축(실제 축척). 타임라인은 삭제 | `viz.py:_animate`, `_layout` | team(B안 선택) | 해당 없음 |
| 확대 평면도는 E 뒤 20 m ~ 앞 60 m로 고정. GIF 폭 1800 → 1280 px, 축척 5.9 → 약 14.9 px/m(차체 30×12 → 74×30 px). 기본 장면 크기 episode 1280×473, candidates 1280×507 px | `viz.py:CLOSE_BEHIND`, `CLOSE_AHEAD`, `ANIM_WIDTH` | team(B안 선택) / AI-provisional: 수치 | 해당 없음 |
| 전체 범위는 이전 단일 평면도와 같은 규칙(E·O 차체와 그려지는 모든 궤적, 상한 뒤 150 m·앞 250 m)에 확대 구간을 항상 포함하도록 하한(뒤 20 m, 앞 60 m)을 추가. 확대 구간을 상자로 표시하고, 차량 이름은 차체 뒤에, 궤적은 가는 선으로만 그림(1 s 위치 표시·후보 라벨 없음) | `viz.py:_view`, `_animate` | AI-provisional | 해당 없음 |
| mode 표시: 헤더에 차량별 배지(OAP는 차량 색 채움, FCP는 차량 색 테두리, Fallback은 빨강 #d03b3b에 ⚠ 표시)와 풀어 쓴 설명(mode 이름 → 추종 후보 이름), 속도. 확대 평면도에서는 E·O 차체 뒤에 같은 배지. 이전 쌍을 유지한 cycle은 유지된 후보를 표시 | `viz.py:_mode`, `_badge`, `_driving`, `_header`, `_mode_tags` | team(mode를 확실하게) / AI-provisional: 표현 방식 | 해당 없음 |
| 헤더에 쓰는 이름: FCP "free cruise", OAP "obstacle-aware", Fallback "max braking in lane", 후보 L "left change", R "right change", K "keep lane", A "accelerate", C "constant speed", D "decelerate". cooperative_decision_making.tex 1·3절 표현을 풀어 쓴 표시용 문구 | `viz.py:MODE_NAMES`, `CANDIDATE_NAMES` | AI-provisional: 표시 문구 | 해당 없음 |
| 확대 구간 밖의 O·S는 벗어난 쪽 가장자리, 그 차량의 횡위치에 거리 표지(예: "◀ O 90 m behind E"). 전체 범위 밖의 차량은 이전처럼 글로 표기하되 위치를 헤더에서 전체 범위 제목 줄로 옮김 | `viz.py:_edge_chips`, `_outside` | AI-provisional: 표현 방식 | 해당 없음 |
| 후보 라벨은 확대 평면도에만 표시: 끝점이 화면 안이면 끝점, 화면 오른쪽으로 나가면 나가는 지점. 겹치면 진행 방향으로(가장자리에서는 안쪽으로) 밀고 가장자리 차량 표지와도 겹치지 않게 함. 화면에 들어오지 않는 후보는 라벨 없음 | `viz.py:_chips` | AI-provisional: 표현 방식 | 해당 없음 |
| deadline 초과 cycle은 확대 평면도 제목 줄에 굵게 "deadline missed: 차량 → previous pair kept". 선 범례는 확대 평면도 아래 오른쪽, 가로축 이름("distance from E [m]")은 제목 줄로 옮김(시안에서는 범례가 제목 줄에 있어 deadline 문구와 겹쳤음) | `viz.py:_panel_title`, `_animate` | AI-provisional: 표현 방식 | 해당 없음 |
| 선 굵기·1 s 위치 표시를 확대 축척에 맞게 키움(추종 1.5 → 2.0, 선택 1.8 → 2.4, 나머지 후보 2.8 → 3.4, 위치 표시 6.5 → 8 pt). 전체 범위에서는 0.55배 | `viz.py:render_gif`, `render_candidates_gif`, `STRIP_LINE` | AI-provisional | 해당 없음 |
| 기존 테스트는 수정·삭제하지 않음. `_layout`의 `"road"` 상자는 전체 범위를 뜻하도록 이름을 유지하고 `"closeup"`을 추가. 타임라인에만 쓰이던 `_runs`는 테스트가 쓰고 있어 남겨 둠(현재 코드에서는 미사용) | `viz.py:_layout`, `_runs`, `tests/test_viz.py` | AI-provisional: 삭제 승인 전 유지 | 해당 없음 |

한계: 확대 평면도에서는 5 s 궤적의 끝(최대 약 170 m 앞)과 20 m보다 뒤에 있는 O가 보이지 않으며, 전체 범위 평면도로 확인해야 함. 전체 범위의 차체는 약 20×8 px. 같은 차로에 겹쳐 있는 궤적(예: 1차로의 E와 O)은 이전과 같이 나중에 그린 선에 가려짐.

## 시각화: 전체 범위에 후보 라벨 추가, `_runs` 삭제 (2026-11-12)

요청: E·O의 후보 궤적 3개씩이 이전처럼 구분되어 보일 것, `_runs`는 타임라인 전용이 확실하면 삭제. 바로 위 섹션의 "전체 범위는 후보 라벨 없음"과 "`_runs`는 남겨 둠" 두 항목을 대체. 백업 커밋 0c84e1c 이후의 변경.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| candidates.gif의 전체 범위 평면도에도 후보 라벨을 표시. 규칙은 확대 평면도와 같음(끝점, 화면 오른쪽으로 나가면 나가는 지점, 겹치면 진행 방향으로 밀기). 띠의 차로 높이(약 15 px)에 맞춰 글자 7 pt, 간격 12 pt(이전 단일 평면도와 같은 값) | `viz.py:_chips`, `render_candidates_gif`, `STRIP_CHIP`, `STRIP_CHIP_PITCH` | team(요청) / AI-provisional: 크기 | 해당 없음 |
| `_runs` 삭제. 사용처는 삭제된 `_timeline` 한 곳과 테스트 한 줄뿐이었음(642ce14 기준 확인). `test_timeline_labels_follow_kept_and_fallback_cycles`에서는 `_runs` import와 마지막 assert 한 줄만 삭제하고 `_driven_labels` 검사 두 줄과 테스트 이름은 그대로 둠 | `viz.py`, `tests/test_viz.py` | team(승인) | 해당 없음 |

## 시각화: candidates.gif 후보 선 모양 정리 (2026-11-12)

요청: candidates.gif의 후보 선이 어색해 보이므로 그 부분만 수정. 원인: 선택되지 않은 후보가 굵은 반투명 점선(3.4 pt, alpha 0.45)이어서 (1) 선택 후보 실선과 같은 경로에 겹치면 구슬처럼 보이고 (2) 점선끼리 겹치면 위상이 엇갈려 얼룩지며 (3) E·O가 같은 차로에 있으면 나중에 그린 O의 선이 E의 선을 덮었음. episode.gif, 라벨, 헤더, S 예측선, Fallback·유지 궤적 점선은 변경 없음.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 선택 후보는 굵은 실선(2.6 pt, 끝 둥글게), 선택되지 않은 feasible 후보는 그 아래에 가는 실선(1.8 pt). 이전의 "점선을 실선보다 굵게"(후보 궤적 GIF 섹션)를 대체 | `viz.py:render_candidates_gif` | team(요청) / AI-provisional: 표현 방식 | 해당 없음 |
| 선택되지 않은 후보의 색은 반투명 대신 불투명한 연한 색(차량 색 60% + 도로 색 40%). 겹쳐도 진해지지 않음 | `viz.py:_tint`, `OTHER_TINT` | AI-provisional | 해당 없음 |
| E·O의 선이 겹칠 때는 그 프레임에서 앞에 있는 차량의 선을 위에 그림. 각 차량의 선이 자기 차체에서부터 보이고, 뒤 차량의 선은 앞 차량 뒤쪽까지만 보임(1 s 위치 표시와 끝점 라벨은 그대로 보임) | `viz.py:render_candidates_gif`, `LAYER` | AI-provisional | 해당 없음 |

참고: K 후보와 Fallback 참조는 차량이 차로 사이에 있을 때에도 차로 중심선 위에서 시작하는 것으로 그려짐. 저장된 궤적(steps.npz `candidates`, `planned`)을 그대로 그린 것이며 시각화에서 바꾸지 않음.

## 다중 비통신 차량(추가 장애물) 지원과 시나리오 다양성 테스트 (2026-11-30)

요청: 1차로·3차로에 여러 장애물을 두고 다양한 시나리오로 테스트. docs 범위 밖의 확장임: scenario.tex 1절은 "There is no other traffic", simulation.tex 2절의 접촉 검사는 "each pair of E, O, S"로 적혀 있음. planner·선택 로직은 변경하지 않았고(이미 장애물 목록을 받음, Q10·Q11), 장면·로그·표시만 확장. 브랜치 `feat/multi-obstacle-scenarios`.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 기존 S 키(`D_obs`, `v_obs`, `lane_S`)는 그대로 두고 `scene.extra_obstacles`를 추가. 기본값 `[]`, 항목은 `{lane, D, v}`(D는 E 초기 중심 기준 p_x, v는 등속). 추가 장애물도 크기 `L_S × W_S`, 차로 유지, psi = 0 | `config.py:ExtraObstacle`, `SceneConfig.extra_obstacles`, `configs/v3.toml`, `scene.py:initial_state` | team(config 형태 선택) | 미반영(scenario.tex에 다중 장애물 없음) |
| 검증은 S와 같은 수준: 배열이어야 하고 각 항목의 키는 정확히 `lane`, `D`, `v`; `lane`은 1·2·3, `D`는 유한, `v ≥ 0`. `v`의 상한과 장애물끼리의 겹침은 검사하지 않음 | `config.py:ExtraObstacle`, `_extra_obstacle` | AI-provisional(S의 기존 검증을 따름) | 미반영 |
| 추가 장애물의 이름은 config 순서대로 S1..Sn, 기존 S는 그대로 | `scene.py:obstacle_names` | AI-provisional(계획 승인) | 해당 없음 |
| 접촉 기록은 E-O, 그리고 E·O 대 각 장애물만. 장애물끼리는 기록하지 않음. `contact` 열 순서는 E-O, E-S, O-S, E-S1, O-S1, …; 추가 장애물이 없으면 기존 3열과 같음. `metrics.json`의 `first_contact` 키도 같은 순서 | `scene.py:contact_pairs`, `contacts`, `simulation.py:StepLog`, `summary` | team | 미반영(simulation.tex 2절은 E, O, S만) |
| randomization을 켜도 추가 장애물은 흔들지 않음(난수 추출 순서 불변) | `scene.py:sample_scene` | team | 미반영 |
| 추가 장애물의 상태는 `steps.npz`의 `S_extra`(state, 장애물, (p_x, p_y, v_x))에 기록. 기존 `S`는 (state, 3) 그대로 | `simulation.py:StepLog` | AI-provisional | 미반영 |
| 그림과 GIF는 추가 장애물을 기존 S와 같은 모양(색, 크기 `L_S × W_S`, 이름 라벨, 화면 밖 표지, 예측선)으로 그리기만 함. S만 있는 실행의 그림은 변경 없음(`01_Nominal`을 변경 전후로 렌더링해 PNG 4장과 GIF 2개가 픽셀 단위로 같음을 확인). `S_extra`가 없는 이전 출력 폴더도 그대로 그려짐. 장애물이 많을 때의 표시(같은 차로의 화면 밖 표지가 차체를 가림, 예측선 겹침, 범례 문구 "S predicted")는 정하지 않고 남겨 둠 | `viz.py:_obstacle_states`, `_obstacles`, `_bodies`, `render_scene`, `render_states`, `_beyond`, `_edge_chips`, `render_candidates_gif` | AI-provisional(계획 승인) / 혼잡한 경우의 표시는 팀 선택 필요 | 해당 없음 |
| 시나리오는 FCP–OAP 배치만 구성(한 시점에 E·O 중 한 대만 자기 차로 앞에 비통신 차량). 실행 중 OAP–OAP가 되면 기존대로 중단되며 결과에는 "중단"으로만 기록 | `tests/test_multi_obstacle_loop.py:SCENARIOS` | team | 해당 없음(OAP–OAP는 cooperative_decision_making.tex의 TODO) |
| 합격 기준: 탐색 실행 결과(접촉, Fallback, 선택 쌍, 중단)는 보고만 하고, pytest는 docs에 적힌 성질만 검사. "접촉 없음"과 기대 거동은 검사하지 않음 | `tests/test_multi_obstacle.py`, `tests/test_multi_obstacle_loop.py` | team | 해당 없음 |
| 폐루프 시나리오 테스트는 `run_simulation(config, clock=lambda: 0.0)`으로 시계를 주입. 계산 시간이 50 ms budget에 가까워 부하에 따라 Fallback으로 빠지는 것을 막기 위함(deadline 동작은 `test_time_budget.py`가 검사) | `tests/test_multi_obstacle_loop.py` | AI-provisional | 해당 없음 |

## 협력 데모 10개와 무통신 대조군 (2026-11-30)

요청: 통신 차량과 장애물이 있는 장면에서 협력의 효과를 보여주는 데모 10개. 최종 목표는 "지연이 조금 있어도 통신이 무통신보다 서로에게 낫다"를 보이는 것. 코드·테스트·docs·`v3.toml`은 변경하지 않았고, CLI `--set`으로 값을 덮어써 `outputs/demoNN_…`(V2V)와 `outputs/demoNN_nocomm`(대조군)을 만듦. 실행별 전체 설정은 각 폴더의 `metrics.json`에 있음.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 데모 구성 원칙: 장애물은 고정하고 상대 차량의 상황만 한 가지씩 바꿈. 각자 최선이 충돌하는 경우, 해법이 달라지는 경우, 한계(Fallback), 도움받는 쪽이 E인 경우와 O인 경우를 모두 포함 | `outputs/demo01_…`–`demo10_…` | team(구성 승인) | 해당 없음 |
| 무통신 대조군의 정의: 상대 차량 자리에 같은 초기 위치·속도의 등속 비통신 차량(`scene.extra_obstacles`)을 두고, 실제 상대 차량은 300 m 앞으로 보내 관여하지 않게 함. 01–06·09·10은 `D_O=-300`, `v0_O=30`, 대역 `{lane=1, D=−(원래 D_O), v=(원래 v0_O)}`. 역할 반전 07·08은 실제 E를 원점에 두고 나머지를 300 m 뒤로 옮김(`lane_S=1`, `D_obs=-180`, `D_O=300+(원래 D_O)`, 대역 `{lane=2, D=-300, v=30}`) | `outputs/demoNN_nocomm` | team(대조군 포함과 방식 선택) | 미반영(docs에 무통신 비교 없음) |
| 대조군의 한계는 정하지 않고 남겨 둠: 대역 차량은 반응하지 않고 E·O는 그 등속 운동을 정확히 예측함. 300 m 거리와 실제 상대 차량의 속도 30 m/s는 관여를 막기 위한 값 | — | AI-provisional | 해당 없음 |
| V2V 대 무통신 평가 기준: 접촉이 있으면 최하, Fallback에 들어갔으나 접촉이 없으면 그다음, 정상 주행이 가장 위. 둘 다 정상 주행이면 막힌 차량(자기 차로 앞에 비통신 차량이 있는 쪽)이 종료 시점에 선호 차로에 있는지로 가르고, 그것도 같으면 "같음". 주행 거리·최저 속도 등은 참고 수치로만 적고 판정에 쓰지 않음 | 평가(저장소 밖 스크립트) | team | 미반영(docs에 평가 기준 없음) |
| 둘 다 정상 주행일 때 E·O의 cost 합으로 비교하는 방식은 시도 후 채택하지 않음. 시도한 계산: docs의 후보 cost 식을 실제 주행 궤적 전체(15 s, h=0.1 s 표본, N=150)에 한 번 적용, 무통신에서는 대역 차량을 상대 차량으로 계산. 채택하지 않은 이유: 눈으로 보아 차이가 없는 실행(01, 05, 09)이 작은 cost 차이로 갈림(09는 횡가속도 순간 최댓값 차이가 판정을 좌우) | 평가(저장소 밖 스크립트) | team(불채택) | 해당 없음 |
| `demo08_nocomm`은 비교에서 보류: O가 2차로에 완전히 들어가기 전에(S 뒤 27 m) 다시 좌측 변경을 골라 S를 S자로 지나감. 무통신에서는 2차로 앞차가 비통신이라 O가 OAP로 남아 L 후보가 있고, V2V에서는 앞차가 통신 차량 E라 FCP가 되어 차선 변경 후보가 없음 | `outputs/demo08_nocomm` | team(이상 지적) / 원인 설명은 AI 확인 | 해당 없음 |

V2V 데모가 기본값에서 덮어쓴 값(`scene.`):

| 폴더 | 덮어쓴 값 |
|---|---|
| `demo01_baseline_no_conflict` | `D_obs=120` |
| `demo02_O_yields_decel` | `D_obs=120`, `D_O=20`, `v0_O=33` |
| `demo03_O_yields_accel` | `D_obs=120`, `D_O=-10`, `v0_O=32` |
| `demo04_E_goes_right` | `D_obs=120`, `D_O=0`, `v0_O=30` |
| `demo05_E_boxed_in` | demo04 + `extra_obstacles`: 3차로 D=20, −10, −40, −70, v=30 |
| `demo06_moving_obstacle` | demo02 + `v_obs=15` |
| `demo07_E_helps_O` | `lane_S=1`, `D_obs=120`, `D_O=10`, `v0_O=30` |
| `demo08_O_waits_then_merges` | `lane_S=1`, `D_obs=120`, `D_O=0`, `v0_O=30` |
| `demo09_replan_L_to_R` | `D_obs=150`, `D_O=60`, `v0_O=40` |
| `demo10_limit_fallback` | `D_obs=120`, `D_O=60`, `v0_O=40` |

### 평가 기준 3단계 변경: 종료 차로 → E+O cost 합 (2026-11-30)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| V2V 대 무통신 평가 기준을 바꿈: 1) 접촉 최하, 2) Fallback(접촉 없음) 그다음은 그대로. 3) 같은 등급이면 E와 O의 실현 cost 합이 낮은 쪽이 유리(이유: cost에 선호 차로 항이 이미 들어 있음). 앞의 "종료 시점 선호 차로" 기준과 "cost 합 불채택" 결정을 대체함 | `outputs/demo_comparison/evaluate_cost.py` | team | 미반영 |
| 실현 cost 계산: docs 후보 cost 식을 주행 궤적 전체(15 s, h=0.1 s 표본, N=150)에 한 번 적용. 가속도는 기록된 중심 속도의 차분, slack은 s = max(\|a\| − a_soft, 0). 무통신에서는 등속 대역 차량을 상대 차량으로 계산 | 같은 파일 `realized_cost` | AI-provisional(앞서 시도한 방식 재사용) | 해당 없음 |
| cost 합 차이가 1 미만이면 "같음"(같은 실행끼리의 계산 오차 약 1e-11과 1주기 deadline 초과로 생기는 약 0.005 차이를 흡수) | `outputs/demo_comparison/evaluate_cost.py:SAME_TOL` | team(1e-6, 1, 20 중 선택) | 해당 없음 |

### 랜덤 장면 40개 추가와 50개 비교 (2026-11-30)

요청: 01–10에 랜덤 장면 40개(11–50)를 더해 V2V와 무통신을 50개로 비교. 코드·테스트·docs·`v3.toml`은 변경하지 않음. 폴더는 `outputs/demoNN_random_E|O`(V2V)와 `outputs/demoNN_nocomm`, 생성·실행·판정 스크립트와 장면 목록·판정 표는 `outputs/demo_comparison/`.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 랜덤 장면 생성: 고정 seed 20261130, E가 막힌 장면 20개와 O가 막힌 장면 20개. 막힌 차량 25–35 m/s, S는 막힌 차량 앞 80–220 m(절반 정지, 절반 5–20 m/s), 상대 차량은 막힌 차량의 60 m 앞–120 m 뒤에서 25–40 m/s, 3차로 비통신 차량 0–3대(−80–200 m, 15–35 m/s). 같은 차로 초기 간격 20 m 이상, 등속으로 10 s 안에 S에 닿는 장면만 사용. 비통신 차량은 3차로에만 두어 OAP–OAP 중단을 피함 | `outputs/demo_comparison/gen_scenes.py` | AI-provisional(사용자는 "랜덤 배치"만 지정) | 해당 없음 |
| 무통신 대조군은 01–10과 같은 방식. O가 막힌 장면은 07·08처럼 실제 E를 원점에 두고 나머지를 300 m 뒤로 옮김 | 같은 파일 `overrides` | team 방식을 AI가 적용 | 미반영 |
| 무통신 실행에서 세는 접촉은 막힌 차량의 접촉만. 300 m 떨어진 실제 상대 차량의 접촉(Fallback으로 멈춘 실제 상대를 등속 대역이 들이받는 경우 등)은 장면 구성의 부산물로 보고 제외 | `outputs/demo_comparison/evaluate50.py` | AI-provisional | 해당 없음 |
| 실행은 CLI로 하나씩 순서대로(50 ms 실시간 budget). 6개 실행에서 deadline 초과 1주기씩 있었고, 시계를 멈춘 메모리 내 시험 실행과 비교해 해당 1주기 외에는 선택 결과가 같았음 | `outputs/demo_comparison/run_random.py` | AI | 해당 없음 |

## 통신 지연 τ 추가 (2026-12-01)

요청: 첨부 논문(Wang et al., "Multi-Vehicle Conflict Management With Status and Intent Sharing Under Time Delays", IEEE T-IV 2023)의 통신 지연만 상수 τ로 넣고 config에서 지정. 논문의 자기 차량 지연 σ 모델과 goal-oriented controller는 넣지 않음. 브랜치 `feat/comm-delay`(`feat/multi-obstacle-scenarios` 6e91a47에서 분기).

docs 범위 밖의 확장임. docs는 지연이 없다고 적혀 있고 수정하지 않았음: `system_overview.tex` Assumptions("exchanged information is complete and delay-free"), `cooperative_decision_making.tex` Assumptions("zero communication delay"), `simulation.tex` 1절("exchanged without delay"), Step 3("starts from the measured state"), Step 5("t_0 = t_m"). 기본값 τ = 0에서는 docs의 동작 그대로임.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| config에 `[communication] tau` 추가, 기본값 0.0. 0 ≤ τ ≤ `planner.h`이고 `scene.dt_sim`의 정수배여야 하며 벗어나면 ValueError | `config.py:CommunicationConfig`, `Config.__post_init__`, `configs/v3.toml` | team | 미반영 |
| τ의 정의: V2V 통신 지연만이며 계산 시간은 포함하지 않음. t_m에 계획한 후보를 t_m에 송신한 것으로 보고 t_m+τ에 도착·전환함. 같은 날 먼저 정한 "측정부터 전환까지의 전체 지연(계산 + 채널)" 정의를 대체함. 코드 동작은 바꾸지 않고 정의 문구만 수정 | `configs/v3.toml` 주석, `config.py:CommunicationConfig`, `simulation.py` 모듈 설명 | team | 미반영 |
| 협력 방식은 동기: t_m에 계획·송신, t_m+τ에 두 차량이 같은 데이터로 같은 쌍을 선택하고 그 시각부터 추종(t0 = t_m+τ). [t_m, t_m+τ)에는 그때까지의 궤적을 계속 추종. τ = h이면 다음 cycle 시작에서 전환을 먼저 하고 계획함 | `simulation.py:run_simulation` (`pending`, `switch`) | team | 미반영 |
| 계획 시작점은 t_m+τ의 예측 상태: 측정 상태를 추종 중인 궤적의 그 구간 가속도 (a_x, a_y)로 τ 전파. 횡방향은 p_y + v_y τ + ½ a_y τ², v_y + a_y τ. ψ, v는 측정값 그대로(planner가 쓰지 않음). mode, current lane, tie-break의 p_x도 예측 상태로 정함 | `simulation.py:predict_start` | team / 횡방향 식과 ψ·v 처리는 AI-provisional(계획 승인) | 미반영 |
| 예측 종방향 속도는 차량 모델(simulation.tex 2절)과 같은 식으로 제한: v_x⁺ = clip(v_x + a_x τ, 0, `scene.v_max`), p_x⁺ = p_x + ½(v_x + v_x⁺) τ. 범위 안에서는 p + vτ + ½aτ²와 같음. 이유: 제한하지 않으면 v_x,0가 0 미만이거나 v_x_max 초과일 때 FCP 후보 A·C·D가 모두 infeasible이 되어 Fallback에 들어감(planner에 직접 넣어 확인) | `simulation.py:predict_start` | team | 미반영 |
| 비통신 차량(S, 추가 장애물)도 계획 시 등속으로 τ 전파 | `simulation.py:run_simulation` (`step_obstacle` 재사용) | AI-provisional(계획 승인) | 미반영 |
| 초기 구간 [0, τ)는 초기 속도로 현재 차로 중심을 따라가는 등속 참조를 추종. deadline 규칙의 "이전 궤적"으로 치지 않음(cycle 0이 deadline을 넘기면 τ에 Fallback) | `cooperation.py:cruise_trajectory`, `simulation.py:run_simulation` (`active`, `timed`) | team | 미반영 |
| 50 ms deadline은 계산 시간(계획 + 선택)만 비교하고 τ는 포함하지 않음. 초과 시 이전 쌍을 유지하는 조건은 그 쌍이 [t_m+τ, t_m+τ+h]를 덮는 것 | `simulation.py:run_simulation` (`covers_next_period(timed, t_m + tau, P)`) | AI-provisional(계획 승인) | 미반영 |
| Fallback(F = ∅ 또는 deadline)은 t_m+τ에 두 차량이 함께 진입. 진입 시 참조와 차로 중심은 t_m+τ의 측정 상태로 정하고 t0 = t_m+τ. 이후에는 이전과 같이 매 t_m에 측정 상태로 다시 만들고 t0 = t_m(Q9). `fallback_time` = t_m+τ. τ = h이고 마지막 cycle의 결정이 Fallback이면 `fallback_time` = T_sim으로만 기록됨 | `simulation.py:run_simulation` (`switch`, `fallback_reference`) | AI-provisional(계획 승인) | 미반영 |
| 로그: `cycles.json`의 각 cycle에 `t_effective` 추가(계획 cycle은 t_m+τ, Fallback 진입 뒤의 cycle은 t_m). `steps.npz`의 `planned[m]`은 cycle m의 결정으로 t_effective부터 추종되는 궤적(τ = 0에서는 이전 의미와 같음) | `simulation.py:run_simulation`, `SimulationResult.planned` | AI-provisional: 로그 형식 | 해당 없음 |
| 무통신 대조군은 τ = 0으로 실행(통신이 없으므로) | 평가 규칙 | AI-provisional(계획 승인) | 미반영 |
| 테스트는 새 파일에만 추가하고 기존 테스트와 기대값은 바꾸지 않음. 시계를 주입해 계산 시간의 영향을 뺌 | `tests/test_comm_delay.py` | AI-provisional | 해당 없음 |

확인한 것:
- τ = 0 동등성: HEAD(6e91a47) 사본과 새 코드를 시계 고정으로 실행해 기본 장면, demo02, demo09, demo10의 `steps.npz` 배열 13개와 cycle 기록·요약이 완전히 같음(cycle 기록은 새 키 `t_effective`를 빼고 비교).
- 시계 고정 실행(15 s), τ를 0.01 s 간격으로 0–0.10 s:

| 장면 | τ = 0 | τ = 0.01–0.04 | τ = 0.05–0.09 | τ = 0.10 |
|---|---|---|---|---|
| demo02 (O가 감속해 양보) | 정상, E 1차로 | τ = 0과 같은 결과 | Fallback(F = ∅, 1.27–2.55 s). 0.07만 접촉 없음, 나머지는 E–S 접촉(4.07–4.86 s) | 정상이나 다른 해: E가 3차로로 감(R,C) |
| demo09 (L에서 R로 재계획) | 정상, E 3차로 | 같은 결과 | 같은 결과 | 같은 결과 |
| demo10 (한계, Fallback) | Fallback 1.2 s, 접촉 없음 | Fallback 1.11–1.14 s, 접촉 없음 | Fallback 1.75–1.89 s, E–S 접촉(4.53–4.71 s) | Fallback 2.1 s, E–S 접촉 4.33 s |

- 전환 시각의 예측 오차(선택 궤적의 k = 0 점과 그 시각 실제 상태의 차)는 세 장면 모두 τ = 0.1에서 p_x 최대 1.1 mm, p_y 최대 7.7 mm(L·R 후보). 예측 속도 제한이 걸린 cycle은 없었음.
- demo02가 τ ≥ 0.05에서 깨지는 원인(τ = 0.05 실행의 cycle 기록으로 확인): 이 장면은 τ = 0에서도 F의 쌍이 (L,D) 하나뿐이고 E–O 종방향 간격이 d_x = 15 m보다 0.2–0.9 m 큰 상태로 진행함. 지연이 있으면 같은 시각의 간격이 더 작아져(cycle 25에서 15.40 m → 15.28 m) cycle 25에 F = ∅가 됨. 이후 E가 2차로에서 최대 감속하지만 S까지 거리가 모자라 접촉함.
- CLI 실행(실시간 50 ms budget, deadline 초과 0회)은 시계 고정 결과와 같음: `outputs/tau0.10/demo02_O_yields_decel`, `outputs/tau0.10/demo09_replan_L_to_R`, `outputs/tau0.10/demo10_limit_fallback`, `outputs/tau0.05/demo02_O_yields_decel`(지연 실행은 기존 평가 스크립트의 `outputs/demoNN_*` 검색에 걸리지 않도록 `outputs/tau<τ>/` 아래에 둠).

한계:
- 결과 해석 범위: 지연이 알려진 상수이고 τ ≤ h이며 두 차량이 같은 시각에 전환한다는 전제임. 패킷 손실, 지연 변동, 미지의 지연은 다루지 않음. 논문은 통신 지연 구간의 상대 차량 상태를 불확실 구간으로 다루므로 방식이 다름.
- τ 범위 제한(0 ≤ τ ≤ h, dt_sim의 정수배)의 이유는 구현 구조임. 물리적 근거는 없음.
  - τ ≤ h: 적용 대기 중인 결정을 담는 자리(`pending`)가 하나뿐임. τ ≤ h이면 cycle m의 결정이 늦어도 t_{m+1}에 적용된 뒤 cycle m+1이 계획하므로 대기 결정이 둘 이상 쌓이지 않음. `predict_start`도 [t_m, t_m+τ)가 추종 궤적의 한 구간(가속도 일정) 안에 든다고 가정함. τ > h를 다루려면 결정 큐와, 대기 중인 궤적으로 바뀐 뒤까지 이어지는 상태 예측이 필요함.
  - dt_sim의 정수배: 전환은 시뮬레이션 step 경계(`switch_step = round(τ/dt_sim)`)에서만 일어남. 정수배가 아니면 실제 전환 시각은 반올림된 값이 되지만 계획 시작점과 t0는 정확한 t_m+τ를 써서 둘이 어긋남. 반올림으로 넘기지 않고 config에서 거부함.
- 계산 시간은 지연에 들어가지 않음: 계획·선택에 걸린 시간(최대 50 ms budget)은 deadline 판정에만 쓰이고 전환 시각을 늦추지 않음(τ = 0에서 t_m에 바로 적용하는 기존 동작과 같은 가정). 실제로 계산을 마친 뒤 송신한다면 전환은 t_m + 계산 시간 + τ가 되므로, 같은 τ에서 실제 전체 지연은 이 시뮬레이션보다 큼.
- 자기 상태 예측은 추종 궤적의 참조 가속도만 사용하고 제어기의 PD 보정항은 넣지 않음. 논문 식 37–39는 포화된 명령 이력을 적분하므로 이 구현은 근사임.
- 시각화는 수정하지 않음. τ > 0에서 `episode.gif`와 `candidates.gif`는 `planned[m]`과 후보를 t_m 프레임에 그리므로 차량보다 약 v·τ(30 m/s × 0.1 s = 3 m) 앞에서 시작하고, 1 s 위치 표시도 τ만큼 밀림. τ = h이면 헤더의 추종 후보가 한 cycle 어긋남. Fallback 음영은 `t`부터 칠해져 τ만큼 이름.
  - 계획 궤적이 t_m+τ의 예측 상태에서 시작하는 것은 지연을 그대로 보여주는 의도된 표시로 보고 수정하지 않기로 함(team, 2026-12-02). τ = h에서 헤더의 추종 후보가 한 cycle 어긋나는 문제는 τ = h를 쓸 때 다시 검토함.
- 이 절에서 비교한 장면은 demo02, demo09, demo10 세 개뿐임. 50개 장면의 τ = 0.05 비교는 아래 "50개 장면 τ = 0.05 비교" 절에 있음.

미해결(팀 결정 필요):
- 여유가 작은 장면(demo02)에서 τ ≥ 0.05이면 Fallback과 접촉이 생김. 지연을 고려해 여유(m_x 등)나 선택 규칙을 바꿀지, 이 결과를 그대로 한계로 보고할지.
- demo02는 τ = 0.05–0.09에서 깨지고 τ = 0.10에서는 다른 해(E가 3차로)로 정상 주행함. 결과가 τ에 대해 단조롭지 않으므로 "τ = 0.1에서 문제없음"만으로 더 작은 지연에서도 안전하다고 할 수 없음.

## outputs/ 데모 폴더 정리 (2026-12-01)

요청: 데모 실행 폴더를 조건별 폴더로 정리. 폴더 이름은 그대로이고 위치만 바뀜. 위 항목들의 옛 경로는 아래처럼 읽음.

| 조건 | 옛 경로 | 새 경로 |
|---|---|---|
| 무통신 | `outputs/demoNN_nocomm` | `outputs/nocomm/demoNN_nocomm` |
| V2V, τ = 0 | `outputs/demoNN_…` | `outputs/tau0.00/demoNN_…` |
| V2V, τ > 0 | `outputs/tau<τ>/demoNN_…` | 변경 없음 |

`outputs/demo_comparison/`의 `evaluate50.py`, `evaluate_cost.py`, `evaluate3.py`, `metrics.py`, `run_tau.py`, `run_random.py`, `run_demos.sh`는 새 경로를 읽고 쓰도록 수정함(AI). 판정 계산은 바꾸지 않음.

## 50개 장면 τ = 0.05 비교 (2026-12-01)

요청: τ = 0.05로 기존 50개 장면을 실행하고 무통신, V2V τ = 0, V2V τ = 0.05를 비교하는 표 작성. 코드·테스트·docs·`v3.toml`은 변경하지 않음.

| 결정 | 위치 | 누가 | docs 반영 |
|---|---|---|---|
| 실행: `outputs/tau0.00/demoNN_…/metrics.json`의 장면 설정을 그대로 읽고 `communication.tau=0.05`만 추가해 CLI로 하나씩 실행(50 ms 실시간 budget). 결과는 `outputs/tau0.05/demoNN_…`(같은 폴더 이름). demo02는 앞서 같은 설정으로 실행한 폴더를 그대로 씀 | `outputs/demo_comparison/run_tau.py` | AI | 해당 없음 |
| 3종 비교: 기존 기준(접촉 < Fallback < 정상, 같은 등급이면 E+O 실현 cost 합, 차이 1 미만은 같음, 무통신은 막힌 차량의 접촉만, demo08은 무통신 비교에서 보류)을 세 실행의 각 쌍에 적용 | `outputs/demo_comparison/evaluate3.py` | AI(기준은 team 것을 그대로 사용) | 미반영 |
| 실현 cost의 가속도·slack 항 샘플 위상: 기본값은 각 실행의 전환 시각(τ + k·h), `--phase zero`는 기존처럼 k·h. 두 결과를 모두 남김 | `evaluate3.py --phase` | AI-provisional(팀 결정 필요) | 미반영 |

샘플 위상을 나눈 이유(검증함): 실현 cost는 h마다의 속도 차분으로 가속도를 구함. 궤적은 t_m + τ에 바뀌므로 τ = 0.05 실행을 k·h에서 샘플하면 전환 사이를 지나가 같은 움직임인데도 가속도·slack 항이 작게 나옴. demo04에서 τ = 0 실행을 k·h + 0.05에서 샘플한 값(가속도 37.4, slack 63.4)과 τ = 0.05 실행을 k·h에서 샘플한 값(38.5, 63.8)이 같고, 반대 조합도 같음(45.4, 128.5 대 46.2, 129.1). k·h 샘플에서는 둘 다 정상인 45개 장면 중 43개에서 τ = 0.05의 cost가 30 이상 낮게 나오고(중앙값 −76.5), 전환 시각 샘플에서는 39개가 차이 5 미만(중앙값 −0.5)임.

결과(CLI 실행 50개, 모두 종료 코드 0, deadline 초과는 demo24에서 1주기):

| | 접촉 | Fallback(접촉 없음) | 정상 |
|---|---|---|---|
| 무통신 | 9 | 1 | 40 |
| V2V τ = 0 | 0 | 2 | 48 |
| V2V τ = 0.05 | 3 | 2 | 45 |

| 비교 | 위상 | 앞쪽 우세 | 뒤쪽 우세 | 같음 | 보류 |
|---|---|---|---|---|---|
| τ = 0 대 무통신 | (둘 다 τ = 0) | 23 (접촉 9, cost 14) | 9 (Fallback 1, cost 8) | 17 | 1 |
| τ = 0.05 대 무통신 | 전환 시각 | 28 (접촉 9, cost 19) | 15 (접촉 3, Fallback 1, cost 11) | 6 | 1 |
| τ = 0.05 대 무통신 | k·h | 42 (접촉 9, cost 33) | 7 (접촉 3, Fallback 1, cost 3) | 0 | 1 |
| τ = 0.05 대 τ = 0 | 전환 시각 | 23 (cost) | 17 (접촉 3, Fallback 1, cost 13) | 10 | 없음 |
| τ = 0.05 대 τ = 0 | k·h | 45 (cost) | 5 (접촉 3, Fallback 1, cost 1) | 0 | 없음 |

- 무통신에서 접촉한 9개 장면(03, 07, 16, 17, 22, 23, 34, 43, 50)은 τ = 0.05에서도 모두 정상.
- τ = 0.05에서 등급이 내려간 장면 4개(모두 `no_feasible_pair`, 무통신에서는 모두 정상): demo02(정상 → 2.55 s Fallback, 4.07 s E–S 접촉), demo10(1.20 s Fallback → 1.75 s Fallback, 4.71 s E–S 접촉), demo13(정상 → 1.65 s Fallback, 2.96 s O–S 접촉), demo37(정상 → 4.25 s Fallback, 접촉 없음).
- demo06은 등급은 같지만 E가 좌측 변경 도중 우측으로 바꿔 cost가 약 400 높아짐((L,D) 26주기 → (K,C) 7 → (R,C) 27).
- 원인 확인 범위: demo02, demo06, demo37은 E와 O의 후보가 각각 feasible인데 (L,D) 쌍이 25–26주기째에 F에서 빠짐(쌍 간 거리 검사). demo13은 O의 유일한 후보 R이 1.6 s에 solver infeasible이 됨(K는 처음부터 infeasible). 전환 시각의 횡방향 예측 오차는 작음(demo13 p_y 0.7 mm·v_y 0.03 m/s 이하, demo37 3.9 mm·0.16 m/s 이하). demo13과 demo37에서 어느 제약이 걸렸는지는 확인하지 않음.
- 전환 시각 샘플에서도 둘 다 정상인 장면의 cost 차이 29개가 1–5 사이임(τ = 0.05 실행은 차분 구간이 149개로 하나 적음). 허용 오차 1로 가른 "cost" 판정 중 이 범위의 것은 우열로 읽기 어려움.

산출물: `outputs/demo_comparison/compare_tau0.05.md`·`verdicts_tau0.05.csv`(전환 시각 샘플), `compare_tau0.05_phase_zero.md`·`verdicts_tau0.05_phase_zero.csv`(k·h 샘플).

미해결(팀 결정 필요):
- 지연 실행의 실현 cost를 어느 위상에서 샘플할지(전환 시각 / k·h / 다른 정의). 이에 따라 cost 판정 수가 크게 달라짐.
- τ = 0.05 대 τ = 0처럼 차이가 작은 비교에 허용 오차 1을 그대로 쓸지.
- 지연으로 등급이 내려간 4개 장면을 한계로 보고할지, 지연을 고려해 여유나 선택 규칙을 바꿀지(위 "통신 지연 τ 추가" 절의 미해결 항목과 같음).

## 무통신 실행 `communication.enabled = false` (2026-12-02)

요청: 무통신 대조군의 충돌 원인을 보던 중, 등속 대역 차량이 반응하지 않아 뒤에서 들이받는 접촉(nocomm 17, 34, 43, 50)과 대역이 멈춘 실제 상대를 들이받는 접촉이 대조군 구성의 결과임을 확인. 팀이 "두 차량이 각자 planner로 달리되 교환만 하지 않는" 방식(A안)을 선택하고 코드 수정을 요청. 브랜치 `feat/nocomm-baseline`(`feat/comm-delay` 04166f2에서 분기).

docs 범위 밖의 확장임. docs는 V2V 교환과 공동 선택만 정의하며 수정하지 않았음. 기본값 `enabled = true`에서는 기존 동작 그대로임(저장된 V2V 실행 3개 `tau0.00/demo03`, `tau0.00/demo05`, `tau0.05/demo02`를 시계 고정으로 다시 실행해 `steps.npz`의 모든 배열이 같음을 확인).

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 무통신 대조군의 정의를 바꿈: 두 차량을 원래 위치에 두고 둘 다 자기 planner로 주행, 궤적 교환과 쌍 선택 없음. 앞의 "등속 대역 + 실제 상대 차량 300 m 이동" 정의(2026-11-30)를 대체 | `simulation.py:run_independent` | team(A·B·C 중 A) | 미반영(docs에 무통신 없음) |
| config에 `[communication] enabled` 추가, 기본값 `true`. `false`이면 무통신. `enabled = false`이고 `tau > 0`이면 ValueError(무통신에는 지연이 없음) | `config.py:CommunicationConfig`, `Config.__post_init__`, `configs/v3.toml` | team(`enabled` bool / `mode` 문자열 중 선택) | 미반영 |
| 상대 차량은 S와 같은 규칙으로 취급: 매 cycle 측정한 (p_x, p_y, v_x)에서 등속 예측, 현재 차로 유지 가정, 자기 차로 앞에 있으면 OAP(K는 상대를 앞차로, L·R은 시간창 제약에 상대 포함), 뒤에 있으면 무시. 추가 충돌 검사(cooperative_decision_making.tex 2절)는 적용하지 않음 | `simulation.py:Planners.plan`(`peer`) | team(S와 같게 / 추가 검사 중 선택) | 미반영 |
| 상대 차량의 길이는 그 차량의 값(`L_E`, `L_O`)을 씀(S·추가 장애물은 기존대로 `L_S`) | `simulation.py:Planners.plan` | AI-provisional | 미반영 |
| 선택: 각 차량이 자기 feasible 후보 중 cost가 가장 낮은 것. `tie_atol` 이내 동률이면 OAP는 K ≻ R ≻ L, FCP는 C ≻ D ≻ A | `cooperation.py:select_own`, `ORDER_ALONE` | team(3안 중 선택) | 미반영 |
| Fallback은 차량별: feasible 후보가 없는 차량만 진입(cause `no_feasible_candidate`)해 run 끝까지 유지하고, 상대는 계속 계획하며 그 차량을 비통신 차량으로 봄. 기준 차로·참조 재생성은 기존 Q8·Q9와 같음 | `simulation.py:run_independent` | team(차량별 / 함께 중 선택) | 미반영 |
| deadline도 차량별: 계산 시간(자기 계획 + 자기 선택)이 budget을 넘은 차량만 자기 이전 궤적을 유지(다음 구간을 덮을 때)하거나 Fallback(cause `deadline`). 늦은 cycle의 선택은 "후보 없음"을 포함해 버림(V2V의 기존 규칙과 같음) | `simulation.py:run_independent` | team(차량별) / 세부는 AI-provisional | 미반영 |
| OAP–OAP는 무통신에서 중단하지 않음(공동 규칙이 필요 없음) | `simulation.py:run_independent` | AI-provisional(A안의 귀결) | 미반영 |
| 로그: 무통신 cycle의 `decision`은 `pair`(차량별 선택 label, 없으면 null), `own`(차량별 fallback·label·minimizers·tie_broken)만 가지며 `F`, `M`, `joint_costs`는 없음. `fallback_vehicles`, `kept_previous_vehicles`(차량별)를 추가하고 `fallback`, `kept_previous`는 "한 대라도"의 의미. Fallback 중인 차량은 `modes`에 없고 `candidates`는 빈 목록, `compute_time`은 0 | `simulation.py:run_independent`, `own_decision_record` | AI-provisional: 로그 형식 | 해당 없음 |
| `metrics.json` summary에 `fallback_time_by_vehicle`, `fallback_cause_by_vehicle` 추가(V2V 실행에서는 두 차량이 같은 값). 무통신의 `fallback_time`·`fallback_cause`는 먼저 진입한 차량의 값. 무통신의 `selected_pair_counts`는 적용하지 않은 쪽을 `-`로 셈(예: `-,C`) | `simulation.py:summary`, `SimulationResult` | AI-provisional: 로그 형식 | 해당 없음 |
| 그림: 차량별 Fallback을 반영하도록 헬퍼만 수정(mode 배지, 추종 후보, Fallback 참조 점선, `decisions.png`의 음영·동률 표시는 차량별). V2V 실행의 그림은 그대로. 한 차량만 이전 궤적을 유지한 cycle에서 다른 차량의 1 s 위치 표시가 유지 기간만큼 밀리는 점은 고치지 않음 | `viz.py:_flag`, `_applied_pair`, `_driven_labels`, `_mode`, `_driving`, `_fallback_spans` | AI-provisional: 표현 방식 | 해당 없음 |
| 공통 코드 정리: 한 simulation step을 `advance`로 뽑아 V2V 루프와 함께 씀(동작 변경 없음) | `simulation.py:advance`, `tracked_positions` | AI | 해당 없음 |
| 테스트는 새 파일에만 추가하고 기존 테스트와 기대값은 바꾸지 않음. 시계를 주입 | `tests/test_nocomm.py`(30개) | AI-provisional | 해당 없음 |

검증(실행함):
- `tests/test_nocomm.py` 30개 통과. 전체 실행은 329개 통과, 5개 실패. 실패 5개는 모두 `tests/test_simulation_loop.py`이고 이 작업 전(`feat/comm-delay` 04166f2)에도 같은 5개가 실패함: 기본 실행의 cycle 0 계산 시간이 50 ms를 넘어 `fallback_cause = deadline`이 되는 기존 문제. 시계를 고정하면 이 파일 12개 모두 통과.
- 미리보기(저장하지 않음): `outputs/tau0.00/demoNN_…/metrics.json`의 50개 장면 설정에 `communication.enabled=false`만 더해 시계 고정으로 메모리에서 실행.

| | 접촉 | Fallback(접촉 없음) | 정상 |
|---|---|---|---|
| 이전 무통신(등속 대역, 막힌 차량의 접촉만) | 9 | 1 | 40 |
| 새 무통신(`enabled = false`, 모든 접촉) | 5 | 1 | 44 |

- 새 방식에서 접촉한 5개(03, 07, 16, 22, 23)는 모두 막힌 차량이 차선 변경 도중 `no_feasible_candidate`로 혼자 Fallback에 들어가 S에 닿은 경우이며, 시각이 이전 무통신과 같음(03: 2.4 s Fallback, 4.14 s E–S). demo31은 0.8 s에 E만 Fallback, 접촉 없음.
- 뒤에서 들이받히던 4개(17, 34, 43, 50)는 접촉 없이 정상 주행(뒤 차량이 앞 차량을 보고 OAP로 따라감). 대역이 멈춘 상대를 들이받던 접촉도 없음. E–O 접촉은 50개 모두 없음.
- 위 5개의 원인(이번에 확인): 차선 변경 QP가 (a) 목표 차로 차량의 시간창이 k = 0에 걸린 상태에서 측정 p_y가 경계를 mm 단위로 넘거나(03: 1.1036 > 1.10, 07·22도 같은 형태) (b) 앞의 느린 차량이 고정 종방향 프로파일(`v_x_steady` = 30) 기준으로 k = N에 15 m 안에 들어와 종단 조건과 모순(16, 23)되어 infeasible. K는 그 전에 이미 infeasible. 같은 상태에서 p_y0만 1.10으로 바꾸면 03의 L이, `v_x_steady`만 29 이하로 바꾸면 16의 L과 23의 R이 feasible임(분석용 계산, 코드에는 반영하지 않음).

하지 않은 것:
- `outputs/nocomm/`의 50개 실행은 다시 만들지 않았고, `outputs/demo_comparison/`의 평가 스크립트(막힌 차량의 접촉만 세는 규칙, 300 m 이동을 전제한 장면 생성, `decision.pair`를 문자열로 잇는 부분)도 새 방식에 맞추지 않음.
- 커밋하지 않음.

미해결(팀 결정 필요):
- 새 무통신으로 50개를 다시 실행해 저장할 위치(새 폴더 / `outputs/nocomm/` 덮어쓰기)와 평가 기준(이제 두 차량 모두의 접촉을 셀지, demo08 보류를 유지할지).
- 차선 변경 QP가 infeasible이 되는 두 경우(k = 0 시간창과 측정 오차, k = N 시간창과 종단 조건)와 차선 변경 도중 Fallback의 기준 차로를 그대로 둘지. 통신 유무와 무관한 planner 쪽 문제임(지연 실행의 Fallback이 같은 원인인지는 확인하지 않음).

### 무통신 50개 재실행과 평가 기준 수정 (2026-12-02)

| 결정 | 위치 | 누가 | docs 반영 |
|---|---|---|---|
| 무통신 50개를 `communication.enabled=false`로 다시 실행해 `outputs/nocomm/demoNN_nocomm`에 저장(이전 대역 방식 폴더는 팀이 삭제). 장면은 `outputs/tau0.00/demoNN_…/metrics.json`의 설정 그대로, CLI로 하나씩(50 ms 실시간 budget) | `outputs/demo_comparison/run_nocomm.py` | team(저장 위치) / AI(스크립트) | 해당 없음 |
| cycle 0에서 deadline을 넘겨 t = 0에 Fallback(`deadline`)이 된 demo23, demo42는 폴더를 지우고 다시 실행(두 번째 실행에서는 초과 없음). 다른 cycle의 1주기 초과는 그대로 둠 | `outputs/nocomm/demo23_nocomm`, `demo42_nocomm` | team | 해당 없음 |
| 평가 기준 수정: 무통신에서도 E·O 양쪽의 접촉을 셈. 무통신의 상대 차량 cost는 실제 차량 궤적으로 계산(대역 계산 삭제). 등급, cost 합 비교, 허용 오차 1, demo08 보류는 그대로 | `evaluate_cost.py`, `evaluate3.py`, `evaluate50.py`(대체된 스크립트도 같은 규칙으로) | team | 미반영 |

deadline 초과 원인(측정함): 평소 계산 시간은 차량당 3–10 ms, cycle 0은 첫 solve의 컴파일로 약 21–23 ms. cycle 50–64 부근의 1주기 초과는 Python 2세대 GC 정지가 계획 계산 중에 걸린 것(CLI가 torch·matplotlib를 import해 추적 객체 약 23만 개, 정지 46–155 ms; `gc.freeze()` 또는 GC를 끄면 사라짐. demo17 재실행에서 O 계획 중 46 ms 정지로 52 ms 초과를 재현). demo23·demo42의 cycle 0 초과(E 56–65 ms, O 38–39 ms)는 두 차량이 함께 약 3배 느려진 것으로 GC 정지와 모양이 다르며 원인은 확인하지 못함. 재실행 일부 구간에서 원인 측정을 같은 머신에서 동시에 돌렸음(32코어).

결과(`evaluate_cost.py`, 새 무통신 대 V2V τ = 0):

| | 접촉 | Fallback(접촉 없음) | 정상 |
|---|---|---|---|
| V2V τ = 0 | 0 | 2 (10, 31) | 48 |
| 무통신 | 5 (03, 07, 16, 22, 23) | 1 (31) | 44 |

| 판정 | V2V 우세 | 무통신 우세 | 같음 | 보류 |
|---|---|---|---|---|
| 새 무통신 | 34 (접촉 5, cost 29) | 11 (Fallback 1, cost 10) | 4 | 1 |
| 이전 무통신(대역, 참고) | 23 (접촉 9, cost 14) | 9 (Fallback 1, cost 8) | 17 | 1 |

- 무통신 우세 11개: demo10(V2V만 Fallback), demo31(둘 다 Fallback이지만 V2V에서는 O도 함께 멈춰 cost가 큼), demo38(cost 차 774), 나머지 8개는 cost 차 3.6–74.
- cost로 V2V가 이긴 29개 중 14개는 차이가 164–192로 몰려 있음. 확인한 3개(12, 13, 37)는 같은 형태: 무통신에서는 막힌 차량이 차선 변경 뒤 앞의 상대 차량을 비통신 차량으로 보아 OAP가 되고 다시 선호 차로로 돌아가는 두 번째 차선 변경을 함(slack·가속도 항 약 +200, 차로 항 −36). V2V에서는 앞차가 통신 차량이라 FCP가 되어 차선 변경 후보가 없음(demo08 보류 사유와 같은 현상).
- cost로 갈린 판정 중 10개는 차이가 25 미만(3.6–22.5).
- 팀 승인으로 `verdicts_cost.csv`, `compare_tau0.05.md`, `compare_tau0.05_phase_zero.md`, `verdicts_tau0.05.csv`, `verdicts_tau0.05_phase_zero.csv`를 새 무통신·새 기준의 결과로 덮어씀. `verdicts.csv`(대체된 종료 차로 기준, `evaluate50.py`)는 이전 결과 그대로 둠.

τ = 0.05 3종 비교 다시 실행(`evaluate3.py`, V2V 실행은 기존 `outputs/tau0.00/`, `outputs/tau0.05/` 그대로):

| 비교 | 위상 | 앞쪽 우세 | 뒤쪽 우세 | 같음 | 보류 |
|---|---|---|---|---|---|
| τ = 0 대 무통신 | (둘 다 τ = 0) | 34 (접촉 5, cost 29) | 11 (Fallback 1, cost 10) | 4 | 1 |
| τ = 0.05 대 무통신 | 전환 시각 | 30 (접촉 5, cost 25) | 17 (접촉 3, Fallback 1, cost 13) | 2 | 1 |
| τ = 0.05 대 무통신 | k·h | 42 (접촉 5, cost 37) | 7 (접촉 3, Fallback 1, cost 3) | 0 | 1 |
| τ = 0.05 대 τ = 0 | 전환 시각 | 23 (cost) | 17 (접촉 3, Fallback 1, cost 13) | 10 | 없음 |
| τ = 0.05 대 τ = 0 | k·h | 45 (cost) | 5 (접촉 3, Fallback 1, cost 1) | 0 | 없음 |

- 무통신에서 접촉한 5개(03, 07, 16, 22, 23)는 τ = 0.05에서 모두 정상. τ = 0.05에서 등급이 내려간 4개(02, 10, 13: 접촉, 37: Fallback)는 무통신에서 모두 정상.
- τ = 0.05 대 τ = 0 비교는 무통신과 무관해 이전 결과와 같음.

### "같음" 허용 오차 1 → 5 (2026-12-02)

| 결정 | 위치 | 누가 | docs 반영 |
|---|---|---|---|
| 실현 cost 합(E + O) 차이가 5 미만이면 "같음"(이전 1). 이유: 정상 주행의 cost 합은 보통 약 −750(V2V τ = 0 정상 48개 중앙값 −746)이고, τ = 0.05 대 τ = 0에서 τ = 0.05가 cost로 이긴 23개 중 21개가 차이 1.0–1.7로 사실상 같은 주행이었음. 앞의 "허용 오차 1"(2026-11-30) 결정을 대체 | `outputs/demo_comparison/evaluate_cost.py:SAME_TOL`, `evaluate3.py:SAME_TOL` | team | 미반영 |

같은 기준 파일(`verdicts_cost.csv`, `verdicts_tau0.05*.csv`, `compare_tau0.05*.md`)을 다시 만들어 덮어씀. 결과:

| 비교 | 위상 | 앞쪽 우세 | 뒤쪽 우세 | 같음 | 보류 |
|---|---|---|---|---|---|
| τ = 0 대 무통신 | (둘 다 τ = 0) | 34 (접촉 5, cost 29) | 10 (Fallback 1, cost 9) | 5 | 1 |
| τ = 0.05 대 무통신 | 전환 시각 | 30 (접촉 5, cost 25) | 14 (접촉 3, Fallback 1, cost 10) | 5 | 1 |
| τ = 0.05 대 무통신 | k·h | 42 (접촉 5, cost 37) | 7 (접촉 3, Fallback 1, cost 3) | 0 | 1 |
| τ = 0.05 대 τ = 0 | 전환 시각 | 1 (cost) | 10 (접촉 3, Fallback 1, cost 6) | 39 | 없음 |
| τ = 0.05 대 τ = 0 | k·h | 45 (cost) | 5 (접촉 3, Fallback 1, cost 1) | 0 | 없음 |

- k·h 샘플은 지연 실행의 가속도 항을 전환 사이에서 샘플해 cost가 약 70–76 낮게 나옴(τ = 0 실행을 0.05 s 밀어 샘플하면 demo04·11·25에서 71–76 낮아짐을 확인). 허용 오차를 바꿔도 이 착시는 남음.

### 실현 cost의 가속도 계산: 0.1 s 이동 차분 (2026-12-02)

| 결정 | 위치 | 누가 | docs 반영 |
|---|---|---|---|
| 실현 cost의 가속도·slack 항은 모든 simulation step i에서 시작하는 h 간격 차분 a_i = (v_{i+h} − v_i)/h로 구하고 합에 dt/h를 곱함. 진행·차로 항은 그대로(실행 전체). 위상(k·h / 전환 시각)을 고르지 않으므로 `evaluate3.py --phase` 옵션을 없앰. 앞의 "전환 시각 샘플 기본값"(AI-provisional)을 대체 | `outputs/demo_comparison/evaluate_cost.py`, `evaluate3.py`, `compare_all.py` | team(A안) | 미반영 |
| 기각한 방식: 0.01 s 차분(전체 기록). 운동학적 자전거 모델에서는 조향이 바뀌는 step에 중심 속도 v_y가 계단처럼 바뀌어 한 step 횡가속도가 최대 약 18 m/s²로 잡힘(demo12 O, step 330, 조향 변화 −0.0105 rad). 이 값이 slack 항에 들어가 정상 주행 cost 중앙값이 −746에서 −515로 바뀜. 잠시 이 방식으로 결과 파일을 만들었으나 A안으로 다시 만듦 | — | team(A 선택) / 원인 확인은 AI | 해당 없음 |
| 네 조건(무통신, τ = 0, 0.05, 0.1) 비교표: 조건별 등급 수, 쌍별 판정(등급 → cost, 같음 5 미만, 무통신 비교에서 demo08 보류), 정상이 아닌 장면, 장면별 cost와 판정 | `outputs/demo_comparison/compare_all.py` → `compare_all.md` | AI-provisional(표 구성) | 해당 없음 |

A안으로 다시 만든 파일: `verdicts_cost.csv`, `verdicts_tau0.05.csv`, `compare_tau0.05.md`, `compare_all.md`. `compare_tau0.05_phase_zero.md`, `verdicts_tau0.05_phase_zero.csv`는 없어진 k·h 방식의 이전 결과로 남아 있음(삭제는 팀 확인 필요).

결과(`compare_all.md`): 정상 주행 cost 중앙값 무통신 −714, τ = 0 −808, τ = 0.05 −808, τ = 0.1 −809.

| 비교 | 앞쪽 우세 | 뒤쪽 우세 | 같음 | 보류 |
|---|---|---|---|---|
| τ = 0 대 무통신 | 34 (접촉 5, cost 29) | 10 (Fallback 1, cost 9) | 5 | 1 |
| τ = 0.05 대 무통신 | 30 (접촉 5, cost 25) | 14 (접촉 3, Fallback 1, cost 10) | 5 | 1 |
| τ = 0.1 대 무통신 | 31 (접촉 5, cost 26) | 12 (접촉 2, cost 10) | 6 | 1 |
| τ = 0.05 대 τ = 0 | 0 | 13 (접촉 3, Fallback 1, cost 9) | 37 | 없음 |
| τ = 0.1 대 τ = 0 | 1 (cost 1) | 14 (접촉 2, cost 12) | 35 | 없음 |

`evaluate_cost.py`, `evaluate3.py`의 τ = 0.05 결과와 `compare_all.py`의 같은 비교가 일치함을 확인.

## 통신 지연 처리 결정과 무통신만 남긴 정리 (2026-12-03)

요청: 팀이 통신 지연 τ의 처리 방식을 정함. τ < h(= 0.1 s)이면 다음 cycle 재계획 전에 상대 차량 정보가 도착하므로 계획 시간 여유가 줄어드는 것 외에는 문제가 없고, τ > h이면 상대를 비통신 차량으로 취급함. 이에 따라 `feat/comm-delay`의 τ 지연 모델은 쓰지 않고, `feat/nocomm-baseline` 0718702의 무통신 실행만 origin/main(a21db93)에서 분기한 `feat/nocomm`에 옮김. 위 "통신 지연 τ 추가"(2026-12-01)부터의 항목은 이력으로 그대로 둠.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| τ > h는 비통신 차량 취급. τ가 상수이면 모든 cycle이 늦으므로 run 전체를 `communication.enabled = false`로 실행하는 것과 같음 | `simulation.py:run_independent` | team | 미반영 |
| config는 `[communication] enabled`만 둠. `tau` 키와 "`enabled = false`이면 `tau = 0`" 검사를 없앰(`tau`를 주면 알 수 없는 키로 ValueError). 앞의 `[communication] tau` 추가(2026-12-01)와 `enabled` 항목의 tau 조건(2026-12-02)을 대체 | `config.py:CommunicationConfig`, `configs/v3.toml` | team(1번 A안) | 미반영 |
| τ < h에서 줄어드는 계산 시간 여유는 모델링하지 않음. deadline 비교는 docs대로 계산 시간(계획 + 선택)만 `planner.time_budget`과 비교 | `simulation.py:run_simulation`, `run_independent` | team(2번 A안) | 해당 없음(docs 그대로) |
| τ 지연 모델(`predict_start`, `cruise_trajectory`, 전환 시각 t_m + τ, `cycles.json`의 `t_effective`)과 `tests/test_comm_delay.py`는 옮기지 않음 | — | team | 해당 없음 |
| `tests/test_nocomm.py`의 τ 관련 검사 수정: "무통신에서 τ > 0 거부"를 "`communication.tau` 키 거부"로 바꾸고, `t_effective` 확인 줄을 빼고, 저장된 config 기대값을 `{"enabled": false}`로 바꿈 | `tests/test_nocomm.py` | AI(사용자 승인) | 해당 없음 |

검증(실행함):
- 전체 테스트 301개 통과(`tests/test_nocomm.py` 30개 포함).
- 시계를 고정(`clock = 0`)하고 세 장면(기본, `scene.D_obs=20.0 scene.T_sim=3.0`, `randomization.seed=7`)을 실행해 비교. V2V(`enabled = true`)는 origin/main 코드와 `steps` 배열, `planned`, 후보 경로, `cycles`, summary가 모두 같음. 무통신(`enabled = false`)은 0718702 코드와 `t_effective`를 빼고 모두 같음.

하지 않은 것:
- `outputs/tau0.05`, `outputs/tau0.10`과 `outputs/demo_comparison/`의 τ 비교 스크립트·결과는 그대로 둠(git 밖, 삭제는 팀 결정).
- `feat/comm-delay`, `feat/nocomm-baseline` 브랜치는 그대로 둠(참고용).

## 통신 패턴(통신/비통신 전환), 실행 길이 12 s, 시뮬레이션 시간 시계 (2026-12-03)

요청: 팀이 통신 모드를 "지연 없는 이상적 통신"과 "비통신" 둘로 정함(지연 < h는 이상적 통신과 같고, 지연 > h는 비통신 취급). 이를 검증하려고 한 run 안에서 두 상태를 번갈아 쓰는 5가지 패턴을 만들고, 같은 장면에서 5가지를 비교함. 실행 길이는 15 s에서 12 s로 줄임(같은 날 12 s → 8 s → 12 s로 바뀌어 12 s로 확정). 계산 시간은 실제 시계로 재지 않고 시뮬레이션 안의 시간만 씀. `feat/nocomm`(13f5b49)에서 분기한 `feat/comm-patterns`에서 작업.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 통신 상태는 planning cycle마다 "통신" 또는 "비통신". t = 0부터 `on_time` 동안 통신, 이어서 `off_time` 동안 비통신을 run 끝까지 반복 | `simulation.py:communicating` | team | 미반영 |
| 5가지 패턴 (통신 s, 비통신 s): 1 = (4, 0), 2 = (3, 1), 3 = (2, 2), 4 = (1, 3), 5 = (0, 4). 12 s에서 4 s 주기가 3회 반복됨 | `configs/v3.toml` `[communication]` 주석 | team | 미반영 |
| config 키: `communication.on_time`, `communication.off_time`(초). `enabled`는 삭제(주면 알 수 없는 키로 ValueError). 둘 다 0 이상, 둘 다 0은 불가, `planner.h`의 정수배. 기본값은 (4.0, 0.0) = 항상 통신 | `config.py:CommunicationConfig`, `Config.__post_init__` | team(4번 A안) / 검증 조건은 AI-provisional | 미반영 |
| 전환은 cycle 경계에서만 일어남. cycle m의 상태는 t_m이 속한 구간의 상태 | `simulation.py:communicating` | AI-provisional(사용자에게 알림) | 미반영 |
| 통신 cycle은 docs의 쌍 선택, 비통신 cycle은 2026-12-02의 무통신 규칙(상대를 비통신 차량으로, 자기 후보 선택, Fallback·deadline 차량별)을 그대로 씀 | `simulation.py:plan_jointly`, `plan_alone` | team | 미반영(비통신 규칙이 docs에 없음) |
| Fallback은 통신 상태가 바뀌어도 run 끝까지 유지. 한 대만 Fallback이면 남은 차량은 통신 cycle에서도 그 차량을 비통신 차량으로 보고 혼자 선택 | `simulation.py:run_simulation` | team(1번 A안) | 미반영 |
| 통신이 꺼진 첫 cycle부터 상대는 측정 상태에서 등속 예측. 마지막으로 받은 궤적은 쓰지 않음 | `simulation.py:plan_alone` | team(2번 A안) | 미반영 |
| 통신 cycle에서 deadline을 넘기면 두 차량 모두 각자 마지막으로 선택한 궤적을 유지(각자의 t₀ 그대로). 직전이 비통신 cycle이면 이 둘은 쌍 충돌 검사를 거치지 않은 궤적임. 한 대라도 유지할 궤적이 없거나 horizon이 끝났으면 둘 다 Fallback | `simulation.py:plan_jointly`, `covers_next_period` | team(3번 A안) / "한 대라도 없으면 둘 다 Fallback"은 기존 3-a의 적용 | 미반영 |
| 실행 길이 `scene.T_sim` 15 s → 12 s (120 cycle) | `configs/v3.toml` | team | 미반영(`scenario.tex`, `simulation.tex`는 15 s) |
| 계산 시간은 시뮬레이션 안의 시간으로만 잼. `run_simulation`의 기본 시계는 계획과 선택에 시간이 걸리지 않는 시계(`instant`)라서 기본 실행에서는 모든 cycle의 `compute_time`이 0이고 deadline을 넘기지 않음. 50 ms 규칙(이전 궤적 유지, Fallback)은 코드에 그대로 있고 `clock` 인자로 지연을 넣을 때만 작동함. 앞의 "계획 시간 budget (50 ms)"(2026-11-11)의 실제 시계 측정을 대체 | `simulation.py:instant`, `run_simulation` | team(실제 시간을 쓰지 않음) / 기본 계산 시간 0은 AI-provisional(그 귀결) | 미반영(`simulation.tex` 1절은 "computation time of planner is considered") |
| `wall_time_s`(run 전체에 걸린 실제 시간)는 기록용으로만 남김. 결과에 영향을 주지 않음 | `simulation.py:SimulationResult.wall_time` | AI-provisional: 로그 | 해당 없음 |
| 로그: 모든 cycle에 `communication`(bool)과 `fallback_vehicles`를 기록. 통신 cycle에도 `kept_previous_vehicles`를 기록. summary에 `communication_cycles` 추가. `fallback_time_by_vehicle`, `fallback_cause_by_vehicle`는 항상 차량별 값 | `simulation.py:run_simulation`, `summary` | AI-provisional: 로그 형식 | 해당 없음 |
| 구현: `run_simulation`과 `run_independent` 두 루프를 하나로 합침. cycle마다 `plan_jointly` 또는 `plan_alone`을 부름 | `simulation.py` | AI(구현 방식) | 해당 없음 |

테스트 변경(사용자 승인):
- 기대값 15 s / 150 cycle → 12 s / 120 cycle: `test_config.py::test_defaults_match_docs`, `test_simulation_loop.py::test_cycles_start_every_planning_period`, `::test_outputs_are_written_to_a_new_directory`.
- `tests/test_nocomm.py`: `enabled` 키 검사 3개(`test_default_is_with_communication`, `test_communication_can_be_switched_off`, `test_invalid_enabled_is_rejected`)를 새 키 기준으로 바꿈. 무통신 지정은 `on_time=0.0`, `off_time=4.0`. 저장된 config 기대값은 `{"on_time": 0.0, "off_time": 4.0}`.
- `tests/test_comm_patterns.py` 추가(25개): 5가지 패턴의 cycle별 상태, 잘못된 값 거부, 전환 run에서 cycle별 선택 방식, 1번·2번·3번 A안, 출력과 그림.
- `tests/test_time_budget.py::test_default_clock_is_simulated_time` 추가: 계획이 실제로 100 ms씩 걸려도 기본 실행의 `compute_time`은 0이고 deadline을 넘기지 않음.

검증(실행함):
- 전체 테스트 322개 통과, 3회 연속. 실제 시계 때문에 흔들리던 `test_simulation_loop.py::test_same_configuration_reproduces_the_run`은 단독 실행에서도 통과.
- 시계 고정(`clock = 0`), `T_sim = 8`로 네 장면(기본, 움직이는 S, 추가 장애물 2대, `D_obs = 20`)을 실행해 13f5b49와 비교(시계 기본값을 바꾸기 전에 실행). 항상 통신 (4, 0)은 `enabled = true`와, 항상 비통신 (0, 4)는 `enabled = false`와 `steps` 배열, `planned`, 후보 경로, 선택 label, Fallback 시각·원인이 모두 같음.
- 기본 장면(12 s)에서 5가지 패턴을 기본 시계로 두 번씩 실행: 두 번의 `steps` 배열과 `cycles`가 완전히 같음. 통신 cycle 수 120, 90, 60, 30, 0. 전환 시각은 패턴 2가 3, 4, 7, 8, 11 s, 패턴 3이 2, 4, 6, 8, 10 s, 패턴 4가 1, 4, 5, 8, 9 s. 모두 접촉·Fallback 없음. E의 차선 변경(L 33 cycle)은 다섯 패턴에서 같고, O는 E가 1차로에 들어온 뒤 비통신 cycle에서만 OAP(K)가 되어 30 m/s로 감속함. 12 s 시점 O의 위치는 패턴 1부터 320.0, 286.2, 283.5, 281.6, 279.9 m, 속도는 35.0, 30.1, 30.0, 30.0, 30.0 m/s.

하지 않은 것 / 남은 것:
- `docs/`는 고치지 않음. 위 "미반영" 항목과 `T_sim` 값, 계산 시간 처리가 docs와 다름.
- 그림에는 통신 상태를 표시하지 않음(기존 그림은 전환 run에서도 그려짐). `compute_time.png`는 기본 실행에서 0만 그림.
- 같은 장면에 5가지 패턴을 돌려 비교하는 실행기와 1000개 장면 grid search는 다음 작업.
- 통신 cycle에서 두 차량이 모두 OAP이면 기존대로 실행을 멈춤(`UnsupportedSelection`).

### docs 반영 (2026-12-03)

요청: 사용자가 준 수정 표(8곳)대로 `docs/` 네 문서를 고침. AGENTS.md는 `docs/`를 팀만 고치게 하지만 이번에는 사용자가 직접 요청함. `system_overview.tex`와 `cooperative_decision_making.tex`는 팀원(CYRyu00)이 쓴 문서라 문장 추가만 함.

| 문서 | 위치 | 반영한 결정 |
|---|---|---|
| `system_overview.tex` | 1절 Assumptions | 통신은 이상적 통신 또는 비통신. 지연 < 0.1 s는 이상적 통신, 그보다 길면 비통신 취급 |
| `system_overview.tex` | 2절 Execution and replanning | 비통신에서는 50 ms 규칙을 차량별로 적용 |
| `cooperative_decision_making.tex` | 1절 Assumptions | 이 문서의 규칙은 통신 cycle에만 적용 |
| `scenario.tex` | 1절 셋째 항목, 3절 Ahead | 비통신 cycle에서는 E와 O가 서로에게 비통신 차량 |
| `scenario.tex` | 2절 표 | `T_sim` 12 s |
| `simulation.tex` | 1절 첫 문단 | 12 s(120 cycle). cycle별 통신 상태와 T_on, T_off 반복(config). 교환은 통신 cycle에서만 |
| `simulation.tex` | 1절 2~4단계 | 비통신 cycle의 mode·장애물 취급·자기 선택·동률 순서·차량별 Fallback, Fallback 유지(1번 A안), 측정 상태 예측(2번 A안) |

문서에 `[Provisional]`로 표시한 것: T_on, T_off가 T_plan의 정수배라는 조건, 상대 차량에 그 차량의 길이를 쓰는 것.

같은 날 추가로 반영(사용자 결정):

| 결정 | 문서, 위치 | 누가 정함 |
|---|---|---|
| 지연이 정확히 h인 경우는 이상적 통신으로 처리. h 이하는 이상적 통신, h 초과는 비통신. 지연을 모델링하지 않으므로 코드 변경 없음 | `system_overview.tex` 1절 Assumptions("at most") | team |
| 5가지 패턴 (T_on, T_off) = (4, 0), (3, 1), (2, 2), (1, 3), (0, 4) s. 패턴 1이 기본값 | `simulation.tex` 1절 첫 문단 | team |
| 계산 시간은 시뮬레이션 시간으로만 셈: 계획과 선택에 시간이 걸리지 않아 모든 cycle이 50 ms 기한을 지키고, 실제 계산 시간은 run에 영향을 주지 않음. "computation time of planner is considered"를 대체 | `simulation.tex` 1절 첫 문단 | team |
| 사이클마다 통신 상태를 기록(`cycles.json`의 `communication`) | `simulation.tex` 2절 Log | team |

TODO(team, 나중에 다시 검토): 통신이 켜진 첫 cycle에서 deadline을 넘기는 경우.
- 상황: 비통신 cycle 다음의 통신 cycle에서 계획 + 선택이 50 ms를 넘기면 "이전 궤적 유지" 규칙이 적용되는데, 이때 이전 궤적은 두 차량이 각자 따로 고른 것이라 쌍 충돌 검사를 거치지 않았음.
- 지금 코드: 3번 A안대로 각자 이전 궤적을 유지함(`simulation.py:plan_jointly`, 테스트 `test_comm_patterns.py::test_late_first_cycle_with_communication_keeps_each_own_trajectory`). 대안이었던 B안은 Fallback 진입.
- docs에는 적지 않음. 사용자가 TODO로 남기고 나중에 다시 보기로 함(2026-12-03).
- 참고: 계산 시간을 시뮬레이션 시간으로만 세므로 기본 실행에서는 이 경우가 일어나지 않고, `clock` 인자로 지연을 넣을 때만 일어남.

검증: LaTeX 엔진이 없어 빌드는 하지 않음. 네 파일의 중괄호 짝, `\begin`/`\end` 짝, 쓰인 매크로(`\prov`, `\succ`) 정의만 확인함. 쪽수 넘침 여부는 확인하지 못함.

## 계획 시작 상태 선택 (2026-12-03)

`simulation.tex` 3단계와 `fcp.tex`·`ocp_lane_keeping.tex`·`ocp_lane_change.tex` 2절(시작 상태 선택)을 구현했습니다.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| p_x, v_x, p_y, v_y를 성분별로 선택: \|측정−직전 계획\| ≤ δ_q이면 직전 계획값, 아니면 측정값. δ = 0.5 m, 0.5 m/s, 0.2 m, 0.2 m/s | `simulation.py:select_initial_state`, `configs/v3.toml:[planner].delta_*` | team(docs) | simulation.tex 표 |
| 직전 계획 = 직전 주기에 추종한 궤적(새로 선택했거나 유지한 것). FCP·LK 궤적도 포함. 첫 주기는 없음 | `simulation.py:select_initial_state` | team(Q2 경우 B, 첫 주기) | 반영 필요(팀) |
| 직전 계획값은 현재 시각의 점 k=(t_m−t0)/h에서 읽음. 새 선택 뒤에는 k=1, deadline으로 유지한 궤적이면 k=2. k가 1..N 밖이면 측정값 | `simulation.py:select_initial_state` | team(Q2 경우 A) | 반영 필요(팀) |
| 모드·현재 차로·앞 장애물은 측정 상태로 판정. QP 시작 상태만 선택된 값 사용. LC는 `lane_p_y`(측정 p_y)로 차로 분류 | `simulation.py:Planners.plan`, `lane_change.py:plan/plan_one` | team(Q4) | 반영 필요(팀) |
| 범위 자르기: FCP v_x0∈[0,v_x_max](신규), LK v_x0∈[0,v_x_steady](하한 0 추가), LC p_y0 차로 범위·v_y0 ±v_y_max(기존) | `fcp.py:plan`, `lane_keeping.py:plan`, `lane_change.py:plan_one` | team(docs) | 반영됨 |
| 주기 기록 `cycles.json`의 `initial_state`에 차량별 선택값과 성분별 출처(previous/measured) 저장 | `simulation.py:run_simulation` | AI-provisional: 기록 형식 | 해당 없음 |
| 테스트 교체: `test_planners_start_from_measured_centre_velocity` → 선택 규칙 검사. `test_time_budget.py` 보조 함수가 추가 인자를 그대로 넘기도록 수정(기대값 변경 없음) | `tests/test_simulation_loop.py`, `tests/test_time_budget.py` | team(승인) | 해당 없음 |

확인 결과(계산 시간 판정 끔, scratchpad): 09(S 80 m) 성공(이전 0.9 s Fallback·충돌). S 75 m는 t=0.8 s에 E의 v_y 차이가 δ_v_y=0.2를 넘어 v_y만 측정값으로 바뀐 주기에 L이 infeasible → Fallback. δ_v_y=0.3이면 75·80 m 모두 성공. 09의 실제 E–S 최소 횡간격은 2.496 m(d_2=2.5보다 4 mm 작음, 접촉 없음). δ 조정과 안전 여유 반영은 simulation.tex 미결 항목(팀).

## pure pursuit 앞을 보는 거리 T_ℓ = 0.3 s (2026-12-03)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| `controller.pp_time` 0.6 → 0.3 s (30 m/s에서 22 m → 13 m) | `configs/v3.toml:[controller]` | team(controller.tex 표) | 반영됨 |

확인 결과(계산 시간 판정 끔, scratchpad): S 거리 74–90 m 모두 성공, S 옆 최소 횡간격 2.62–2.92 m(d_2 = 2.5 m 이상). T_ℓ = 0.6이면 74·75 m Fallback·충돌, 성공한 경우도 2.44–2.60 m로 일부 d_2 미달. 72 m 이하는 t=0에 E 후보가 모두 infeasible이라 두 값 모두 실패.
`tests/test_control.py::test_pure_pursuit_geometry`는 3 m/s에서 ℓ = 4.9 m가 ℓ_min = 5 m에 걸려 실패 → team 결정 (a): 입력 속도를 4 m/s(ℓ = 5.2 m, 잘림 없음)로 변경. 확인하는 기하 성질은 그대로.

## 횡방향 안전 여유 m_y = 0.75 m, d_2 = 2.75 m 반영 (2026-12-03)
- 근거: `simulation.tex` 97행(팀 수정). `configs/v3.toml`의 `selection.m_y`, `planner.d_2` 변경. m_x = 10 m는 그대로.
- 테스트 수정(사용자 승인):
  - `tests/test_config.py::test_defaults_match_docs`: 기대값을 문서 값 (2.75, 0.75, 10, 15)로 변경.
  - `tests/test_multi_obstacle.py::lane_change_scene`: 현재 차로 정지 장애물 x 118 m → 127 m.
    - 이전 배치에서는 목표 차로 장애물 구간(k 15–25)과 현재 차로 장애물 구간(k 35–44) 사이가 1.0 s였다.
    - d_2 = 2.75이면 그 사이 횡이동 2·d_2 − W_lane = 1.9 m가 v_y_max = 1.5 m/s로 불가능해 L/R 후보가 모두 infeasible이 된다(planner 동작은 정상).
    - 127 m이면 구간 k 38–47, 사이 1.3 s로 d_2 = 2.5, 2.75 모두 feasible. 검사하는 성질은 그대로.

## LC 장애물 구간 판정 수치 허용오차 window_tol (2026-12-03)
- 결정(사용자 승인): `ocp_lane_change.tex` 4절 구간 판정을 |p_x,k^ego − p_x,k^(j)| ≤ d_x,j^safe + `planner.window_tol`로 계산. 문서는 바꾸지 않음(`constraint_tol`, `tie_atol`과 같은 수치 처리로 취급). 적용 범위는 LC 구간 판정만, 쌍 검사 박스 판정에는 적용하지 않음.
- 값: `window_tol = 1e-5` m(AI 잠정값). 양수만 허용.
- 이유: 격자 실험(`outputs/grid_my075`) B 유형(v_E = 32 m/s, D_S = 80 m, 42개). t = 2.1 s에 |Δp_x| = 15 m로 경계에 정확히 걸려 0.8 s 계획에서는 반올림으로 구간 밖, 0.9 s 계획에서는 구간 안으로 판정 → 구간 시작이 한 스텝 당겨짐. 직전 계획이 여유 0(최소 노력 해, v_y = v_y_max)이라 0.12 m 부족 → L infeasible → Fallback, 2.72 s E–S 접촉.
- 검증: scratchpad에서 B 42개 0/42 → 42/42 성공. 회귀 테스트 추가(`tests/test_lane_change.py`), window_tol ≈ 0이면 같은 사례가 0.9 s Fallback으로 재현됨을 확인.
- 한계: 반올림에 의한 판정 뒤집힘만 막음. 장애물 예측 변화 등으로 구간이 실제로 한 스텝 늘어나는 경우의 재귀 실현가능성 문제는 남음(팀 검토 사항).
- `overlap_window`에 선택 인자 `tol`(기본 0.0 = 문서 식 그대로) 추가, planner는 `P.window_tol` 전달. 기존 호출과 테스트는 그대로.

## origin/main(통신 on/off) 병합 시 시작 상태 선택 연결 (2026-12-03)
- 결정(사용자 승인): 통신이 없는 주기(`plan_alone`)와 상대가 Fallback인 주기에도 각 차량이 자기의 마지막 선택 궤적(`timed[name]`)으로 시작 상태를 선택한다. 통신 주기(`plan_jointly`)도 같다. 근거: `simulation.tex` Plan 단계 "if a valid previous selected plan exists".
- `Planners.plan(name, state, obstacles, initial=None, peer=None)`: 두 브랜치의 인자를 합침. 시뮬레이션은 `initial`을 키워드로 전달.
- `cycles.json`의 `initial_state`는 그 주기에 계획한 차량만 기록(Fallback 차량 제외).
- 테스트(사용자 승인 (a)): `test_comm_patterns.py`, `test_nocomm.py`, `test_time_budget.py::test_default_clock_is_simulated_time`의 `Planners.plan` 대리 함수가 추가 인자를 그대로 넘기도록 수정. 기대값 변경 없음.
- 추가 테스트: `test_initial_state.py::test_each_vehicle_selects_from_its_own_previous_trajectory`(V2V 있음/없음).

## 장면 grid 파일럿 50회 (2026-12-03)

요청: grid 장면을 만들어 총 50회만 실행하고 모두 시각화. 코드·테스트·docs·`v3.toml`은 변경하지 않음. 실행은 `scripts/run_batch.py`(24 workers, 시뮬레이션 시계), 결과·스크립트는 `outputs/grid_pilot50/`.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 50회 구성: 장면 10개 × 통신 패턴 5개(1–5) | `outputs/grid_pilot50/gen_jobs.py` | team(사용자 선택) | 해당 없음 |
| grid 축: `D_O` × `v0_O` × `D_obs`, 나머지는 기본값. 범위 `D_O` ∈ [−60, 120] m, `v0_O` ∈ [25, 40] m/s, `D_obs` ∈ [80, 220] m(2026-11-30 랜덤 장면과 같은 범위) | 같은 파일 | team(사용자 선택, 범위는 AI 제안을 승인) | 해당 없음 |
| 각 축 10단계 등간격(`linspace`) → 전체 1000장면 | 같은 파일 `LEVELS` | AI-provisional | 해당 없음 |
| 파일럿 10장면 선택: 장면 k는 단계 번호 (k, 3k mod 10, 7k mod 10). 각 축의 10단계가 한 번씩 나옴 | 같은 파일 `STEP_V`, `STEP_OBS` | AI-provisional | 해당 없음 |
| 시각화: 50개 폴더 모두 `coop.viz.render_all(folder, gif=True)`(16 프로세스 병렬) | `outputs/grid_pilot50/render.py` | AI(사용자 요청) | 해당 없음 |

결과(실행함): 50개 모두 종료(`ok`), 중단·오류 없음. 실행 5 s, 렌더링 1분 48초.
- s00(`D_O=−60`, `v0_O=25`, `D_obs=80`): 5개 패턴 모두 0.9 s Fallback, 2.9 s E–S 접촉. S가 80 m 앞이라 장면 자체가 빡빡함(원인은 확인하지 않음).
- s05(`D_O=40`, `v0_O≈33.3`, `D_obs≈157.8`): 패턴 1만 정상. 패턴 2는 3.0 s Fallback 후 5.99 s E–S 접촉(E가 좌측 변경 도중 2차로로 돌아옴), 패턴 3–5는 2.5 s Fallback(접촉 없음).
- s06(`D_O=60`, `v0_O≈38.3`, `D_obs≈111.1`): 패턴 1·2·5 정상, 패턴 3은 2.0 s Fallback 후 3.9 s E–S 접촉, 패턴 4는 1.0 s Fallback(접촉 없음).
- 나머지 7장면은 5개 패턴 모두 접촉·Fallback 없음.

## 통신 패턴 비교용 장면 grid (2026-12-03)

요청: 같은 장면에 5가지 통신 패턴을 돌려 결과를 비교할 장면 grid를 정하고 문서로 남김. 실행은 요청 범위가 아님(아래 "실행에 관한 정정"). 코드·테스트·`v3.toml`은 변경하지 않음. 위 "장면 grid 파일럿 50회"의 3축 grid보다 나중에 정한 것이며, 그 grid를 대체하는지는 사용자 확인이 필요함.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| grid 축 4개, 모두 등간격: `v0_E` 24–33 m/s(1 간격, 10개, 평균 28.5), `v0_O` 30–40 m/s(1 간격, 11개, 평균 35), `D_O` −100–100 m(10 간격, 21개, 평균 0), `D_obs` 50–250 m(10 간격, 21개, 평균 150). `v_obs`는 0으로 고정, 나머지는 기본값. 48,510 장면 × 5 패턴 = 242,550회 | `outputs/grid/gen_jobs.py` `AXES`, `V_OBS` | team(평균, 등간격, `D_obs` 범위, `D_O`·`D_obs` 간격, `v_obs` = 0은 사용자 지정. `v0_E`·`v0_O`·`D_O`의 폭은 AI 제안을 승인) | `scenario.tex` 4절 |
| 음수 `D_O`는 O가 E보다 앞에서 출발하는 장면(`p_x^O = −D_O`) | 같은 파일 `AXES` | team | `scenario.tex` 4절(1절 그림은 O가 E 뒤인 기본 장면 그대로) |
| 범위는 실행 결과와 무관하게 정함. 패턴이 달라도 결과가 같은 장면(음수 `D_O`)과, 통신과 무관하게 Fallback·접촉이 나는 가까운 `D_obs`(50–90 m)도 포함. Fallback 동작도 비교 대상 | 같은 파일 | team | `scenario.tex` 4절 |
| 출력 폴더는 패턴별: `outputs/100_0`, `75_25`, `50_50`, `25_75`, `0_100`. 이름은 통신 % _ 비통신 %이며 패턴 1–5에 해당. 장면 이름(`s00000`–`s48509`)은 다섯 폴더에서 같음 | `outputs/grid/gen_jobs.py:PATTERNS`, `jobs` | team(폴더와 이름은 사용자가 만듦) / 장면 이름은 AI-provisional | 해당 없음 |
| 실행 준비물(실행은 사용자가 요청할 때): 실행 중 작업 트리가 바뀌어도 모든 run이 같은 코드·config를 쓰도록 만든 `src/`와 `scripts/run_batch.py`의 사본(`outputs/grid/snapshot/`, 커밋 663e6c7, `src/`는 origin/main b66f9b2와 같음). 실행할 때의 코드로 다시 만들어야 함 | `outputs/grid/snapshot/` | AI-provisional | 해당 없음 |

바뀐 경과(같은 날):
- 처음 정한 grid는 5축(`D_O`·`D_obs` 20 간격 11개씩, `v_obs` 0·10 m/s), 26,620 장면 × 5 = 133,100회였음. 사용자가 `D_O`·`D_obs` 간격을 10 m로, `v_obs`를 0으로 바꿈. AI가 요청 없이 16:38에 시작했던 실행은 이때(16:46) 중단함.
- 중단 시점까지의 결과(`100_0` 4,820회)와 그때의 jobs·로그는 `outputs/OLD/grid_v1_stopped/`로 옮겼다가 사용자 승인으로 삭제함(2.9 GB). `outputs/OLD/`의 다른 폴더는 그대로 둠.

검증(실행함):
- 생성 결과: 48,510 장면, 축별 평균 28.5 / 35 / 0 / 150, 간격 일정, 다섯 jobs 파일의 장면 이름이 같음.
- 범위를 정하기 전 임시 폴더에서 돌린 시험 실행 5,904회(음수 `D_O`, `D_obs` 40–400 m 포함)와 처음 grid의 무작위 10개 장면 × 5 패턴 50회에서 중단·오류 없음.
- 참고: O를 150 m 뒤에 둔 장면에서 `D_obs` 40–80 m는 Fallback 또는 접촉, 100 m 이상은 정상. `D_O` ≤ −20 m인 360개 장면은 패턴 1·3·5의 결과 유형이 같았음.

실행에 관한 정정: 사용자는 grid를 정해 문서로 남기라고만 했고 실행은 요청하지 않았음. AI가 요청 없이 실행을 두 번 시작함(16:38 처음 grid, 16:47 새 grid). 사용자 지시로 16:58에 중단함.
- 중단 시점까지 `outputs/100_0`에 쌓인 7,081회분(4.1 GB, 새 grid의 앞쪽 장면 일부, PR #10 이전 코드)은 요청된 결과가 아니므로 사용자 승인으로 삭제함. 다섯 패턴 폴더는 모두 비어 있음.
- `outputs/grid/`에는 생성 스크립트 `gen_jobs.py`, 패턴별 jobs 파일, `scenes.json`, 소스 사본, 중단된 실행의 로그가 있음.

docs 반영: 사용자 요청으로 `scenario.tex`에 4절 "Scene Grid"를 추가함(축별 범위·간격·개수 표, 장면·실행 수, 음수 `D_O`의 뜻, 범위를 결과와 무관하게 정한다는 점). 5가지 패턴의 정의는 `simulation.tex` 1절을 가리키기만 함. 출력 폴더 이름, 실행 시간, worker 수는 문서에 넣지 않음. LaTeX 엔진이 없어 빌드는 하지 않았고 중괄호·`\begin`/`\end`·`$` 짝만 확인함.

사용자가 직접 고침(같은 날): `simulation.tex` 2절 Log 항목에서 "(needed by `scenario.tex`, Sec. 4)" 참조를 지움. 이 참조는 991f066에서 삭제된 예전 4절 "Expected Behavior and Checks"를 가리키던 것으로, 4절이 grid 절이 되면서 맞지 않게 됨. Fallback에 관한 절은 `scenario.tex`에 두지 않음(정의는 `cooperative_decision_making.tex` 3절, `system_overview.tex` 2절, `simulation.tex` 1절에 있음).

정하지 않은 것:
- grid를 언제, 어떤 코드로 실행할지(PR #10을 합치기 전인지 뒤인지).
- 5 패턴 비교 기준(2026-12-02 기준을 그대로 쓸지).
- Fallback을 grid에서 어떻게 평가할지(보류. `scenario.tex` 4절은 "Fallback Mode is evaluated as well"이라고만 적음).
- `D_obs` 기본값: `scenario.tex` 2절 표는 400 m → 150 m로 바뀌었고, `configs/v3.toml`의 `scene.D_obs`와 테스트 기대값은 400 m 그대로임. grid는 장면마다 `D_obs`를 지정하므로 영향이 없음. config와 테스트 기대값을 docs에 맞추기로 정했고(사용자, A안), 그 변경은 이 문서 변경과 따로 반영함.

## FCP 후보 7개 확장 (2026-12-04)

docs 변경(`fcp.tex`, `cooperative_decision_making.tex`, `simulation.tex`, 미커밋 상태)에 맞춰 FCP 후보를 A/C/D에서 j = −3..3으로 바꿈.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 후보 라벨은 부호 붙은 문자열 `"-3"…"-1"`, `"0"`, `"+1"…"+3"` (Q1 a) | `planners/fcp.py:fcp_label/fcp_index` | team | 해당 없음(docs는 j 표기) |
| config `planner.delta_v_A`/`delta_v_D` 삭제, `planner.delta_v = 3.0`, `planner.fcp_j_max = 3`(정수, ≥1) 추가. 옛 키는 unknown key로 거부 (Q2 a) | `config.py:PlannerConfig`, `configs/v3.toml` | team | 값은 docs와 같음 |
| A/C/D 기반 기존 테스트를 새 라벨·순서로 재작성 (Q3) | `tests/test_fcp.py`, `test_cooperation.py`, `test_nocomm.py`, `test_control.py`, `test_viz.py`, `test_multi_obstacle_loop.py` | team 승인 | 해당 없음 |
| 사전 필터로 버린 후보도 후보 목록에 infeasible로 남김(`status="discarded"`, 이유 기록). 출력·로그 형식은 그대로 | `planners/fcp.py:pre_solve_reason/plan_one` | AI-provisional(동작 영향 없음: 어차피 선택 대상 아님) | 해당 없음 |
| 선호 순서는 j의 부호와 \|j\|로 계산(`fcp_j_max`가 바뀌어도 docs 규칙 "그룹 안에서 \|j\| 작을수록 우선"을 따름) | `cooperation.py:_fcp_key_with_oap/_fcp_key_front/_fcp_key_rear` | docs | docs 그대로 |
| 시각화: decisions.png에 FCP 행 7개, 애니메이션 헤더 cost 칸은 후보가 많으면 좁은 간격·정수 반올림·infeasible은 ×로 표시 | `viz.py:_label_rows/_cost_slot/_header` | AI-provisional(표시만) | 해당 없음 |

검증(실행함):
- 전체 테스트 364개 통과. 경고 6개(`optimal_inaccurate`)는 변경 전 HEAD에서도 같음.
- 기본 장면 1회(scratchpad에 출력): 선택 결과는 변경 전과 같음(E `L`→`0`, O `0`). 120 cycle wall time 1.2 s → 2.3 s(두 차량 합계 cycle당 약 19 ms, 이 PC 기준).

남은 것(team):
- `scenario.tex` 그림·캡션의 A/C/D 표기, `ΔvA ≤ 5 m/s` 가정(open item).
- 50 ms 예산은 기본 장면에서 여유가 있으나 느린 PC·다른 장면에서는 측정하지 않음.

## 종방향 안전 여유 m_x, d_x^margin = 30 m 반영 (2026-12-04)

`simulation.tex` 3절 표의 `m_x`, `d_x^margin`이 10 m에서 30 m로 바뀜(사용자 확인: 의도한 변경). `scenario.tex` 그림·캡션의 FCP 표기와 `ΔvA ≤ 5 m/s` open item 삭제도 사용자가 docs에서 직접 고침.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| `selection.m_x = 30.0`, `planner.d_x_margin = 30.0` | `configs/v3.toml`, `tests/test_config.py` | team(docs) | `simulation.tex` 3절 |
| 10 m 여유를 전제로 짠 테스트 장면을 30 m 기준으로 다시 잡음(A안): LC 장면의 장애물 위치(중앙 165 m 정지, 목표 차로 −30 m·25.5 m/s와 45 m 정지, 겹침 구간 k = 44–50, 0–11, 4–26), 상대 차량 거리는 `(L_E+L)/2 + d_x_margin + 1 m`로 config에서 계산, 겹침 구간 기대값은 docs 공식으로 계산 | `tests/test_multi_obstacle.py:lane_change_scene`, `tests/test_nocomm.py:test_peer_keeps_its_own_length`, `tests/test_lane_change.py:test_overlap_window_spans_first_to_last_overlap`, `tests/test_cooperation.py:test_seven_by_seven_…` | team 승인(A안) / 장면 수치는 AI-provisional | 해당 없음 |
| grid 장면 회귀 테스트(`D_obs` = 80, `v0_E` = 32)는 그 장면을 찾은 당시 값(`m_x` = `d_x_margin` = 10 m)으로 고정. 30 m에서는 t = 0부터 feasible 조합이 없어 Fallback | `tests/test_lane_change.py:test_boundary_coincidence_does_not_break_an_ongoing_lane_change` | team 승인(A안) | 해당 없음 |

검증(실행함): 전체 테스트 367개 통과(경고 6개는 변경 전과 같음). 기본 장면 1회(scratchpad): 접촉·Fallback 없음, 선택 조합이 `L,0` 32 / `0,0` 88 → `L,0` 32 / `0,0` 62 / `+1,0` 26 cycle로 바뀜.

참고(team): 30 m 여유에서는 `D_obs`가 가까운 장면(예: grid 50–90 m)에서 Fallback이 늘 수 있음. `simulation.tex` 89·98행의 `scenario.tex` 참조(`≥1.92`, `d_safe ≤ 15 m`)는 `scenario.tex`에 해당 내용이 없음(기존부터).

## 장면 grid 범위 변경 반영 (2026-12-04)

`scenario.tex` 4절 표와 139행 개수가 바뀜(사용자가 docs에서 직접 수정, 커밋 8c0b488): `v0_E` 25–30 m/s(6개), `v0_O` 25–40 m/s(16개), `D_O` −100–100 m(21개, 변경 없음), `D_obs` 100–250 m(16개). 6 · 16 · 21 · 16 = 32,256 장면 × 5 패턴 = 161,280회. 위 "통신 패턴 비교용 장면 grid"의 48,510 장면 grid를 대체함.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| grid 축 범위와 개수를 새 표에 맞춤 | `scripts/gen_grid_jobs.py:AXES`, docstring | team(docs) | `scenario.tex` 4절 표 |
| 테스트 기대값 `GRID`, `N_SCENES = 32256` (사용자 승인) | `tests/test_gen_grid_jobs.py` | team(docs, 사용자 승인) | `scenario.tex` 4절 표 |

검증(실행함): 전체 테스트 367개 통과(경고 6개는 이전과 같음). grid 실행은 하지 않음.

미해결(team):
- 141행 "small `D_obs` that lead to Fallback Mode or contact": 최소 `D_obs`가 100 m가 되어 grid 안에 Fallback·접촉 장면이 남는지 확인하지 않음(`m_x` = `d_x_margin` = 30 m 기준 미실행).

## 비통신 의사결정 문서(`non_communicating_decision_making.tex`) 검토 결과 (2026-12-04)

사용자가 `docs/`에 비통신 동작(joint 궤적 이어 따라가기 / 각자 계획)을 추가함(미커밋). 검토 중 나온 질문에 대한 사용자 결정. 코드는 아직 바꾸지 않음.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| Fallback 차량도 상대 차량은 등속 장애물로 예측(실제는 `a_x^max` 감속). 문서 그대로 | `non_communicating_decision_making.tex` 5절 | team(사용자) | docs 그대로 |
| 유효성 조건 `F^{(m0)}_{i*j*}=1`은 m0에서 판정한 결과를 저장해 그대로 사용(현재 상태로 다시 검사하지 않음) | `non_communicating_decision_making.tex` 2–3절 | team(사용자) | docs 그대로 |
| 각자 계획 시 상대 차량(E/O)은 `\|p_y − 차선 중심\| > δ_lane`이면 이웃 차선에도 장애물로 배정(두 차선에 동시 배정). 각 차선에서는 그 차선 중심에 있는 장애물로 모델링(LC의 lane-center 모델 유지). LK·LC·FCP/OAP 판정("ahead")에 모두 적용 | 미구현 | team(사용자) | 반영됨: `scenario.tex` 3절 `𝓛_j = {n : \|p̂_y − p_y^{lane n}\| ≤ W_lane − δ_lane}` (경계 접촉 포함, 즉 중심에서 δ_lane 이상 벗어나면 이웃 차선 포함; 모든 비통신 차량에 적용, horizon 동안 고정), `ocp_lane_change.tex` 1절(차선마다 가상 장애물), `non_communicating_decision_making.tex` 5절 |
| `δ_lane = 0.8 m` (= d_1 = (W_lane − W)/2: 차체가 차선에 닿는 오프셋), config에 이름 있는 값으로 둠 | 미구현 | team(사용자) | 반영됨: `simulation.tex` 3절 표 |

미해결(team):
- ~~Fallback 상태를 통신 복구 시 어떻게 공유하는지~~ → 사용자가 docs에 반영함: 통신 cycle마다 계획 전에 Fallback 상태를 교환하고, 통신이 없으면 상대 모드는 모름. joint record는 차량마다 따로 가짐(`cooperative_decision_making.tex` 3절, `non_communicating_decision_making.tex` 1–4절, `simulation.tex` 1절).
- 두 차량이 각자 같은 차선으로 동시에 차선 변경하는 경우는 각자 계획에서 막지 못함(제한사항).
- `pdflatex`가 없어 docs 컴파일은 확인하지 않음.

## 불필요한 테스트 삭제 (2026-12-04)

비통신 설계 구현 전에 사용자 승인(A–D 묶음)을 받아 테스트 함수 10개(parametrize 포함 14개 케이스)를 삭제함. 코드 동작은 바뀌지 않음.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| A. 새 비통신 설계(joint 궤적 이어 따라가기)와 맞지 않는 테스트 삭제. 새 설계를 확인하는 테스트는 구현할 때 새로 작성 | `test_comm_patterns.py:test_cycles_without_communication_select_alone_from_the_measured_peer`, `:test_every_cycle_applies_its_own_selection`, `test_initial_state.py:test_each_vehicle_selects_from_its_own_previous_trajectory` | team(사용자) | 해당 없음 |
| B. 이미 없앤 키·옵션을 다시 확인하는 테스트 삭제(알 수 없는 키 거부는 `test_config.py`가 확인) | `test_nocomm.py:test_communication_delay_is_not_a_config_key`, `test_comm_patterns.py:test_enabled_is_no_longer_a_config_key`, `test_cli.py:test_removed_demo_options_are_rejected` | team(사용자) | 해당 없음 |
| C. 중복된 재현성 테스트 삭제(`test_simulation_loop.py`의 것만 남김) | `test_nocomm.py`, `test_comm_patterns.py`: `test_same_configuration_reproduces_the_run` | team(사용자) | 해당 없음 |
| D. 중복된 출력·그림 테스트 삭제(`test_cli.py:test_simulate_writes_outputs_and_figures`가 남음) | `test_nocomm.py:test_outputs_and_figures_of_a_run_with_one_vehicle_in_fallback`, `test_comm_patterns.py:test_outputs_and_figures_of_a_switching_run` | team(사용자) | 해당 없음 |

검증(실행함): 삭제 전 367개 통과(40.7 s), 삭제 후 353개 통과(34.1 s). 경고 6개(`optimal_inaccurate`)는 이전과 같음.
남은 공백: Fallback 차량이 있거나 통신이 바뀌는 실행에서 그림(GIF) 생성이 깨지지 않는지는 이제 테스트하지 않음(D).

## 비통신 의사결정 구현: joint record·유효성·이어 따라가기, 장애물 차선 배정 (2026-12-04)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| config 키 `planner.delta_lane = 0.8` 추가. `0 < δ_lane ≤ W_lane/2`가 아니면 거부(가장 가까운 차선이 항상 배정되고 최대 두 차선이라는 docs 문장에서 나온 범위) | `config.py:PlannerConfig/Config.__post_init__`, `configs/v3.toml` | team(사용자 승인) / 범위 검사는 docs에서 도출 | `simulation.tex` 3절, `scenario.tex` 3절 |
| 장애물 차선 집합 `obstacle_lanes`; `is_ahead`·`planning_mode`에 `delta_lane` 인자 추가(public 함수 시그니처 변경, docs 요구) | `scene.py`, `simulation.py:leading_obstacle/Planners.plan`, `planners/lane_change.py:setup` | docs | `scenario.tex` 3절, `ocp_lane_change.tex` 1절 |
| `extra_obstacles`도 S와 똑같이 joint record에 저장하고 유효성 검사에 넣음 | `simulation.py:joint_record/joint_validity` | team(사용자, 권장안) | docs에 없음(팀 확장 장애물) |
| 차량마다 따로 두는 joint record: 통신 cycle에서 마감 안에 쌍이 선택되면 저장, 유효성 실패·각자 계획·Fallback 진입 시 삭제. 통신 cycle에서 마감을 넘겨 이전 쌍을 유지하면 record도 유지(삭제 규칙에 해당하지 않음) | `simulation.py:run_simulation` | docs / 마감 유지 cycle은 docs 규칙 그대로 해석 | `non_communicating_decision_making.tex` 2절 |
| 유효성 실패 이유를 로그에 남김: `infeasible_pair`, `horizon`, `<차량>.<성분>`(처음 발견한 것) | `simulation.py:joint_validity`, `cycles.json:validity` | AI-provisional(로그만) | `simulation.tex` 2절 Log |
| cycle 로그에 `decision_mode`, `validity`, `continuation`(m0, k, pair, m0의 FCP/OAP) 추가, summary에 `continuation_cycles` 추가. 그림은 이어 따라간 cycle을 이전 후보·모드가 이어지는 것으로 그림 | `simulation.py`, `viz.py:_continued/_plan_mode/_driven_labels` | AI-provisional(로그·표시만) | `simulation.tex` 2절 Log |
| 전처리 인덱스 범위를 `0 ≤ k_v ≤ N`으로(이전 `1 ≤ k`; k = 0은 실제로 생기지 않음) | `simulation.py:select_initial_state` | docs | `simulation.tex` 1절 |
| 새 테스트 `tests/test_continuation.py`(22개). 기존 테스트 중 3개 파일은 함수 호출 인자(`delta_lane`)와 "ahead" 판정 기준만 docs 정의로 바꿈(기대값 변경 없음) | `tests/test_continuation.py`, `test_scene.py`, `test_multi_obstacle.py`, `test_multi_obstacle_loop.py`, `test_config.py` | docs | 해당 없음 |

| switching 장면 테스트 5개(통신 없는 cycle에 계획 실패·마감 초과를 주입)는 장면에 `planner.delta_p_x = planner.delta_v_y = 1e-12`(`NO_CONTINUATION`)를 넣어 record가 무효가 되게 하고 각자 계획을 하게 함. 확인하는 성질과 기대값은 그대로(A안) | `tests/test_comm_patterns.py` | team(사용자, 권장안) | 해당 없음 |

원인(기록): 통신이 없는 cycle 2–3에서 이제 joint 궤적을 이어 따라가므로 계획을 하지 않아, 위 5개 테스트가 주입한 조건이 작동하지 않았음.
검증(실행함): 전체 377개 통과(경고 6개는 이전과 같음). 기본 장면은 통신이 항상 있어 동작이 바뀌지 않음.

## FCP/LK 공통 횡방향 프로파일 (lateral_profile.tex) 구현 (2026-12-04)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| config 키 `planner.T_y_min = 1.0`, `T_y_max = 5.0`, `delta_T_y = 0.1` 추가(모두 양수, `T_y_min ≤ T_y_max`) | `config.py:PlannerConfig`, `configs/v3.toml` | docs 값 / 키 이름은 team(사용자 승인) | `simulation.tex` 3절 |
| `T_y_min > N h`이면 탐색할 T_y가 없어 FCP·LK가 항상 버려지므로 설정을 거부 | `config.py:PlannerConfig.__post_init__` | team(사용자, 권장안) | docs에 없음 |
| 횡방향 실현 가능성 검사(도로 끝, `v_y_max`, `a_y_max`)에 `solver.constraint_tol` 허용오차를 적용. 초기 v_y는 클리핑하지 않으므로, LC 궤적이 허용오차 안에서 `v_y_max`를 넘더라도 FCP/LK가 전부 버려지지 않게 함 | `planners/lateral.py:is_feasible` | team(사용자, 권장안) | docs에 없음 |
| 공통 프로파일은 `Planners.plan`에서 차량마다 한 번 만들고(폭 `W_E`/`W_O`), `FcpPlanner.plan`·`LaneKeepingPlanner.plan`에 마지막 인자 `lateral`(`LateralProfile` 또는 실현 불가 시 `None`)로 넘김(public 시그니처 변경). 실현 불가면 후보에 `reason="lateral profile infeasible"`, 선택된 T_y*는 `cost_terms["T_y"]` | `planners/lateral.py`, `planners/fcp.py`, `planners/lane_keeping.py`, `simulation.py:Planners.plan` | team(사용자 승인; 승인 때 말한 `p_y0, v_y0` 인자 대신 프로파일 객체를 넘기는 형태로 구현) | `simulation.tex` 1절, `fcp.tex` 2·4절, `ocp_lane_keeping.tex` 2절 |
| 궤적의 `a_y`(N개, 로그·그림만 사용)는 a_y(kh)를 샘플링, `kh > T_y*`이면 0 | `planners/lateral.py:lateral_profile` | AI-provisional(동작 영향 없음; docs는 p_y, v_y만 샘플링 명시) | docs에 없음 |
| 실현 가능성은 각 양(p_y, v_y, a_y)을 끝점과 docs의 극값 시각 전체 합집합에서 평가(각 양의 docs 검사 시각을 포함하므로 결과 동일) | `planners/lateral.py:check_times` | AI-provisional(구현 방식) | `lateral_profile.tex` 2절 |
| 기존 테스트: FCP/LK 호출에 차선 중심·정지 상태 프로파일(`at_centre`) 인자 추가, spy 2개 인자 추가. `test_continuation.py:test_record_expires_after_the_horizon`은 N = 5(Nh = 0.5 s)라 새 검사에 걸려 `planner.T_y_min=0.5` 설정 추가(기대값 변경 없음) | `tests/test_fcp.py`, `test_lane_keeping.py`, `test_control.py`, `test_bicycle.py`, `test_initial_state.py`, `test_continuation.py` | AI(호출 인자·설정 입력만) | 해당 없음 |
| 새 테스트 `tests/test_lateral_profile.py`, config 범위 검사 4개 | `tests/test_lateral_profile.py`, `tests/test_config.py` | docs | 해당 없음 |

검증(실행함): 전체 407개 통과(경고 6개는 이전과 같음).

## 시간 파라미터 한곳 정리 반영: N = 100(10 s 예측 구간), T_y^max·ΔT_y 유도값 (2026-12-04)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| `planner.N = 100`(Nh = 10 s) | `configs/v3.toml` | docs(team) | `simulation.tex` 1절 |
| config 키 `planner.T_y_max`, `planner.delta_T_y` 삭제. `PlannerConfig`의 읽기 전용 속성 `T_y_max = N h`, `delta_T_y = h`로 계산(N·h가 바뀌어도 따라감). 두 키를 넣으면 알 수 없는 키로 거부. `T_y_min ≤ T_y_max` 검사는 `T_y_min ≤ N h`와 같아져 삭제 | `config.py:PlannerConfig`, `configs/v3.toml` | team(사용자 승인, 권장안 a) | `simulation.tex` 3절 |
| `settling_times`의 상한을 `min(T_y_max, N h)` 대신 `T_y_max`로(docs 식 그대로, 값은 같음) | `planners/lateral.py:settling_times` | docs | `lateral_profile.tex` 3절 |
| `T_sim / h`가 양의 정수가 아니면 설정 거부 | `config.py:Config.__post_init__` | docs | `simulation.tex` 1절 |
| 전체 범위 그림의 앞쪽 최대 범위 `VIEW_AHEAD_MAX` 250 → 450 m(v_max·Nh = 400 m + 50 m). 그림만 바뀜 | `viz.py` | team(사용자 승인, 권장안) | docs에 없음(그림) |
| N = 50 전제 테스트 기대값 수정: 기본값 N = 100, T_y 탐색 91개·마지막 10 s, 거부 사례 `k_target=100`·`T_y_min=10.1`, 삭제된 두 키와 `T_sim=12.05`를 거부 사례로, CLI 배열 길이는 `N+1`로 계산, 마감 초과 테스트 `T_sim=10.5`(> Nh), `test_multi_obstacle.py` 주석 | `tests/test_config.py`, `test_lateral_profile.py`, `test_cli.py`, `test_time_budget.py`, `test_multi_obstacle.py` | team(사용자 승인) | 해당 없음 |

검증(실행함): 전체 408개 통과(47.5 s, 경고 17개). 변경 전 코드는 407개 통과, 경고 6개. 경고는 모두 같은 종류(`common.py:70` "Solution may be inaccurate")이고, N = 100에서 QP가 커져 늘어남. 해당 해를 받아들이는지는 기존 `solver.accept_inaccurate` 규칙을 따름.

## 변경 효과 비교용 스위치 `planner.continuation`과 1000개 장면 비교 실행 (2026-12-07)

docs의 주요 변경 세 가지(1. 직전 계획에서 시작 상태 선택, 2. FCP 후보 7개, 3. 비통신 joint 궤적 이어 따라가기)의 효과를 보기 위해, 브랜치를 따로 두지 않고 `main` 코드에서 설정만 바꿔 비교함.

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 비교 방식: 변경별 브랜치 대신 설정 override로 끔(B안) | — | team(사용자) | 해당 없음 |
| config 키 `planner.continuation`(bool, 기본 `true`) 추가. `false`이면 통신 없는 cycle에 joint record의 유효성 검사·이어 따라가기를 하지 않고 매번 각자 계획(`non_communicating_decision_making.tex` 5절). 통신 있는 cycle과 Fallback 규칙은 그대로. 비교 실행 전용이며 기본값은 docs 동작 | `config.py:PlannerConfig`, `configs/v3.toml`, `simulation.py:run_simulation` | team(사용자 승인) | docs에 없음(비교용 스위치) |
| 1번 끄기 = `planner.delta_{p_x,v_x,p_y,v_y}=1e-12`(항상 측정값으로 시작). 2번 끄기 = `planner.fcp_j_max=1`(Δv = 3이므로 예전 A/C/D, ΔvA = ΔvD = 3과 같은 후보) | `scripts/ablation.py:VARIANTS` | team(사용자 승인) | 해당 없음 |
| 비교 조합 4개: 전부 켬(`all_on`), 3 끔(`off3`), 2·3 끔(`off23`), 1·2·3 끔(`off123`). 1번을 끄면 유효성 검사도 같은 δ를 쓰므로 3번도 사실상 꺼짐 | `scripts/ablation.py:VARIANTS` | team(사용자) | 해당 없음 |
| 장면: scene grid(32,256개)에서 비복원 랜덤 1000개, seed 20261207. 통신 패턴 5개 전부 → 4 × 5 × 1000 = 20,000회 | `scripts/ablation.py:sample/N_SCENES/SEED` | team(사용자: 1000개·패턴 5개) / AI-provisional: seed 값 | 해당 없음 |

검증(실행함): 전체 테스트 411개 통과(새 테스트 3개 포함; 변경 전 408개 통과, 경고 17개는 변경 전과 같음). 새 테스트: `false`일 때 통신 없는 cycle은 모두 각자 계획하고 이어 따라가기 0회, 통신이 항상 있으면 스위치와 무관하게 결과 동일, `continuation=1`은 거부.
| 실행 스크립트를 `outputs/ablation/`의 일회성 파일(`gen_jobs.py`, `run.sh`, `summarize.py`)에서 `scripts/ablation.py`(하위 명령 `jobs`/`run`/`summarize`)로 옮기고 원래 스크립트는 삭제. 조합별 override를 jobs 파일에 직접 넣어 `run_batch.py`만으로 재현 가능 | `scripts/ablation.py`, `tests/test_ablation.py` | team(사용자 승인: 이동·테스트·삭제) | 해당 없음 |
| `run`은 한 batch에 stopped/error 실행이 있어도 나머지 batch를 계속 돌리고 마지막에 1을 반환. `summarize`는 metrics.json이 없는 실행(stopped/error)을 알 수 있게 jobs 수와 완료 수를 함께 표시 | `scripts/ablation.py:run/summarize` | AI-provisional(실행 편의, 동작 영향 없음) | 해당 없음 |
| 집계 지표: 접촉·Fallback(어느 차량이든)·도로 이탈·셋 다 없음(clean) 실행 수, 실행당 이어 따라가기 cycle 평균. 실현 cost 합은 아직 넣지 않음 | `scripts/ablation.py:outcome/summarize` | AI-provisional(평가 기준은 팀 확인 필요) | 해당 없음 |

테스트 `tests/test_ablation.py`(8개): 각 조합이 해당 설정만 바꾸는지, 샘플링 재현성·중복 없음·grid 포함, 모든 jobs 파일의 장면 목록·override, 판정 집계. 새 스크립트의 1000개 장면 샘플이 실행 중인 배치(`outputs/ablation/scenes.json`)와 같음을 확인함.

확인(실행함, 50_50 기본 장면 4 s): `off123`에서도 `cycles.json`의 `initial_state.source`가 `previous`로 기록되는 cycle이 있음(O가 차선 안에서 등속 FCP `j = 0`을 따라갈 때, 측정값이 계획값과 1e-12 이내로 같음). 이때 쓰인 값은 측정값과 1e-12 이내로 같으므로 "항상 측정값으로 시작"과 수치상 같음. 집계에서 `source`를 1번 꺼짐의 판정 기준으로 쓰면 안 됨.

### 조합별 통신 패턴 축소 (2026-12-07)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| `all_on`은 패턴 5개, `off3`는 통신 끊김이 있는 패턴 4개(100_0에서는 `all_on`과 같음), `off23`·`off123`는 100_0만. 효과 비교: 3 = `all_on` 대 `off3`(75_25–0_100), 2 = `all_on` 대 `off23`(100_0), 1 = `off23` 대 `off123`(100_0). 20,000회 → 11,000회. 통신이 끊길 때의 1·2번 효과는 보지 않음 | `scripts/ablation.py:PATTERNS_OF/batches` | team(사용자) | 해당 없음 |

검증(실행함): 전체 테스트 420개 통과(경고 17개 이전과 같음). 장면 2개 × 11 batch = 22회를 scratchpad에서 jobs → run → summarize까지 실행, 오류·중단 없음. 0_100에서는 협력 선택이 한 번도 없어 `all_on`도 이어 따라가기가 0회였음(장면 2개에서 확인).

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| `off3`에서 0_100도 뺌: 통신이 전혀 없으면 joint record가 저장되지 않아 이어 따라가기가 일어나지 않으므로 `all_on`과 같음(`test_without_any_communication_every_cycle_plans_independently`가 확인하는 성질). `off3`는 75_25·50_50·25_75만 → 10 batch, 10,000회 | `scripts/ablation.py:SWITCHING/PATTERNS_OF` | team(사용자) | 해당 없음 |

### FCP 후보 7개(이전 2번) 비교 제외와 번호 재지정 (2026-12-09)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| ablation에서 FCP 후보 7개 변경(`planner.fcp_j_max=1`)을 뺌. 남은 변경 번호를 1 = 직전 계획에서 시작 상태 선택, 2 = 비통신 joint 궤적 이어 따라가기로 다시 붙임 | `scripts/ablation.py` docstring | team(사용자) | 해당 없음 |
| 비교 조합 3개: `all_on`(패턴 5개), `off2`(continuation 끔, 75_25·50_50·25_75), `off12`(1·2 끔, 100_0). 효과 비교: 2 = `all_on` 대 `off2`, 1 = `all_on` 대 `off12`(100_0, 통신이 항상 있으면 2번은 효과 없음). 9 batch, 9,000회 | `scripts/ablation.py:VARIANTS/PATTERNS_OF` | team(사용자: A안) | 해당 없음 |
| 테스트 수정: 조합별 override 테스트를 `off2`·`off12`로 바꿈, `test_fcp_with_one_step_reproduces_the_former_a_c_d_targets` 삭제, 패턴 테스트 기대 batch 수 5+3+1 | `tests/test_ablation.py` | team(사용자 승인) | 해당 없음 |

주의: pptx의 1000개 장면 수치 중 1번 효과(`off23` 대 `off123`)는 FCP 후보 3개 조건이라 새 구성과 다름. `off12`(100_0) 1000회를 새로 실행해야 1번 효과를 새 정의로 얻을 수 있음(아직 실행 안 함). `all_on`·`off3`(= 새 `off2`)의 기존 결과는 override가 같으므로 같은 커밋이면 재사용 가능.

검증(실행함): 전체 테스트 418개 통과(변경 전 420개, 삭제 1개·파라미터 케이스 1개 감소, 경고 17개 같음). `jobs` 하위 명령으로 1000개 장면 × 9 batch jobs 파일 생성 확인.

### 재현 스크립트 `reproduce.sh` (2026-12-09)

| 결정 | 위치(파일:기호) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 저장소 최상위 `reproduce.sh` 한 줄로 환경 확인(`coop check`) → ablation `jobs`/`run`/`summarize` → 기본 장면 GIF 생성. 환경 설정은 `uv run --locked`에 맡김(uv만 필요) | `reproduce.sh` | team(사용자: A안) | 해당 없음 |
| `--quick` 모드: ablation 장면 100개(seed는 `SEED` 그대로, 1000개 샘플의 부분집합은 아님). 기본 출력 폴더는 전체 `outputs/reproduce`, quick `outputs/reproduce_quick` | `reproduce.sh:N_QUICK` | team(사용자) | 해당 없음 |
| 다시 실행하면 이어서 진행: 끝난 ablation job은 건너뜀, `episode.gif`가 있는 GIF 폴더는 유지하고, 없으면 미완성 폴더를 지우고 다시 생성. `run`이 실패 job을 보고해도 `summarize`까지 진행한 뒤 종료 코드로 알림 | `reproduce.sh` | AI-provisional(실행 편의, 동작 영향 없음) | 해당 없음 |

| GIF 장면은 `scripts/report_gifs.json`(`{name, set}` 목록, ablation jobs와 같은 형식)에 고정하고 `scripts/report_gifs.py`가 항목마다 `coop simulate --gif`를 실행. 실행 전에 이름 중복·override 유효성을 모두 검사. 출력은 `<out>/gifs/<name>`. 현재 항목은 기본 장면(`default`) 하나 | `scripts/report_gifs.py`, `scripts/report_gifs.json` | team(사용자: B안) | 해당 없음 |

테스트 `tests/test_report_gifs.py`(12개): 제공 목록 유효, 잘못된 목록 거부, before/after GIF만 남음, 끝난 GIF 건너뛰기·끊긴 작업 폴더 재실행, 실패 시 GIF 없음, 각 항목의 before/after 설정이 ablation jobs(같은 장면·패턴, before = `report_tables.TABLES`의 variant, after = `all_on`)와 같음.

| 보고서 GIF 4개: 개선 1 = s13264(100_0) `off12` 대 `all_on`, 개선 2 = s16872(50_50) `off2` 대 `all_on`. `outputs/reproduce_quick`(100개 장면)에서 `all_on`은 clean이고 끈 쪽만 접촉+Fallback인 장면 중 선택. `set`은 해당 jobs 파일에서 복사. `default` 항목은 뺌 | `scripts/report_gifs.json` | team(사용자) | 해당 없음 |

검증(실행함): 4개 항목을 scratchpad에서 렌더링, 결과가 ablation 실행과 같음(s13264 off12: E–S 접촉 5.19 s, Fallback 1.1 s / all_on: clean; s16872 off2: E–S 접촉 8.45 s, Fallback 3.7 s / all_on: clean).

| GIF 렌더링은 숨김 폴더(`.partial-<name>`)에 쓰고 끝나면 `<name>`으로 이름을 바꿈(`run_batch.py`와 같은 방식). `<name>` 폴더가 있으면 건너뜀. 이전 방식(`episode.gif` 존재로 완료 판단)은 `candidates.gif`를 쓰는 도중 끊긴 폴더를 완료로 잘못 판단했음 | `scripts/report_gifs.py:render` | AI-provisional(실행 편의, 동작 영향 없음) | 해당 없음 |
| `reproduce.sh`는 `--out`에 이미 있는 `scenes.json`의 장면 수가 이번 모드(100/1000)와 다르면 오류로 멈춤. 100개와 1000개 표본이 한 폴더에 섞이지 않게 함 | `reproduce.sh` | team(사용자 승인) | 해당 없음 |

| `reproduce.sh`는 uv를 설치하지 않음. 시작 시 uv가 없으면 설치 명령을 안내하고 종료 코드 1로 멈춤. README는 기존 내용을 지우고 재현 방법만 다시 씀(사전 조건 uv와 설치 명령, `reproduce.sh` 실행 명령, 옵션 `--quick`·`--out`·`--workers`, 출력 폴더 한 문단) | `reproduce.sh`, `README.md` | team(사용자: A안) | README |

| `reproduce.sh --out`의 상대 경로는 실행한 위치 기준으로 해석(스크립트가 저장소로 이동하기 전에 절대 경로로 바꿈). 기본 출력 폴더는 저장소 안 `outputs/` | `reproduce.sh` | AI-provisional(실행 편의, 동작 영향 없음) | README 해당 없음 |

| GIF 출력 정리: 장면마다 `<out>/gifs/improvement{1,2}_<scene>/`에 `before.gif`·`after.gif`만 남김. 각 GIF는 후보 GIF(`render_candidates_gif`, 원래 `candidates.gif`)를 이름만 바꾼 것. `episode.gif`·PNG·`metrics.json` 등은 만들지 않거나 숨김 작업 폴더와 함께 지움. 목록 형식을 `{name, before, after}`로 바꿈(이전 `{name, set}` 항목 4개 → 장면 2개) | `scripts/report_gifs.py`, `scripts/report_gifs.json` | team(사용자) | 해당 없음 |

| 보고서 표는 LaTeX 대신 PNG 이미지 2개(`improvement1.png`: 100_0 `off12`→`all_on`, `improvement2.png`: 75_25·50_50·25_75 `off2`→`all_on`). 열: 통신 패턴, 실행 수, 접촉 수 before/after, Fallback 수 before/after. after가 줄면 초록, 늘면 빨강. `summary.csv`에서 읽어 `<out>/tables`에 씀, `reproduce.sh`가 summarize 다음에 실행 | `scripts/report_tables.py` | team(사용자: 이미지, before/after, 접촉·Fallback 수); AI-provisional: 열 구성·색 | 해당 없음 |

테스트 `tests/test_report_tables.py`(4개): 표의 (variant, pattern)이 모두 ablation batch에 있는지, 행 값이 summary.csv와 같은지, before/after 실행 수가 다르면 거부, PNG 2개 생성.
