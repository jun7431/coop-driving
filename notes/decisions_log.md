# v3 초기 장면 데모의 임시 결정

사용자의 최신 요청은 v3의 초기 배치를 반영하고 제어는 초기 속도 유지로 두는 것입니다. 이 단계는 전체 v3 후보 생성·협상·추종 파이프라인을 구현한 것이 아닙니다. 팀 Design Doc은 작성하거나 수정하지 않았습니다.

| 결정 | 위치(파일:줄) | 누가 정함(team / AI-provisional) | 문서 반영 여부 |
|---|---|---|---|
| 직선 3차로, V1은 2차로 s=0, 사고 차량은 2차로 s=D_acc, V2는 1차로 s=−D_2 | `src/coopmerge/v3_scene.py:build_scene` | team: v3 §1–§3 및 사용자 재확인 | 프롬프트 반영 |
| v1=30, v2=35, D_acc=300, D_2=100, D_turn=2000 | `src/coopmerge/v3_scene.py:SceneConfig` | team: v3 §2 | 프롬프트 반영 |
| 가속도·곡률 0으로 초기 속도와 방향 유지 | `src/coopmerge/controller.py:compute_action` | team: 최신 사용자 요청 | 사용자 요청 반영 |
| W=3.5, L_veh=4.5, dt_sim=0.01 | `src/coopmerge/v3_scene.py:SceneConfig` | AI-provisional: v3의 PROVISIONAL 값 그대로 | 팀 확정 전 |
| 차량 폭 W_veh=1.8 | `src/coopmerge/v3_scene.py:SceneConfig` | AI-provisional | 팀 확정 전 |
| T_demo=15초는 이번 등속 데모의 최대 길이. T_plan이나 도착 검사로 해석하지 않음 | `src/coopmerge/v3_scene.py:SceneConfig` | AI-provisional | README 기재 |
| 초기 장면에는 Kit 운동식과 충돌 판정을 재사용. V2는 등속 로그로 재생하고 실제 협상은 실행하지 않음 | `src/coopmerge/v3_scene.py:build_scene` | AI-provisional | README·metrics 기재 |
| 런타임 속도 상한은 기존 기본값과 v1·v2의 최댓값. 35m/s를 30m/s로 자르지 않음 | `src/coopmerge/v3_scene.py:build_scene` | AI-provisional | 코드 기재 |
| 원본과 동일하게 첫 책임 충돌·도로이탈 시 실행 종료 | `src/coopmerge/sim/env.py` | AI-provisional: 원본 동작 유지 | README 기재 |
| 지도 해상도 0.25m, 종방향 여백 50m, 횡방향 여백 map_margin/10 | `src/coopmerge/v3_scene.py:build_scene` | AI-provisional | 코드 기재 |
| 기본 CLI는 v3 장면. 원본 데이터는 명시적인 --scenario kit로 선택 | `src/coopmerge/cli.py:main` | AI-provisional: 기존 Kit 장면과 혼동 방지 | README 기재 |
| 영상은 전체 배치와 V1 주변 [s−35,s+75]m를 함께 표시. 10fps·마지막 프레임 1초 유지 | `src/coopmerge/v3_viz.py:render_scene` | AI-provisional | 코드 기재 |
| 차량 아이콘은 화면에서 일정한 크기로 표시. 물리적 footprint와 별개 | `src/coopmerge/v3_viz.py:render_scene` | AI-provisional | 그림·README 기재 |

새 패키지는 추가하지 않았고 현재 Python 3.12 실행 환경을 유지합니다. Python 3.14·YAML 설정·전체 v3 파이프라인 구성은 아직 실행하지 않았습니다. v3 §10의 미확인 체크포인트 기대값도 새로 채우지 않았습니다.
