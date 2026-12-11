# Cooperative Trajectory Planning for Two Communicating Vehicles with Delay

## uv 설치

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
```

## 재현

```bash
bash reproduce.sh
```

`reproduce.sh`는 다음을 차례로 만듭니다.

1. 개선 1·2의 ablation(장면 1000개)과 그 표
2. GIF와 보고서 7절 그림(GIF에서 캡처한 프레임)
3. 장면 grid 전체(32,256개 장면 × 통신 패턴 5개 = 161,280회)를 실행해 No V2V와 Ours를 비교하는 표

예상 시간과 용량:
- ablation과 GIF: 20코어, `--workers 18` 기준 약 70분입니다. `--quick`(장면 100개)이면 약 8분입니다.
- 장면 grid: 32코어, worker 24개 기준 약 8시간 15분입니다. 실행별 결과 폴더가 디스크를 약 177 GB 차지하므로 미리 여유 공간을 확인하세요.
- 첫 실행은 환경 설치 시간이 더 걸립니다.

grid를 돌리지 않으려면 `--saved-grid`를 쓰세요. 팀이 돌려 둔 grid 결과(`scripts/grid_runs.csv.gz`, commit 3f1892e로 실행)에서 표만 바로 만듭니다. 시뮬레이션은 결정적이므로 직접 돌려도 같은 결과가 나와야 합니다. 가장 빠른 확인은 `bash reproduce.sh --quick --saved-grid`입니다.

| 옵션 | 설명 |
| --- | --- |
| `--quick` | ablation을 장면 1000개 대신 100개로 실행 (grid에는 영향 없음) |
| `--saved-grid` | grid를 실행하지 않고 `scripts/grid_runs.csv.gz`에서 grid 표를 만듦 |
| `--out DIR` | 출력 폴더 (기본 `outputs/reproduce`, `--quick`이면 `outputs/reproduce_quick`) |
| `--workers N` | 병렬 프로세스 수 (ablation과 grid 모두, 기본 18) |

## 출력

| 경로 (`--out` 아래) | 내용 |
| --- | --- |
| `ablation/summary.csv` | 조합·통신 패턴별 접촉, Fallback, 도로 이탈, clean 실행 수 |
| `ablation/<조합>/<패턴>/<장면>/` | 실행별 결과 (`metrics.json`, `cycles.json`, `steps.npz`) |
| `tables/improvement1.png`, `improvement2.png` | 개선사항 1·2의 before/after 접촉·Fallback 수 표 |
| `gifs/improvement1_s13264/`, `gifs/improvement2_s16872/` | 같은 장면의 개선 전(`before.gif`)·후(`after.gif`) 애니메이션 |
| `gifs/case_expected_05/`, `gifs/case_unexpected_08/` | 정성 사례: No V2V(`before.gif`)와 통신 50%(`after.gif`) 애니메이션 |
| `figures/case_*.png` | 보고서 7절 그림: 정성 사례 GIF에서 결정이 갈리는 시점의 프레임 (`scripts/report_frames.json`) |
| `grid/<패턴>/<장면>/` | grid 실행별 결과 (`--saved-grid`이면 만들지 않음) |
| `grid/runs.csv.gz` | grid 실행마다 한 줄: Fallback·접촉 시각, E의 마지막 차로, 이동 거리 |
| `tables/results_pattern.csv`, `.png` | 통신 패턴별 Fallback·접촉 실행 수, E가 1차로에서 끝난 비율, E+O 이동 거리 |
| `tables/results_zone.csv`, `.png` | O의 출발 위치·상대 속도 구역별 No V2V → Ours |
| `tables/results_zone_patterns.csv` | 구역 × 패턴별 같은 지표 (E, O 이동 거리 따로) |
