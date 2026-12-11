# Cooperative Trajectory Planning for Two Communicating Vehicles with Delay

## uv 설치

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
```

## 재현

```bash
bash reproduce.sh
```

Ubuntu 20.04 이상과 WSL2에서 검증했으며, macOS와 Windows에서는 작동하지 않을 수 있습니다.
개선 1·2의 ablation 표, GIF와 보고서 7절 그림, 장면 grid(32,256개 장면 × 통신 패턴 5개 = 161,280회)의 No V2V 대 Ours 표를 차례로 만듭니다.

예상 시간: ablation과 GIF는 약 70분(20코어, `--workers 18`), `--quick`이면 약 8분입니다. Grid를 모두 사용하는 full simulation은 약 8시간 15분(32코어, worker 24개)이고 디스크를 약 177 GB 쓰므로 미리 공간을 확보해주세요. 첫 실행은 환경 설치 시간이 더 걸립니다.

Full simulation 없이 빠르게 확인하려면 `bash reproduce.sh --quick --saved-grid`를 쓰세요.

| 옵션 | 설명 |
| --- | --- |
| `--quick` | ablation을 장면 1000개 대신 100개로 실행 (grid에는 영향 없음) |
| `--saved-grid` | Full simulation을 실행하지 않고 저장된 결과(`scripts/grid_runs.csv.gz`, commit 3f1892e)에서 표만 만듦 |
| `--out DIR` | 출력 폴더 (기본 `outputs/reproduce`, `--quick`이면 `outputs/reproduce_quick`) |
| `--workers N` | 병렬 프로세스 수 (기본 18) |

## 출력

| 경로 (`--out` 아래) | 내용 |
| --- | --- |
| `ablation/summary.csv` | 조합·통신 패턴별 접촉, Fallback, 도로 이탈, clean 실행 수 |
| `ablation/<조합>/<패턴>/<장면>/` | 실행별 결과 (`metrics.json`, `cycles.json`, `steps.npz`) |
| `grid/<패턴>/<장면>/`, `grid/runs.csv.gz` | grid 실행별 결과와 실행마다 한 줄 요약 (`--saved-grid`이면 없음) |
| `tables/improvement1.png`, `improvement2.png` | 개선 1·2의 before/after 접촉·Fallback 수 |
| `tables/results_pattern.csv`, `.png` | 통신 패턴별 Fallback·접촉 수, E가 1차로에서 끝난 비율, E+O 이동 거리 |
| `tables/results_zone.csv`, `.png` | O의 출발 위치·상대 속도 구역별 No V2V → Ours |
| `tables/results_zone_patterns.csv` | 구역 × 패턴별 같은 지표 |
| `gifs/improvement1_s13264/`, `improvement2_s16872/` | 개선 전(`before.gif`)·후(`after.gif`) 애니메이션 |
| `gifs/case_expected_05/`, `case_unexpected_08/` | 정성 사례의 No V2V(`before.gif`)·통신 50%(`after.gif`) 애니메이션 |
| `figures/case_*.png` | 보고서 7절 그림 (정성 사례 GIF에서 캡처한 프레임) |
