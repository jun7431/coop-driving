# Cooperative Trajectory Planning for Two Communicating Vehicles with Delay

## uv 설치

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
```

## 재현

```bash
bash reproduce.sh
```

예상 시간(20코어, `--workers 18`): 전체(장면 1000개) 약 70분, `--quick`(장면 100개) 약 8분. 첫 실행은 환경 설치 시간이 더 걸립니다.

| 옵션 | 설명 |
| --- | --- |
| `--quick` | 장면 1000개 대신 100개로 실행 |
| `--out DIR` | 출력 폴더 (기본 `outputs/reproduce`, `--quick`이면 `outputs/reproduce_quick`) |
| `--workers N` | 병렬 프로세스 수 (기본 18) |

## 출력

| 경로 (`--out` 아래) | 내용 |
| --- | --- |
| `ablation/summary.csv` | 조합·통신 패턴별 접촉, Fallback, 도로 이탈, clean 실행 수 |
| `ablation/<조합>/<패턴>/<장면>/` | 실행별 결과 (`metrics.json`, `cycles.json`, `steps.npz`) |
| `tables/improvement1.png`, `improvement2.png` | 개선사항 1·2의 before/after 접촉·Fallback 수 표 |
| `gifs/improvement1_s13264/`, `gifs/improvement2_s16872/` | 같은 장면의 개선 전(`before.gif`)·후(`after.gif`) 애니메이션 |
