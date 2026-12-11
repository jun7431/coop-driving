#!/usr/bin/env bash
# Reproduce the report's quantitative tables and GIFs from a clean checkout.
#
# Requirement: uv (https://docs.astral.sh/uv/). uv creates the environment from uv.lock and
# downloads Python 3.12 if needed, so no separate setup step is required.
#
# Usage: bash reproduce.sh [--quick] [--saved-grid] [--out DIR] [--workers N]
#   --quick      ablation on 100 scenes instead of 1000 (same seed, different sample)
#   --saved-grid draw the scene-grid tables from scripts/grid_runs.csv.gz (the team's run of the
#                grid) instead of running the 161,280 grid simulations (about 8 h, 177 GB)
#   --out DIR    output folder, relative to the current folder; default outputs/reproduce
#                (outputs/reproduce_quick with --quick) in the repository
#   --workers N  parallel simulation processes; default: scripts/ablation.py WORKERS
#
# Every step can be run again on the same --out: finished ablation jobs and GIFs are skipped,
# so an interrupted run resumes. An --out made with another scene count (quick vs full) is
# refused, so the two samples never mix. GIF scenes: scripts/report_gifs.json (improvements) and
# scripts/report_case_gifs.json (qualitative cases); case figures are frames of the case GIFs
# (scripts/report_frames.json). The scene grid runs last; its finished jobs
# are skipped too. --quick does not change the grid.
set -euo pipefail

start_dir=$PWD   # a relative --out is taken from here, not from the repository
cd "$(dirname "$0")"

UV_INSTALL="curl -LsSf https://astral.sh/uv/install.sh | sh"
if ! command -v uv > /dev/null 2>&1; then
    echo "error: uv is required (https://docs.astral.sh/uv/). Install it with" >&2
    echo "  $UV_INSTALL" >&2
    echo "then open a new shell and run this script again." >&2
    exit 1
fi

N_FULL=1000
N_QUICK=100

quick=0
saved_grid=0
out=""
workers=()
value() {  # value of option $1, given as $2; fails if it is missing
    if [[ -z "${2:-}" || "$2" == --* ]]; then
        echo "$1 needs a value" >&2
        exit 2
    fi
}
while [[ $# -gt 0 ]]; do
    case "$1" in
        --quick) quick=1; shift ;;
        --saved-grid) saved_grid=1; shift ;;
        --out) value "$1" "${2:-}"; out="$2"; [[ "$out" == /* ]] || out="$start_dir/$out"; shift 2 ;;
        --workers) value "$1" "${2:-}"; workers=(--workers "$2"); shift 2 ;;
        -h|--help) awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"; exit 0 ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done

if [[ $quick -eq 1 ]]; then
    n=$N_QUICK
    out=${out:-outputs/reproduce_quick}
else
    n=$N_FULL
    out=${out:-outputs/reproduce}
fi

run() { uv run --locked "$@"; }

echo "== environment check"
run coop check

echo "== ablation: $n scenes -> $out/ablation"
scenes_file="$out/ablation/scenes.json"
if [[ -f "$scenes_file" ]]; then
    have=$(run python -c 'import json, sys; print(len(json.load(open(sys.argv[1]))))' "$scenes_file")
    if [[ "$have" != "$n" ]]; then
        echo "error: $out/ablation holds $have scenes, this run uses $n; choose another --out" >&2
        exit 2
    fi
fi
run python scripts/ablation.py jobs --out "$out/ablation" --n "$n"
# run returns 1 if any job stopped or failed; summarize still reports it, so do not abort here.
run python scripts/ablation.py run --out "$out/ablation" "${workers[@]}" || ablation_status=$?
run python scripts/ablation.py summarize --out "$out/ablation"

echo "== tables: improvement 1, 2 before/after -> $out/tables"
run python scripts/report_tables.py --summary "$out/ablation/summary.csv" --out "$out/tables"

echo "== GIFs: scenes of scripts/report_gifs.json and report_case_gifs.json -> $out/gifs"
run python scripts/report_gifs.py --out "$out/gifs"
run python scripts/report_gifs.py --out "$out/gifs" --list scripts/report_case_gifs.json

echo "== figures: case frames of scripts/report_frames.json -> $out/figures"
run python scripts/report_frames.py --gifs "$out/gifs" --out "$out/figures"

if [[ $saved_grid -eq 1 ]]; then
    runs=scripts/grid_runs.csv.gz
    echo "== scene grid: saved runs $runs (no simulation)"
else
    runs="$out/grid/runs.csv.gz"
    echo "== scene grid: 32,256 scenes x 5 patterns -> $out/grid"
    run python scripts/grid.py jobs --out "$out/grid"
    # run returns 1 if any job stopped or failed; collect still writes the finished runs.
    run python scripts/grid.py run --out "$out/grid" "${workers[@]}" || grid_status=$?
    run python scripts/grid.py collect --out "$out/grid" "${workers[@]}" || grid_status=$?
fi
echo "== tables: scene grid, No V2V vs Ours -> $out/tables"
run python scripts/grid.py tables --runs "$runs" --out "$out/tables"

echo "== done: $out/ablation/summary.csv, tables in $out/tables, GIFs in $out/gifs, figures in $out/figures"
status=0
if [[ ${ablation_status:-0} -ne 0 ]]; then
    echo "warning: some ablation jobs stopped or failed (see jobs vs runs in the table)" >&2
    status=$ablation_status
fi
if [[ ${grid_status:-0} -ne 0 ]]; then
    echo "warning: some grid jobs stopped or failed (see runs per pattern in results_pattern.csv)" >&2
    status=$grid_status
fi
exit "$status"
