#!/usr/bin/env bash
# Reproduce the report's quantitative tables and GIFs from a clean checkout.
#
# Requirement: uv (https://docs.astral.sh/uv/). uv creates the environment from uv.lock and
# downloads Python 3.12 if needed, so no separate setup step is required.
#
# Usage: bash reproduce.sh [--quick] [--out DIR] [--workers N]
#   --quick      ablation on 100 scenes instead of 1000 (same seed, different sample)
#   --out DIR    output folder, relative to the current folder; default outputs/reproduce
#                (outputs/reproduce_quick with --quick) in the repository
#   --workers N  parallel simulation processes; default: scripts/ablation.py WORKERS
#
# Every step can be run again on the same --out: finished ablation jobs and GIFs are skipped,
# so an interrupted run resumes. An --out made with another scene count (quick vs full) is
# refused, so the two samples never mix. GIF scenes: scripts/report_gifs.json.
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

echo "== GIFs: scenes of scripts/report_gifs.json -> $out/gifs"
run python scripts/report_gifs.py --out "$out/gifs"

echo "== done: $out/ablation/summary.csv, tables in $out/tables, GIFs in $out/gifs"
if [[ ${ablation_status:-0} -ne 0 ]]; then
    echo "warning: some ablation jobs stopped or failed (see jobs vs runs in the table)" >&2
    exit "$ablation_status"
fi
