#!/bin/bash
set -eu
v=validation/hawkins_v2
e=validation/degenerate_evidence
r=openspec/changes/archive/2026-12-13-improve-degenerate-mapping-and-global-relocalization
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
run="$PWD/validation/hawkins_degenerate_$(date +%Y%m%d_%H%M%S)"
echo "$run" >"$e/latest"
logdir="$e/$(basename "$run")"
mkdir "$logdir"
echo "$run"
for action in plan mapping localization score audit; do
    if [ "$action" = score ]; then
        /usr/bin/python3 -B "$e/receipt_check.py" "$run" >"$logdir/receipts.log" 2>&1 || {
            echo "$(date +%T) sensor receipt mismatch" |tee -a "$logdir/status.log"
            cat "$logdir/receipts.log"
            exit 2
        }
        echo "$(date +%T) sensor receipts verified" |tee -a "$logdir/status.log"
    fi
    args=(--run "$run")
    if [ "$action" = plan ]; then args=(--lock "$r/baseline.sha256" --out "$run"); fi
    start=$(date +%s)
    echo "$(date +%T) $action starting" |tee -a "$logdir/status.log"
    set +e
    /usr/bin/python3 -B -u "$v/run_degenerate.py" "$action" "${args[@]}" >"$logdir/$action.log" 2>&1
    result=$?
    set -e
    echo "$(date +%T) $action exit=$result elapsed=$(($(date +%s)-start))s" |tee -a "$logdir/status.log"
    if [ "$result" -gt 1 ] || { [ "$result" != 0 ] && { [ "$action" = plan ] || [ "$action" = audit ]; }; }; then
        tail -13 "$logdir/$action.log"
        exit "$result"
    fi
done
