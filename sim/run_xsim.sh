#!/usr/bin/env bash
# SPDX-License-Identifier: CERN-OHL-S-2.0
# Copyright (c) 2026 sScope Contributors
#
# Runs Vivado 2025.2 XSim cycle-exact L3 verification (+BP=0 and +BP=1) for
# sscope_rf_bridge, sscope_vna_pl, sscope_scope_pl, sscope_spec_pl, and sscope_display_pl.
#
# Usage:
#   ./sim/run_xsim.sh [work_dir] [target...]
#
# Targets: sscope_rf_bridge sscope_vna_pl sscope_scope_pl sscope_spec_pl sscope_display_pl (default: all)
# Environment variables:
#   VIVADO_BIN  Directory containing xvlog/xelab/xsim (default: auto-detected from PATH)

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RTL_CORE="$REPO_ROOT/rtl/core"
RTL_ADAPT="$REPO_ROOT/rtl/adapters"
SIM_DIR="$REPO_ROOT/sim"
VEC_DIR="$SIM_DIR/vectors"

WORK="${1:-$REPO_ROOT/build/xsim}"
if [ "$#" -gt 0 ]; then
    shift
fi

if [ "$#" -gt 0 ]; then
    TARGETS=("$@")
else
    TARGETS=(sscope_rf_bridge sscope_vna_pl sscope_scope_pl sscope_spec_pl sscope_display_pl)
fi

if [ -n "${VIVADO_BIN:-}" ]; then
    XVLOG="$VIVADO_BIN/xvlog"
    XELAB="$VIVADO_BIN/xelab"
    XSIM="$VIVADO_BIN/xsim"
else
    XVLOG="$(command -v xvlog)"
    XELAB="$(command -v xelab)"
    XSIM="$(command -v xsim)"
fi

mkdir -p "$WORK"
PIDS=()

run_one() {
    local tgt="$1"
    rm -rf "$WORK/$tgt"
    mkdir -p "$WORK/$tgt"
    (
        cd "$WORK/$tgt"
        if [ "$tgt" = "sscope_rf_bridge" ]; then
            "$XVLOG" -sv "$RTL_ADAPT/sscope_rf_bridge.v" "$SIM_DIR/tb_sscope_rf_bridge.sv" > compile.log 2>&1
            "$XELAB" -mt 4 -O2 tb_sscope_rf_bridge -s snap_bridge >> compile.log 2>&1
            "$XSIM" snap_bridge -R > sim.log 2>&1
            exit 0
        fi
        local tb=""
        local extra_elab=()
        case "$tgt" in
            sscope_vna_pl)     tb="$SIM_DIR/tb_sscope_vna.sv" ;;
            sscope_scope_pl)   tb="$SIM_DIR/tb_sscope_scope.sv" ;;
            sscope_spec_pl)    tb="$SIM_DIR/tb_sscope_spec.sv" ;;
            sscope_display_pl) tb="$SIM_DIR/tb_sscope_display.sv"; extra_elab=(-L unisims_ver) ;;
            *) echo "Unknown target: $tgt" >&2; exit 2 ;;
        esac
        "$XVLOG" -sv "$RTL_CORE/${tgt}.v" "$tb" > compile.log 2>&1
        "$XELAB" -mt 4 -O2 "${extra_elab[@]}" "$(basename "$tb" .sv)" -s "snap_${tgt}" >> compile.log 2>&1
        if [ "$tgt" = "sscope_display_pl" ]; then
            # Run +BP=0 and +BP=1 in parallel using isolated working dirs (no xsim_script.tcl collision!)
            mkdir -p "$WORK/$tgt/run_bp0" "$WORK/$tgt/run_bp1"
            cp -a "$WORK/$tgt/xsim.dir" "$WORK/$tgt/run_bp0/xsim.dir"
            cp -a "$WORK/$tgt/xsim.dir" "$WORK/$tgt/run_bp1/xsim.dir"
            local dump_args=()
            if [ -n "${SSCOPE_DISPLAY_DUMP_DIR:-}" ]; then
                mkdir -p "$SSCOPE_DISPLAY_DUMP_DIR"
                dump_args=(-testplusarg "DUMP_DIR=$SSCOPE_DISPLAY_DUMP_DIR")
            fi
            (cd "$WORK/$tgt/run_bp0" && "$XSIM" "snap_${tgt}" -R -testplusarg "VEC_DIR=$VEC_DIR" -testplusarg BP=0 "${dump_args[@]}" > "$WORK/$tgt/bp0.log" 2>&1) &
            local p0=$!
            (cd "$WORK/$tgt/run_bp1" && "$XSIM" "snap_${tgt}" -R -testplusarg "VEC_DIR=$VEC_DIR" -testplusarg BP=1 > "$WORK/$tgt/bp1.log" 2>&1) &
            local p1=$!
            wait "$p0" && wait "$p1"
        else
            "$XSIM" "snap_${tgt}" -R -testplusarg "VEC_DIR=$VEC_DIR" -testplusarg BP=0 > bp0.log 2>&1
            "$XSIM" "snap_${tgt}" -R -testplusarg "VEC_DIR=$VEC_DIR" -testplusarg BP=1 > bp1.log 2>&1
        fi
    )
}

for tgt in "${TARGETS[@]}"; do
    run_one "$tgt" &
    PIDS+=($!)
done

FAIL=0
for pid in "${PIDS[@]}"; do
    wait "$pid" || FAIL=1
done

for tgt in "${TARGETS[@]}"; do
    if [ "$tgt" = "sscope_rf_bridge" ]; then
        log="$WORK/$tgt/sim.log"
        if [ ! -f "$log" ] || ! grep -q "PASS TB_SSCOPE_RF_BRIDGE .*errors=0" "$log" || grep -q "^FAIL" "$log"; then
            echo "[FAIL] $tgt:"
            tail -n 30 "$WORK/$tgt/compile.log" 2>/dev/null || true
            tail -n 30 "$log" 2>/dev/null || true
            FAIL=1
        else
            grep "PASS TB_SSCOPE_RF_BRIDGE" "$log"
        fi
        continue
    fi
    case "$tgt" in
        sscope_vna_pl)     tag="TB_SSCOPE_VNA" ;;
        sscope_scope_pl)   tag="TB_SSCOPE_SCOPE" ;;
        sscope_spec_pl)    tag="TB_SSCOPE_SPEC" ;;
        sscope_display_pl) tag="TB_SSCOPE_DISPLAY" ;;
    esac
    for bp in bp0 bp1; do
        log="$WORK/$tgt/${bp}.log"
        if [ ! -f "$log" ] || ! grep -q "PASS ${tag} .*errors=0" "$log" || grep -q "^FAIL" "$log"; then
            echo "[FAIL] ${tgt} (${bp}):"
            tail -n 30 "$WORK/$tgt/compile.log" 2>/dev/null || true
            tail -n 30 "$log" 2>/dev/null || true
            FAIL=1
        else
            grep "PASS ${tag}" "$log"
        fi
    done
done
exit "$FAIL"
