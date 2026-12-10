#!/usr/bin/env bash
# Linux regression script mirroring scripts/run_all.ps1 for the unified Raegrand layout.
# Runs vslam_cfg.py --check, all Icarus-compatible RTL testbenches, sw/host/test/test_backend.py,
# and the PS->PL Buffer-B bridge testbench (tb_ps_bufb_match).
#
# Note: tb_system_top, tb_vslam_pl_top, tb_sec2_bugs, and tb_frontend_fixes instantiate
# rbrief_fast.sv + rbrief_lut.svh or full vslam_pl_top and are run via Vivado xsim
# on a Vivado-equipped machine.

set -u
set -o pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$REPO_ROOT" || exit 1

mkdir -p build build/logs

# -----------------------------------------------------------------------------
# 0. Config Sync Check (SV pkg <-> Python <-> C header <-> SVH)
# -----------------------------------------------------------------------------
echo "===================================================================="
echo "[CHECK] python3 common/model/vslam_cfg.py --check"
if ! python3 common/model/vslam_cfg.py --check 2>&1 | tee build/logs/vslam_cfg_check.log; then
    echo "[ERROR] vslam_cfg.py --check failed." >&2
    exit 1
fi

# -----------------------------------------------------------------------------
# 1. Pre-flight check: verify required vector/data files exist
# -----------------------------------------------------------------------------
REQUIRED_VECTORS=(
    "hw/pyramid/sim/level0_pixels.hex"
    "hw/pyramid/sim/level1_pixels.hex"
    "hw/pyramid/sim/level1_acc.hex"
    "hw/pyramid/sim/level2_pixels.hex"
    "hw/pyramid/sim/level2_acc.hex"
    "hw/pyramid/sim/level3_pixels.hex"
    "hw/pyramid/sim/level3_acc.hex"
    "hw/frontend_top/sim/level0_pixels.hex"
    "hw/frontend_top/sim/level0_kp_count.hex"
    "hw/frontend_top/sim/level1_kp_count.hex"
    "hw/frontend_top/sim/level2_kp_count.hex"
    "hw/frontend_top/sim/level3_kp_count.hex"
    "hw/frontend_top/sim/level0_gauss.hex"
    "hw/frontend_top/sim/level1_gauss.hex"
    "hw/frontend_top/sim/level2_gauss.hex"
    "hw/frontend_top/sim/level3_gauss.hex"
    "hw/frontend_top/sim/level0_fastscore.hex"
    "hw/frontend_top/sim/level1_fastscore.hex"
    "hw/frontend_top/sim/level2_fastscore.hex"
    "hw/frontend_top/sim/level3_fastscore.hex"
    "hw/frontend_top/sim/level0_kp.hex"
    "hw/frontend_top/sim/level1_kp.hex"
    "hw/frontend_top/sim/level2_kp.hex"
    "hw/frontend_top/sim/level3_kp.hex"
    "hw/frontend_top/sim/vectors/pattern_rom.hex"
    "hw/orientation/sim/img.hex"
    "hw/orientation/sim/kps.txt"
    "hw/orientation/sim/expected_core.txt"
    "hw/orientation/sim/expected_top.txt"
    "hw/rbrief/sim/vectors/trig_decoder.hex"
    "hw/rbrief/sim/vectors/pattern_rom.hex"
    "hw/rbrief/sim/vectors/windows.hex"
    "hw/rbrief/sim/vectors/params.hex"
    "hw/rbrief/sim/vectors/expected.hex"
    "hw/matcher/sim/sv_eu_cfg.hex"
    "hw/matcher/sim/sv_eu_stream.hex"
    "hw/matcher/sim/sv_eu_expected.hex"
)

missing_count=0
for vec in "${REQUIRED_VECTORS[@]}"; do
    if [[ ! -f "$vec" ]]; then
        echo "[ERROR] Missing required vector file: $vec" >&2
        missing_count=$((missing_count + 1))
    fi
done
if [[ "$missing_count" -gt 0 ]]; then
    echo "[ERROR] Aborting: $missing_count required vector file(s) missing." >&2
    exit 1
fi

# -----------------------------------------------------------------------------
# 2. Icarus RTL Test Suite
# Fields: name | top | tb_path | sim_dir | inc_dir | plusargs
# -----------------------------------------------------------------------------
TESTS=(
    "tb_image_pyramid|TBImagePyramid|hw/pyramid/tb/tb_image_pyramid.sv|hw/pyramid/sim||"
    "tb_orb_pyramid_top|tb_orb_pyramid_top|hw/pyramid/tb/tb_orb_pyramid_top.sv|hw/pyramid/sim||"
    "tb_frontend|TB_Frontend|hw/frontend_top/tb/tb_frontend.sv|hw/frontend_top/sim||"
    "tb_record_writer|tb_record_writer|hw/frontend_top/tb/tb_record_writer.sv|hw/frontend_top/sim||"
    "tb_orient_gap0|tb_orient|hw/orientation/tb/tb_orient.sv|hw/orientation/sim|hw/orientation/sim|"
    "tb_orient_gap40|tb_orient|hw/orientation/tb/tb_orient.sv|hw/orientation/sim|hw/orientation/sim|+gap=40"
    "tb_patch|tb_patch|hw/orientation/tb/tb_patch.sv|hw/orientation/sim|hw/orientation/sim|"
    "tb_trig_decoder|tb_trig_decoder|hw/rbrief/tb/tb_trig_decoder.sv|hw/rbrief/sim||"
    "tb_rbrief|tb_rbrief|hw/rbrief/tb/tb_rbrief.sv|hw/rbrief/sim||"
    "tb_rbrief_top|tb_rbrief_top|hw/rbrief/tb/tb_rbrief_top.sv|hw/rbrief/sim||"
    "tb_orb_match_sv|tb_orb_match_sv|hw/matcher/tb/tb_orb_match_sv.sv|hw/matcher/sim||"
)

declare -A COMPILE_STATUS
declare -a ROW_NAMES
declare -a ROW_COMPILE
declare -a ROW_RUN
declare -a ROW_RESULT

total_fail=0
total_pass=0

run_icarus_test() {
    local name="$1"
    local top="$2"
    local tb_path="$3"
    local sim_dir="$4"
    local inc_dir="$5"
    local plusargs="$6"

    local out_bin="$REPO_ROOT/build/${top}.out"
    local log_file="$REPO_ROOT/build/logs/${name}.log"
    local compile_log="$REPO_ROOT/build/logs/${top}_compile.log"

    echo "===================================================================="
    echo "[TEST] $name (top=$top, sim_dir=$sim_dir, args='${plusargs:-none}')"

    if [[ -z "${COMPILE_STATUS[$top]+x}" ]]; then
        local iverilog_cmd=(iverilog -g2012 -Wall)
        if [[ -n "$inc_dir" ]]; then
            iverilog_cmd+=("-I${inc_dir}")
        fi
        iverilog_cmd+=(-s "$top" -o "$out_bin" -c "scripts/rtl.f" "$tb_path")

        echo "[COMPILE] ${iverilog_cmd[*]}"
        local compile_rc=0
        "${iverilog_cmd[@]}" 2>&1 | tee "$compile_log" || compile_rc=$?
        if [[ "$compile_rc" -eq 0 ]]; then
            COMPILE_STATUS["$top"]="PASS"
        else
            COMPILE_STATUS["$top"]="FAIL($compile_rc)"
        fi
    fi

    local comp_res="${COMPILE_STATUS[$top]}"
    if [[ "$comp_res" != "PASS" ]]; then
        {
            echo "=== COMPILE FAILED ($comp_res) ==="
            cat "$compile_log"
        } > "$log_file"
        ROW_NAMES+=("$name")
        ROW_COMPILE+=("$comp_res")
        ROW_RUN+=("SKIP")
        ROW_RESULT+=("FAIL")
        total_fail=$((total_fail + 1))
        return
    fi

    local vvp_cmd=(vvp "$out_bin")
    if [[ -n "$plusargs" ]]; then
        vvp_cmd+=("$plusargs")
    fi

    echo "[RUN] (cd $sim_dir && ${vvp_cmd[*]})"
    local run_rc=0
    (cd "$sim_dir" && "${vvp_cmd[@]}") 2>&1 | tee "$log_file" || run_rc=$?

    local tb_pass=0
    if [[ "$name" == "tb_patch" ]]; then
        local plot_rc=0
        (cd "$sim_dir" && python3 patch_test.py plot) >> "$log_file" 2>&1 || plot_rc=$?
        if [[ "$run_rc" -eq 0 && "$plot_rc" -eq 0 ]] && grep -q '8/8 patches identical' "$log_file"; then
            tb_pass=1
        fi
    elif [[ "$run_rc" -eq 0 ]] && grep -qE '^[[:space:]]*TB_RESULT:[[:space:]]*PASS([[:space:]]|$)' "$log_file" && ! grep -qE '^[[:space:]]*TB_RESULT:[[:space:]]*FAIL' "$log_file"; then
        tb_pass=1
    fi

    ROW_NAMES+=("$name")
    ROW_COMPILE+=("$comp_res")
    if [[ "$run_rc" -eq 0 ]]; then
        ROW_RUN+=("OK(0)")
    else
        ROW_RUN+=("ERR($run_rc)")
    fi

    if [[ "$tb_pass" -eq 1 ]]; then
        ROW_RESULT+=("PASS")
        total_pass=$((total_pass + 1))
    else
        ROW_RESULT+=("FAIL")
        total_fail=$((total_fail + 1))
    fi
}

for entry in "${TESTS[@]}"; do
    IFS='|' read -r name top tb_path sim_dir inc_dir plusargs <<< "$entry"
    run_icarus_test "$name" "$top" "$tb_path" "$sim_dir" "$inc_dir" "$plusargs"
done

# -----------------------------------------------------------------------------
# 3. PS Backend Test (sw/host/test/test_backend.py) -> emits ps_bufb_*.hex
# -----------------------------------------------------------------------------
echo "===================================================================="
echo "[TEST] test_backend (python3 sw/host/test/test_backend.py)"
be_log="$REPO_ROOT/build/logs/test_backend.log"
be_rc=0
python3 sw/host/test/test_backend.py 2>&1 | tee "$be_log" || be_rc=$?

be_pass=0
if [[ "$be_rc" -eq 0 ]] && grep -qE '^[[:space:]]*BACKEND_TEST:[[:space:]]*PASS([[:space:]]|$)' "$be_log"; then
    be_pass=1
fi

ROW_NAMES+=("test_backend")
ROW_COMPILE+=("N/A")
if [[ "$be_rc" -eq 0 ]]; then
    ROW_RUN+=("OK(0)")
else
    ROW_RUN+=("ERR($be_rc)")
fi
if [[ "$be_pass" -eq 1 ]]; then
    ROW_RESULT+=("PASS")
    total_pass=$((total_pass + 1))
else
    ROW_RESULT+=("FAIL")
    total_fail=$((total_fail + 1))
fi

# -----------------------------------------------------------------------------
# 4. PS Buffer-B -> RTL orb_match_top bridge (needs ps_bufb_*.hex from Test F)
# -----------------------------------------------------------------------------
run_icarus_test "tb_ps_bufb_match" "tb_ps_bufb_match" "hw/frontend_top/tb/tb_ps_bufb_match.sv" "hw/matcher/sim" "" ""

# -----------------------------------------------------------------------------
# 5. Final Summary Table
# -----------------------------------------------------------------------------
echo ""
echo "===================================================================="
printf "%-22s | %-10s | %-8s | %-6s\n" "NAME" "COMPILE" "RUN" "RESULT"
printf "%-22s-+-%-10s-+-%-8s-+-%-6s\n" "----------------------" "----------" "--------" "------"
for i in "${!ROW_NAMES[@]}"; do
    printf "%-22s | %-10s | %-8s | %-6s\n" "${ROW_NAMES[$i]}" "${ROW_COMPILE[$i]}" "${ROW_RUN[$i]}" "${ROW_RESULT[$i]}"
done
echo "--------------------------------------------------------------------"
total_tests=$((total_pass + total_fail))
echo "TOTAL: ${total_pass}/${total_tests} PASSED, ${total_fail} FAILED"
echo "===================================================================="

if [[ "$total_fail" -gt 0 ]]; then
    exit 1
fi
exit 0
