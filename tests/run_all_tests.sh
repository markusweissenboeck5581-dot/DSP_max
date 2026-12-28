#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Markus Weissenböck
# SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial
#
# DSPMax - Central Host Validation Runner (Native Linux GCC + UBSan + Reference Checks)
# Run from Windows via: wsl.exe -d Ubuntu -- bash tests/run_all_tests.sh

set -u
set -o pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
BUILD_ROOT="${ROOT_DIR}/build_host"

CC="${CC:-gcc}"
PYTHON_BIN="${PYTHON_BIN:-python3}"

if [[ "${CC}" == *"arm-none-eabi"* ]]; then
    echo "ERROR: Host tests must use native Linux GCC, never arm-none-eabi-gcc (CC=${CC})." >&2
    exit 2
fi

if ! command -v "${CC}" >/dev/null 2>&1; then
    echo "ERROR: Host compiler '${CC}' not found in PATH." >&2
    exit 2
fi

if ! command -v "${PYTHON_BIN}" >/dev/null 2>&1; then
    echo "ERROR: Python interpreter '${PYTHON_BIN}' not found in PATH." >&2
    exit 2
fi

# Mandatory host compiler & UBSan flags (GEMINI.md Section 3):
# - Assertions remain enabled (no -DNDEBUG)
# - Production DSP sources compiled with full UBSan instrumentation
MANDATORY_CFLAGS=(
    -std=c11
    -O2
    -g
    -Wall
    -Wextra
    -Werror
    -fsanitize=undefined
    -fno-sanitize-recover=all
    -Itests/stubs
    -Isrc
)

export UBSAN_OPTIONS="print_stacktrace=1:halt_on_error=1"

rm -rf "${BUILD_ROOT}"
mkdir -p "${BUILD_ROOT}"

TOTAL_TESTS=0
PASSED_TESTS=0
FAILED_TESTS=0
declare -a RESULTS=()

cd "${ROOT_DIR}" || exit 2

echo "========================================================================"
echo "DSPMax Host Validation (UBSan)"
echo "  Compiler : $(${CC} --version | head -n 1)"
echo "  Flags    : ${MANDATORY_CFLAGS[*]}"
echo "  Python   : $(${PYTHON_BIN} --version 2>&1)"
echo "  BuildDir : ${BUILD_ROOT}"
echo "========================================================================"

# Resolve production C dependencies for a given tests/test_*.c file automatically.
discover_test_sources() {
    local test_file="$1"
    local -a srcs=("${test_file}")

    # 1. Explicit metadata override: '// TEST_SOURCES: src/foo.c src/bar.c'
    local explicit_srcs
    explicit_srcs="$(grep -E '^[[:space:]]*//[[:space:]]*TEST_SOURCES:' "${test_file}" | sed -E 's/.*TEST_SOURCES:[[:space:]]*//' || true)"
    if [[ -n "${explicit_srcs}" ]]; then
        for s in ${explicit_srcs}; do
            srcs+=("${s}")
        done
        echo "${srcs[*]}"
        return 0
    fi

    # 2. Scan for directly included .c files (e.g. '#include "fir_filter.c"').
    #    If none, auto-link src/<header>.c for any '#include "<header>.h"' that exists in src/.
    if ! grep -Eq '^[[:space:]]*#[[:space:]]*include[[:space:]]*"[^"]+\.c"' "${test_file}"; then
        local headers
        headers="$(grep -Eo '^[[:space:]]*#[[:space:]]*include[[:space:]]*"[^"]+\.h"' "${test_file}" | sed -E 's/.*"([^"]+)\.h"/\1/' || true)"
        for h in ${headers}; do
            local candidate="src/$(basename "${h}").c"
            if [[ -f "${candidate}" ]]; then
                srcs+=("${candidate}")
            fi
        done
    elif grep -Eq '^[[:space:]]*#[[:space:]]*include[[:space:]]*"fir_filter\.c"' "${test_file}"; then
        srcs+=("src/hdcd_decoder.c")
    fi

    echo "${srcs[*]}"
}

discover_test_ldflags() {
    local test_file="$1"
    local explicit_ld
    explicit_ld="$(grep -E '^[[:space:]]*//[[:space:]]*TEST_LDFLAGS:' "${test_file}" | sed -E 's/.*TEST_LDFLAGS:[[:space:]]*//' || true)"
    if [[ -n "${explicit_ld}" ]]; then
        echo "${explicit_ld}"
    else
        echo "-lm"
    fi
}

# 1. Discover and run all C host tests (tests/test_*.c) and Python checks
#    (tests/verify_*.py) in parallel while preserving full per-test reporting.
shopt -s nullglob
C_TESTS=(tests/test_*.c)
PY_TESTS=(tests/verify_*.py)
shopt -u nullglob

LOG_DIR="${BUILD_ROOT}/.logs"
mkdir -p "${LOG_DIR}"
MAX_JOBS="${DSPMAX_TEST_JOBS:-$(nproc 2>/dev/null || echo 4)}"
if [[ "${MAX_JOBS}" -lt 1 ]]; then
    MAX_JOBS=1
fi

run_c_test() {
    local test_file="$1"
    local test_name test_build_dir test_bin log_file status_file
    test_name="$(basename "${test_file}" .c)"
    test_build_dir="${BUILD_ROOT}/${test_name}"
    test_bin="${test_build_dir}/${test_name}"
    log_file="${LOG_DIR}/${test_name}.log"
    status_file="${LOG_DIR}/${test_name}.status"
    mkdir -p "${test_build_dir}"

    local -a test_srcs=()
    local -a test_ldflags=()
    read -r -a test_srcs <<< "$(discover_test_sources "${test_file}")"
    read -r -a test_ldflags <<< "$(discover_test_ldflags "${test_file}")"

    {
        echo "[BUILD C] ${test_file} (sources: ${test_srcs[*]})"
        "${CC}" "${MANDATORY_CFLAGS[@]}" "${test_srcs[@]}" "${test_ldflags[@]}" -o "${test_bin}"
        local cc_rc=$?
        if [[ ${cc_rc} -ne 0 ]]; then
            echo "[FAIL] ${test_name}: compilation failed (exit code ${cc_rc})"
            echo "FAIL|${test_name}|compile exit=${cc_rc}" > "${status_file}"
            return 0
        fi
        echo "[RUN C]   ${test_bin}"
        "${test_bin}"
        local run_rc=$?
        if [[ ${run_rc} -ne 0 ]]; then
            echo "[FAIL] ${test_name}: runtime/UBSan/assertion failure (exit code ${run_rc})"
            echo "FAIL|${test_name}|run exit=${run_rc}" > "${status_file}"
        else
            echo "[PASS] ${test_name} (exit code 0)"
            echo "PASS|${test_name}|exit=0 (UBSan clean)" > "${status_file}"
        fi
    } > "${log_file}" 2>&1
}

run_py_test() {
    local py_file="$1"
    local py_name log_file status_file
    py_name="$(basename "${py_file}")"
    log_file="${LOG_DIR}/${py_name}.log"
    status_file="${LOG_DIR}/${py_name}.status"

    {
        echo "[RUN PY]  ${py_file}"
        "${PYTHON_BIN}" "${py_file}"
        local py_rc=$?
        if [[ ${py_rc} -ne 0 ]]; then
            echo "[FAIL] ${py_name}: verification failed (exit code ${py_rc})"
            echo "FAIL|${py_name}|exit=${py_rc}" > "${status_file}"
        else
            echo "[PASS] ${py_name} (exit code 0)"
            echo "PASS|${py_name}|exit=0" > "${status_file}"
        fi
    } > "${log_file}" 2>&1
}

echo "  Jobs     : ${MAX_JOBS}"
echo "========================================================================"

declare -a ORDERED_NAMES=()
declare -a JOB_PIDS=()

wait_for_slot() {
    while [[ "${#JOB_PIDS[@]}" -ge "${MAX_JOBS}" ]]; do
        local -a remaining=()
        local reaped=0
        for pid in "${JOB_PIDS[@]}"; do
            if kill -0 "${pid}" 2>/dev/null; then
                remaining+=("${pid}")
            else
                wait "${pid}" 2>/dev/null || true
                reaped=1
            fi
        done
        JOB_PIDS=("${remaining[@]}")
        if [[ ${reaped} -eq 0 && "${#JOB_PIDS[@]}" -gt 0 ]]; then
            wait "${JOB_PIDS[0]}" 2>/dev/null || true
            JOB_PIDS=("${JOB_PIDS[@]:1}")
        fi
    done
}

# Launch heaviest Python reference script alongside C compilations.
for py_file in "${PY_TESTS[@]}"; do
    py_name="$(basename "${py_file}")"
    ORDERED_NAMES+=("${py_name}")
    wait_for_slot
    run_py_test "${py_file}" &
    JOB_PIDS+=($!)
done

for test_file in "${C_TESTS[@]}"; do
    test_name="$(basename "${test_file}" .c)"
    ORDERED_NAMES+=("${test_name}")
    wait_for_slot
    run_c_test "${test_file}" &
    JOB_PIDS+=($!)
done

for pid in "${JOB_PIDS[@]}"; do
    wait "${pid}" 2>/dev/null || true
done

for name in "${ORDERED_NAMES[@]}"; do
    echo ""
    cat "${LOG_DIR}/${name}.log"
    TOTAL_TESTS=$((TOTAL_TESTS + 1))
    IFS='|' read -r st nm detail < "${LOG_DIR}/${name}.status"
    if [[ "${st}" == "PASS" ]]; then
        PASSED_TESTS=$((PASSED_TESTS + 1))
        RESULTS+=("PASS | ${nm} | ${detail}")
    else
        FAILED_TESTS=$((FAILED_TESTS + 1))
        RESULTS+=("FAIL | ${nm} | ${detail}")
    fi
done

echo ""
echo "========================================================================"
echo "DSPMax Host Test Summary"
echo "  Executed : ${TOTAL_TESTS}"
echo "  Passed   : ${PASSED_TESTS}"
echo "  Failed   : ${FAILED_TESTS}"
for line in "${RESULTS[@]}"; do
    echo "  - ${line}"
done
echo "========================================================================"

if [[ ${TOTAL_TESTS} -eq 0 ]]; then
    echo "ERROR: No host tests found in tests/." >&2
    exit 1
fi

if [[ ${FAILED_TESTS} -ne 0 ]]; then
    exit 1
fi

exit 0
