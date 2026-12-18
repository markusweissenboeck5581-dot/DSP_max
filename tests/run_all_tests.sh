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

# 1. Compile and execute every C host test (tests/test_*.c)
shopt -s nullglob
C_TESTS=(tests/test_*.c)
PY_TESTS=(tests/verify_*.py)
shopt -u nullglob

for test_file in "${C_TESTS[@]}"; do
    test_name="$(basename "${test_file}" .c)"
    test_build_dir="${BUILD_ROOT}/${test_name}"
    test_bin="${test_build_dir}/${test_name}"
    mkdir -p "${test_build_dir}"

    read -r -a test_srcs <<< "$(discover_test_sources "${test_file}")"
    read -r -a test_ldflags <<< "$(discover_test_ldflags "${test_file}")"

    TOTAL_TESTS=$((TOTAL_TESTS + 1))
    echo ""
    echo "[BUILD C] ${test_file} (sources: ${test_srcs[*]})"

    "${CC}" "${MANDATORY_CFLAGS[@]}" "${test_srcs[@]}" "${test_ldflags[@]}" -o "${test_bin}"
    cc_rc=$?
    if [[ ${cc_rc} -ne 0 ]]; then
        echo "[FAIL] ${test_name}: compilation failed (exit code ${cc_rc})"
        FAILED_TESTS=$((FAILED_TESTS + 1))
        RESULTS+=("FAIL | ${test_name} | compile exit=${cc_rc}")
        continue
    fi

    echo "[RUN C]   ${test_bin}"
    "${test_bin}"
    run_rc=$?
    if [[ ${run_rc} -ne 0 ]]; then
        echo "[FAIL] ${test_name}: runtime/UBSan/assertion failure (exit code ${run_rc})"
        FAILED_TESTS=$((FAILED_TESTS + 1))
        RESULTS+=("FAIL | ${test_name} | run exit=${run_rc}")
    else
        echo "[PASS] ${test_name} (exit code 0)"
        PASSED_TESTS=$((PASSED_TESTS + 1))
        RESULTS+=("PASS | ${test_name} | exit=0 (UBSan clean)")
    fi
done

# 2. Execute every Python numerical reference / verification script (tests/verify_*.py)
for py_file in "${PY_TESTS[@]}"; do
    py_name="$(basename "${py_file}")"
    TOTAL_TESTS=$((TOTAL_TESTS + 1))
    echo ""
    echo "[RUN PY]  ${py_file}"

    "${PYTHON_BIN}" "${py_file}"
    py_rc=$?
    if [[ ${py_rc} -ne 0 ]]; then
        echo "[FAIL] ${py_name}: verification failed (exit code ${py_rc})"
        FAILED_TESTS=$((FAILED_TESTS + 1))
        RESULTS+=("FAIL | ${py_name} | exit=${py_rc}")
    else
        echo "[PASS] ${py_name} (exit code 0)"
        PASSED_TESTS=$((PASSED_TESTS + 1))
        RESULTS+=("PASS | ${py_name} | exit=0")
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
