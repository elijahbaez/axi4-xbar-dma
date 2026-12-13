#!/usr/bin/env bash
#===============================================================================
# File: run_formal.sh
# Description: Runs SymbiYosys formal verification (bmc, prove, cover) on all
#              targets inside WSL2 Ubuntu using YosysHQ OSS CAD Suite.
#===============================================================================
set -euo pipefail

export PATH="$HOME/oss-cad-suite/bin:$PATH"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FORMAL_DIR="$(cd "${SCRIPT_DIR}/../dv/formal" && pwd)"

echo "=== Formal Toolchain ==="
yosys -V
sby --version
boolector --version || true
bitwuzla --version || true

cd "${FORMAL_DIR}"

echo ""
echo "=== [1/2] Running xbar_formal.sby (bmc, prove, cover) ==="
sby -f xbar_formal.sby

echo ""
echo "=== [2/2] Running async_fifo_formal.sby (bmc, prove, cover) ==="
sby -f async_fifo_formal.sby

echo ""
echo "=== ALL FORMAL TARGETS PASSED ==="
