#===============================================================================
# File: run_xsim_uvm.ps1
# Description: Compiles, elaborates, and runs a multi-seed UVM 1.2 regression
#              in AMD Vivado 2026.2 xsim for all four verification tests.
#===============================================================================
param(
    [string]$VivadoBin = "C:\AMDDesignTools\2026.2\Vivado\bin",
    [string[]]$Tests = @(
        "axi_sanity_test",
        "axi_contention_stress_test",
        "axi_sg_dma_chain_test",
        "axi_error_injection_test"
    ),
    [int[]]$Seeds = @(101, 202, 303),
    [string]$WorkDir = ""
)

$ErrorActionPreference = "Stop"

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
if ([string]::IsNullOrWhiteSpace($WorkDir)) {
    $WorkDir = Join-Path $RepoRoot "build\xsim_uvm"
}
New-Item -ItemType Directory -Force -Path $WorkDir | Out-Null

$xvlog = Join-Path $VivadoBin "xvlog.bat"
$xelab = Join-Path $VivadoBin "xelab.bat"
$xsim  = Join-Path $VivadoBin "xsim.bat"

$RtlFiles = @(
    "$RepoRoot\rtl\axi4_lite_if.sv",
    "$RepoRoot\rtl\axi4_stream_if.sv",
    "$RepoRoot\rtl\axi4_lite_xbar_2x2.sv",
    "$RepoRoot\rtl\async_axis_fifo.sv",
    "$RepoRoot\rtl\bram_axi_slave.sv",
    "$RepoRoot\rtl\axi_sg_dma.sv"
)
$SvaFiles = @(
    "$RepoRoot\dv\sva\axi4_lite_sva.sv",
    "$RepoRoot\dv\sva\async_fifo_sva.sv",
    "$RepoRoot\dv\sva\xbar_arbiter_sva.sv"
)
$UvmFiles = @(
    "$RepoRoot\dv\uvm\tb_sideband_if.sv",
    "$RepoRoot\dv\uvm\axi_pkg.sv",
    "$RepoRoot\dv\uvm\tb_uvm_top.sv"
)

Push-Location $WorkDir
try {
    Write-Host "=== [1/3] Compiling RTL + SVA + UVM 1.2 (xvlog) ===" -ForegroundColor Cyan
    & $xvlog -sv -L uvm -i "$RepoRoot\dv\uvm" @RtlFiles @SvaFiles @UvmFiles
    if ($LASTEXITCODE -ne 0) { throw "xvlog failed with exit code $LASTEXITCODE" }

    Write-Host "=== [2/3] Elaborating tb_uvm_top (xelab) ===" -ForegroundColor Cyan
    & $xelab -L uvm -timescale 1ns/1ps -debug typical tb_uvm_top -s tb_uvm_snap
    if ($LASTEXITCODE -ne 0) { throw "xelab failed with exit code $LASTEXITCODE" }

    Write-Host "=== [3/3] Running Multi-Seed UVM Regression ===" -ForegroundColor Cyan
    $results = @()
    $failures = 0

    foreach ($test in $Tests) {
        foreach ($seed in $Seeds) {
            $logName = "${test}_seed${seed}.log"
            $logFile = Join-Path $WorkDir $logName
            $covDir  = Join-Path $WorkDir "cov"
            New-Item -ItemType Directory -Force -Path $covDir | Out-Null
            $argsFile = Join-Path $WorkDir "run_args.f"
            Set-Content -Path $argsFile -Value "-R`n-sv_seed $seed`n-testplusarg UVM_TESTNAME=$test`n-log $logName`n-cov_db_dir cov`n-cov_db_name ${test}_s${seed}" -Encoding Ascii
            Write-Host "  -> Running $test (seed=$seed)..." -NoNewline
            & $xsim tb_uvm_snap -f "run_args.f" | Out-Null
            $rc = $LASTEXITCODE

            $content = Get-Content $logFile -Raw
            $uvmErr  = if ($content -match "UVM_ERROR\s*:\s*(\d+)") { [int]$Matches[1] } else { -1 }
            $uvmFat  = if ($content -match "UVM_FATAL\s*:\s*(\d+)") { [int]$Matches[1] } else { -1 }
            $svaErr  = ([regex]::Matches($content, "\[AXI4L_SVA:|\[ASYNC_FIFO_SVA\]|\[XBAR_SVA\]|Error:.*Assertion")).Count
            $covLine = if ($content -match "COV_SUMMARY.*?Cross Bins Hit=(\d+/\d+\s*\([\d\.]+%\))") { $Matches[1] } else { "n/a" }
            $sbLine  = if ($content -match "SB_SUMMARY.*?(MATCHES=\d+\s+ERRORS=\d+)") { $Matches[1] } else { "n/a" }

            $status = if ($rc -eq 0 -and $uvmErr -eq 0 -and $uvmFat -eq 0 -and $svaErr -eq 0) { "PASS" } else { "FAIL"; $failures++ }
            $color  = if ($status -eq "PASS") { "Green" } else { "Red" }
            Write-Host " $status (UVM_ERR=$uvmErr SVA_ERR=$svaErr COV=$covLine $sbLine)" -ForegroundColor $color

            $results += [PSCustomObject]@{
                Test    = $test
                Seed    = $seed
                Status  = $status
                UVM_Err = $uvmErr
                SVA_Err = $svaErr
                Cov     = $covLine
                SB      = $sbLine
            }
        }
    }

    Write-Host ""
    Write-Host "=== Regression Summary ===" -ForegroundColor Cyan
    $results | Format-Table -AutoSize

    if ($failures -gt 0) {
        Write-Host "REGRESSION FAILED: $failures run(s) failed." -ForegroundColor Red
        exit 1
    } else {
        Write-Host "ALL $($results.Count) UVM REGRESSION RUNS PASSED." -ForegroundColor Green
    }
} finally {
    Pop-Location
}
