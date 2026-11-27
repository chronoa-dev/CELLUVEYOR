<#
.SYNOPSIS
    Builds CELLUVEYOR STM32 firmware (Master + Slave nodes) and runs host C unit tests.
.PARAMETER AllSlaveNodes
    When specified, compiles binaries for all 10 hexagonal cell IDs (1..10).
.PARAMETER SlaveId
    Single Slave node ID (1..10) to compile when -AllSlaveNodes is omitted (default: 1).
#>
param(
    [switch]$AllSlaveNodes,
    [ValidateRange(1, 10)]
    [int]$SlaveId = 1
)

$ErrorActionPreference = 'Stop'
$RepoRoot = Split-Path -Parent $PSScriptRoot

Write-Host "=== 1/3 Running Host C Unit Tests ===" -ForegroundColor Cyan
make -C "$RepoRoot\firmware\tests" clean
make -C "$RepoRoot\firmware\tests" test
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "`n=== 2/3 Building STM32 Master Firmware ===" -ForegroundColor Cyan
make -C "$RepoRoot\firmware\master" clean
make -C "$RepoRoot\firmware\master" -j4 all
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "`n=== 3/3 Building STM32 Slave Firmware ===" -ForegroundColor Cyan
make -C "$RepoRoot\firmware\slave" clean
if ($AllSlaveNodes) {
    make -C "$RepoRoot\firmware\slave" all-nodes
} else {
    make -C "$RepoRoot\firmware\slave" -j4 SLAVE_ID=$SlaveId all
}
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "`nFirmware build & host test verification succeeded!" -ForegroundColor Green
