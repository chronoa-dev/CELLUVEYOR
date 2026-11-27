<#
.SYNOPSIS
    Flashes Master or a specific Slave node binary to STM32F103C8T6 via ST-Link SWD.
.EXAMPLE
    .\scripts\flash_stm32.ps1 -Target master
    .\scripts\flash_stm32.ps1 -Target slave -SlaveId 4
#>
param(
    [Parameter(Mandatory = $true)]
    [ValidateSet('master', 'slave')]
    [string]$Target,

    [ValidateRange(1, 10)]
    [int]$SlaveId = 1,

    [string]$ProgrammerCli = "C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
)

$ErrorActionPreference = 'Stop'
$RepoRoot = Split-Path -Parent $PSScriptRoot

if (-not (Test-Path $ProgrammerCli)) {
    throw "STM32_Programmer_CLI.exe not found at '$ProgrammerCli'. Pass -ProgrammerCli with the installed path."
}

if ($Target -eq 'master') {
    $BinPath = "$RepoRoot\firmware\master\build\celluveyor_master.bin"
    if (-not (Test-Path $BinPath)) {
        make -C "$RepoRoot\firmware\master" -j4 all
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    }
} else {
    $BinPath = "$RepoRoot\firmware\slave\build\node_$SlaveId\celluveyor_slave_node$SlaveId.bin"
    if (-not (Test-Path $BinPath)) {
        make -C "$RepoRoot\firmware\slave" -j4 SLAVE_ID=$SlaveId all
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    }
}

Write-Host "Flashing $BinPath via ST-Link SWD..." -ForegroundColor Cyan
& $ProgrammerCli -c port=SWD -w $BinPath 0x08000000 -v -rst
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
Write-Host "Flash completed successfully!" -ForegroundColor Green
