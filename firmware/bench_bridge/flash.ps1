# FLASHES THE BOARD over SWD with the ST-Link. Written for LATER use by the owner; it has never been run.
# Refuses to run unless called with -IUnderstandThisFlashesTheBoard.
#   powershell -ExecutionPolicy Bypass -File firmware\bench_bridge\flash.ps1 -IUnderstandThisFlashesTheBoard [-Profile esc]
# Before flashing: the motor supply is OFF (DC switch open or the power bank unplugged) and nothing spins. The bridge boots undriven.
# -Profile picks the build of build.ps1 (dcmotor is the default); -Bin names any other file.
param(
    [switch]$IUnderstandThisFlashesTheBoard,
    [ValidateSet("dcmotor", "esc")][string]$Profile = "dcmotor",
    [string]$Bin = ""
)
if ($Bin -eq "") { $Bin = "$env:USERPROFILE\build\aether\bridge\bench_bridge_$Profile.bin" }
$ErrorActionPreference = "Stop"
if (-not $IUnderstandThisFlashesTheBoard) {
    Write-Host "Refusing to run: this script writes the flash of the board."
    Write-Host "Call it with -IUnderstandThisFlashesTheBoard after reading docs\bench\BRIDGE.md, bring-up step 2."
    exit 2
}
if (-not (Test-Path $Bin)) { throw "binary not found: $Bin (run build.ps1 first)" }
$cli = Get-ChildItem "C:\ST\STM32CubeIDE_*\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.*\tools\bin\STM32_Programmer_CLI.exe" -ErrorAction SilentlyContinue |
    Sort-Object FullName | Select-Object -Last 1
if (-not $cli) { throw "STM32_Programmer_CLI.exe not found under C:\ST\STM32CubeIDE_*\...\externaltools.cubeprogrammer.*\tools\bin" }
Write-Host ("programmer: " + $cli.FullName)
# the command that is known to work on this board (Takt project): SWD 100 kHz, hot plug, halt, write, verify, reset
& $cli.FullName -c port=SWD freq=100 mode=HOTPLUG -halt -w $Bin 0x08000000 -v -rst
exit $LASTEXITCODE
