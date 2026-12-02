# Builds the bench bridge firmware for the STM32F407 with the ARM GCC of STM32CubeIDE (or one on PATH).
# Output goes OUTSIDE the repo: bench_bridge_<profile>.elf, .bin and .map in %USERPROFILE%\build\aether\bridge.
# Does not flash anything. Fails when the compiler prints a single warning.
#   powershell -ExecutionPolicy Bypass -File firmware\bench_bridge\build.ps1                       (dcmotor, the default)
#   powershell -ExecutionPolicy Bypass -File firmware\bench_bridge\build.ps1 -Profile esc
#   -Profile  dcmotor: brushed DC motor behind an H-bridge board, own ADC (bench v0). esc: brushless motor with an ESC.
#   -Driver   DC motor profile only: the driver family the pins are wired for: drv8833 (default), l9110, l298n, tb6612.
#   -Calibration (esc only) builds bench_bridge_esc_calibration.* with the hard maximum duty raised to 1.0 and the undervoltage
#   limit 0: ONLY for the ESC throttle calibration step of docs\bench\BRIDGE.md, never for anything else.
param([string]$OutDir = "$env:USERPROFILE\build\aether\bridge",
      [ValidateSet("dcmotor", "esc")][string]$Profile = "dcmotor",
      [ValidateSet("drv8833", "l9110", "l298n", "tb6612")][string]$Driver = "drv8833",
      [switch]$Calibration)
$ErrorActionPreference = "Stop"
$here = $PSScriptRoot

# 1. the compiler: PATH first, then the newest CubeIDE plugin folder
$gcc = (Get-Command arm-none-eabi-gcc -ErrorAction SilentlyContinue).Source
if (-not $gcc) {
    $bins = Get-ChildItem -Directory "C:\ST\STM32CubeIDE_*\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*\tools\bin" -ErrorAction SilentlyContinue |
        Sort-Object FullName
    if (-not $bins) { throw "arm-none-eabi-gcc not found on PATH nor under C:\ST\STM32CubeIDE_*\...\gnu-tools-for-stm32.*\tools\bin" }
    $bin = $bins[-1].FullName
    $gcc = Join-Path $bin "arm-none-eabi-gcc.exe"
    $env:PATH = "$bin;$env:PATH"
}
$bindir = Split-Path $gcc
$size = Join-Path $bindir "arm-none-eabi-size.exe"
$objcopy = Join-Path $bindir "arm-none-eabi-objcopy.exe"
Write-Host ("compiler: " + $gcc)
& $gcc --version | Select-Object -First 1

New-Item -ItemType Directory -Force $OutDir | Out-Null
if ($Calibration -and $Profile -ne "esc") { throw "-Calibration is for the esc profile only" }
$name = "bench_bridge_$Profile"
if ($Calibration) { $name = "${name}_calibration" }
Write-Host ("profile: $Profile" + $(if ($Profile -eq "dcmotor") { ", driver: $Driver" } else { "" }))
$elf = Join-Path $OutDir "$name.elf"
$bin = Join-Path $OutDir "$name.bin"
$map = Join-Path $OutDir "$name.map"
Remove-Item $elf, $bin, $map -ErrorAction SilentlyContinue

# 2. build. Soft float on purpose: the FPU is not enabled anywhere, so a hard float build would fault.
$common = @("startup.c", "main.c", "core\proto.c", "core\supervisor.c", "core\bridge.c", "core\conv.c",
            "hal\hal_core.c", "hal\hal_uart.c", "hal\hal_capture.c", "hal\rt.c")
$perProfile = if ($Profile -eq "esc") { @("hal\hal_pwm.c", "hal\hal_i2c.c", "hal\hal_onewire.c") } else { @("hal\hal_dcmotor.c") }
$sources = ($common + $perProfile) | ForEach-Object { Join-Path $here $_ }
$profileId = if ($Profile -eq "esc") { 1 } else { 2 }                       # BR_FW_ESC, BR_FW_DCMOTOR of profile.h
$driverId = @{ "drv8833" = 0; "l9110" = 1; "l298n" = 2; "tb6612" = 3 }[$Driver]   # BR_DRV_* of core/bridge_core.h
$flags = @("-mcpu=cortex-m4", "-mthumb", "-mfloat-abi=soft", "-Os", "-std=gnu99", "-Wall", "-Wextra",
           "-ffreestanding", "-fno-common", "-ffunction-sections", "-fdata-sections",
           "-nostdlib", "-nostartfiles", "-I", $here, "-DBR_FW_PROFILE=$profileId", "-DBR_FW_DC_DRIVER=$driverId")
if ($Calibration) { $flags += "-DBR_DEFAULT_DUTY_MAX=1.0", "-DBR_DEFAULT_V_MIN=0.0"; Write-Host "CALIBRATION BUILD: hard maximum duty 1.0, undervoltage limit 0" }
$link = @("-T", (Join-Path $here "link.ld"), "-Wl,--gc-sections", "-Wl,-Map=$map", "-o", $elf, "-lgcc")

$ErrorActionPreference = "Continue"
$out = & $gcc @flags @sources @link 2>&1 | ForEach-Object { "$_" }
$rc = $LASTEXITCODE
$ErrorActionPreference = "Stop"
$out | ForEach-Object { Write-Host $_ }
if ($rc -ne 0) { throw "compiler or linker failed (exit $rc)" }
$warnings = @($out | Where-Object { $_ -match "warning" })
if ($warnings.Count -gt 0) { throw ("" + $warnings.Count + " warning line(s): the build must have zero warnings") }

& $objcopy -O binary $elf $bin
if ($LASTEXITCODE -ne 0) { throw "objcopy failed" }
& $size $elf

# 3. vector table check: first word = initial stack pointer inside RAM, second = reset handler, odd (Thumb), inside flash
$b = [System.IO.File]::ReadAllBytes($bin)
$sp = [BitConverter]::ToUInt32($b, 0)
$rst = [BitConverter]::ToUInt32($b, 4)
Write-Host ("vector table: initial SP = 0x{0:X8}, reset handler = 0x{1:X8}, bin size = {2} bytes" -f $sp, $rst, $b.Length)
$okSp = ($sp -gt 0x20000000) -and ($sp -le 0x20010000)
$okRst = (($rst -band 1) -eq 1) -and ($rst -ge 0x08000000) -and ($rst -lt 0x08020000)
if (-not ($okSp -and $okRst)) { throw "vector table check FAILED: SP must be inside RAM and the reset handler odd and inside flash" }
Write-Host "vector table check: ok"
Write-Host "wrote $elf, $bin, $map (nothing was flashed)"
