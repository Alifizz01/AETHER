# Regenerates every screenshot of AETHER Studio (1440 x 900 PNG, no window stays open).
# Usage: powershell -File tools\make_screenshots.ps1 [-Exe <aether_studio.exe>] [-OutDir <folder>]
# Without -Exe the script uses build\app\aether_studio.exe under the repository root.
# Exit code 0 when every shot was written, 1 when any shot failed.
param(
    [string]$Exe = "",
    [string]$OutDir = ""
)

# file name, then the arguments of that shot (--screenshot <file> is added below, the app renders 1440 x 900)
# One line per shot: add a line here to add a shot.
$shots = @(
    # Live simulation: multirotor
    @("studio_multirotor.png",       @("--vehicle", "multirotor", "--set", "wind_ms=8", "--set", "gust=0.3", "--run-seconds", "30")),
    @("studio_forces.png",           @("--vehicle", "multirotor", "--set", "wind_ms=8", "--set", "gust=0.3", "--run-seconds", "30", "--centre", "Forces")),
    @("studio_hexa.png",             @("--vehicle", "multirotor", "--rotors", "6", "--set", "payload_kg=1", "--run-seconds", "20")),
    @("studio_octo.png",             @("--vehicle", "multirotor", "--rotors", "8", "--set", "wind_ms=12", "--set", "gust=0.5", "--run-seconds", "30")),
    # Live simulation: fixed wing
    @("studio_plane.png",            @("--vehicle", "plane", "--run-seconds", "60")),
    @("studio_plane_forces.png",     @("--vehicle", "plane", "--set", "climb_ms=2", "--run-seconds", "30", "--centre", "Forces")),
    @("studio_plane_power.png",      @("--vehicle", "plane", "--run-seconds", "60", "--centre", "Power Curve")),
    @("studio_plane_headwind.png",   @("--vehicle", "plane", "--set", "headwind_ms=8", "--run-seconds", "60", "--centre", "Power Curve")),
    # Live simulation: VTOL
    @("studio_vtol.png",             @("--vehicle", "vtol", "--run-seconds", "60")),
    @("studio_vtol_path.png",        @("--vehicle", "vtol", "--run-seconds", "150", "--centre", "Flight Path")),
    @("studio_vtol_forces.png",      @("--vehicle", "vtol", "--run-seconds", "24", "--centre", "Forces")),
    @("studio_vtol_landed.png",      @("--vehicle", "vtol", "--run-seconds", "230", "--select", "vehicle")),
    # Property Inspector
    @("studio_inspector.png",        @("--vehicle", "multirotor", "--select", "motor", "--run-seconds", "10")),
    @("inspector_pack.png",          @("--vehicle", "multirotor", "--select", "pack", "--run-seconds", "10")),
    @("inspector_cell.png",          @("--vehicle", "multirotor", "--select", "cell", "--run-seconds", "10")),
    @("inspector_esc.png",           @("--vehicle", "multirotor", "--select", "inverter", "--run-seconds", "10")),
    @("inspector_propeller.png",     @("--vehicle", "multirotor", "--select", "propeller", "--run-seconds", "10")),
    @("inspector_airframe.png",      @("--vehicle", "multirotor", "--select", "airframe", "--run-seconds", "10")),
    @("inspector_environment.png",   @("--vehicle", "multirotor", "--select", "environment", "--set", "wind_ms=8", "--set", "gust=0.3", "--run-seconds", "10")),
    @("inspector_bench.png",         @("--vehicle", "multirotor", "--select", "bench", "--tab", "HARDWARE", "--run-seconds", "10")),
    # Warnings and limits
    @("state_warning.png",           @("--vehicle", "multirotor", "--set", "payload_kg=5", "--run-seconds", "10", "--bottom", "Diagnostics")),
    @("state_first_step_hold.png",   @("--vehicle", "plane", "--set", "airspeed_ms=60", "--run-seconds", "10")),
    @("state_cannot_hold.png",       @("--vehicle", "multirotor", "--set", "payload_kg=5", "--run-seconds", "400")),
    # Toolstrip tabs
    @("tab_model.png",               @("--tab", "MODEL", "--centre", "Model")),
    @("tab_hardware.png",            @("--tab", "HARDWARE", "--centre", "Model")),
    @("tab_analysis.png",            @("--tab", "ANALYSIS", "--centre", "Model")),
    @("tab_view.png",                @("--tab", "VIEW", "--centre", "Model")),
    # Studies
    @("study_operating_point.png",   @("--tab", "ANALYSIS", "--study", "operating-point")),
    @("study_chain_sweep.png",       @("--tab", "ANALYSIS", "--study", "chain-sweep")),
    @("study_motor_map.png",         @("--tab", "ANALYSIS", "--study", "motor-map")),
    @("study_inverter_map.png",      @("--tab", "ANALYSIS", "--study", "inverter-map")),
    @("study_capacity.png",          @("--tab", "ANALYSIS", "--study", "capacity")),
    @("study_load_types.png",        @("--tab", "ANALYSIS", "--study", "load-types")),
    @("study_mission.png",           @("--tab", "ANALYSIS", "--study", "mission")),
    # Hardware (virtual bench)
    @("study_bench_campaign.png",    @("--tab", "ANALYSIS", "--study", "bench-campaign")),
    @("study_shadow_run.png",        @("--tab", "HARDWARE", "--study", "shadow-run"))
)

$repo = Split-Path -Parent $PSScriptRoot
if (-not $OutDir) { $OutDir = Join-Path $repo "docs\img" }
if (-not $Exe) {
    $Exe = Join-Path $repo "build\app\aether_studio.exe"
    if (-not (Test-Path $Exe)) {
        Write-Host "FAIL  $Exe does not exist: build the program or pass -Exe <path to aether_studio.exe>"
        exit 1
    }
}
if (-not (Test-Path $Exe)) {
    Write-Host "FAIL  executable not found: $Exe"
    exit 1
}
if (Test-Path "C:\msys64\ucrt64\bin") { $env:PATH = "C:\msys64\ucrt64\bin;" + $env:PATH }
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

$failed = 0
foreach ($s in $shots) {
    $name = $s[0]
    $path = Join-Path $OutDir $name
    if (Test-Path $path) { Remove-Item $path -Force }
    # a space inside an argument needs quotes: Start-Process joins the list with spaces
    $argList = @($s[1] | ForEach-Object { if ($_ -match "\s") { '"' + $_ + '"' } else { $_ } }) + @("--screenshot", ('"' + $path + '"'))
    $p = Start-Process -FilePath $Exe -ArgumentList $argList -Wait -PassThru
    if ($p.ExitCode -eq 0 -and (Test-Path $path)) {
        Write-Host ("OK    {0}  {1} bytes" -f $name, (Get-Item $path).Length)
    } else {
        Write-Host ("FAIL  {0}  exit code {1}, file exists: {2}" -f $name, $p.ExitCode, (Test-Path $path))
        $failed++
    }
}
if ($failed -gt 0) { Write-Host "$failed of $($shots.Count) shots failed"; exit 1 }
Write-Host "all $($shots.Count) shots written to $OutDir"
exit 0
