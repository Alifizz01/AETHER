# Packages AETHER Studio as a self-contained Windows folder (+ zip, + Start Menu shortcut).
# Usage: powershell -NoProfile -ExecutionPolicy Bypass -File tools\package.ps1 -Zip
param(
    [string]$BuildDir = "$env:USERPROFILE\build\aether\release",
    [string]$OutDir = "$env:USERPROFILE\Apps\AETHER-Studio",
    [string]$MsysRoot = 'C:\msys64\ucrt64',
    [switch]$SkipBuild, [switch]$Zip, [switch]$Shortcut
)
$ErrorActionPreference = 'Stop'

# ---- config block: the only part that differs between GAIA and AETHER ----
$ProgName = 'AETHER Studio'
$Target   = 'aether_studio'
$Folders  = @('data', 'missions')
$RepoUrl  = 'https://github.com/Alifizz01/AETHER'
$ExtraPlugins = @()    # plugins beyond the common list (AETHER: none needed for plain TCP)
# ---------------------------------------------------------------------------

$Repo  = Split-Path $PSScriptRoot -Parent
$Cmake = 'C:\Program Files\CMake\bin\cmake.exe'
$Ctest = Join-Path (Split-Path $Cmake) 'ctest.exe'
$Pacman = Join-Path (Split-Path $MsysRoot) 'usr\bin\pacman.exe'
$MsysBin = Join-Path $MsysRoot 'bin'
$Plugins = Join-Path $MsysRoot 'share\qt6\plugins'
$Objdump = Join-Path $MsysBin 'objdump.exe'
$n = 0
function Step($msg) { $script:n++; Write-Host ("[{0}] {1}" -f $script:n, $msg) }
function Fail($msg) { Write-Host "FAILED: $msg"; exit 1 }
function Check($what) { if ($LASTEXITCODE -ne 0) { Fail "$what (exit code $LASTEXITCODE)" } }

# Imported DLL names of one binary, from objdump.
function Get-Imports($file) {
    $lines = & $Objdump -p $file
    Check "objdump on $file"
    foreach ($l in $lines) { if ($l -match 'DLL Name:\s*(\S+)') { $Matches[1] } }
}
# Copy every imported DLL that MSYS2 has and OutDir lacks, until nothing new appears.
function Close-Deps {
    $added = @()
    do {
        $new = 0
        foreach ($f in Get-ChildItem $OutDir -Recurse -Include *.dll, *.exe) {
            foreach ($d in Get-Imports $f.FullName) {
                $src = Join-Path $MsysBin $d
                $dst = Join-Path $OutDir $d
                if ((Test-Path $src) -and -not (Test-Path $dst)) {
                    Copy-Item $src $dst; $new++; $added += $d
                }
            }
        }
    } while ($new -gt 0)
    if ($added) { Write-Host ("    added: " + ($added -join ', ')) }
}
# Imports that are neither in OutDir nor in System32 (used to name a missing DLL).
function Get-Missing {
    foreach ($f in Get-ChildItem $OutDir -Recurse -Include *.dll, *.exe) {
        foreach ($d in Get-Imports $f.FullName) {
            if (-not (Test-Path (Join-Path $OutDir $d)) -and -not (Test-Path (Join-Path "$env:windir\System32" $d))) { "$d (needed by $($f.Name))" }
        }
    }
}
# Run the packaged exe with a clean environment (no MSYS2, no Qt on PATH).
function Run-Packaged($arguments, $qpa) {
    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = Join-Path $OutDir "$Target.exe"
    $psi.Arguments = $arguments
    $psi.WorkingDirectory = $OutDir
    $psi.UseShellExecute = $false
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true
    $psi.EnvironmentVariables.Clear()
    $psi.EnvironmentVariables['PATH'] = "$env:windir\System32;$env:windir"
    foreach ($v in 'SystemRoot', 'windir', 'TEMP', 'TMP', 'LOCALAPPDATA', 'APPDATA', 'USERPROFILE') {
        $psi.EnvironmentVariables[$v] = [Environment]::GetEnvironmentVariable($v)
    }
    if ($qpa) { $psi.EnvironmentVariables['QT_QPA_PLATFORM'] = $qpa }
    $p = [System.Diagnostics.Process]::Start($psi)
    $so = $p.StandardOutput.ReadToEndAsync(); $se = $p.StandardError.ReadToEndAsync()
    if (-not $p.WaitForExit(90000)) { $p.Kill(); Fail "timeout: $Target $arguments" }
    $p.WaitForExit()
    [pscustomobject]@{ Code = $p.ExitCode; Out = $so.Result.Trim(); Err = $se.Result.Trim() }
}
function Expect-Ok($label, $r) {
    Write-Host ("    {0}: exit code {1}" -f $label, $r.Code)
    if ($r.Code -eq -1073741515) {
        Write-Host '    a DLL is missing (0xC0000135). Missing imports:'
        Get-Missing | ForEach-Object { Write-Host "      $_" }
    }
    if ($r.Code -ne 0) { Fail "$label failed: $($r.Err)" }
}

try {
    $env:PATH = "$MsysBin;$env:PATH"
    $exeBuilt = Join-Path $BuildDir "app\$Target.exe"

    # 1. configure, build, test
    if ($SkipBuild) { Step 'Build skipped (-SkipBuild)' } else {
        Step "Configure and build Release in $BuildDir"
        & $Cmake -S $Repo -B $BuildDir -G Ninja -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_COMPILER=$($MsysRoot -replace '\\','/')/bin/g++.exe" "-DCMAKE_PREFIX_PATH=$($MsysRoot -replace '\\','/')"
        Check 'cmake configure'
        & $Cmake --build $BuildDir
        Check 'cmake build'
        Step 'Run ctest'
        & $Ctest --test-dir $BuildDir --output-on-failure
        Check 'ctest'
    }
    if (-not (Test-Path $exeBuilt)) { Fail "exe not found: $exeBuilt" }

    # 2. fresh output folder (refuse anything that is not under the profile or looks like a repo)
    $OutDir = [IO.Path]::GetFullPath($OutDir).TrimEnd('\')
    if (-not $OutDir.StartsWith($env:USERPROFILE + '\', [StringComparison]::OrdinalIgnoreCase)) { Fail "OutDir is not under $env:USERPROFILE" }
    if ((Test-Path "$OutDir\.git") -or (Test-Path "$OutDir\CMakeLists.txt")) { Fail 'OutDir looks like a repository' }
    Step "Create $OutDir and copy the exe"
    if (Test-Path $OutDir) { Remove-Item $OutDir -Recurse -Force }
    New-Item -ItemType Directory -Path $OutDir | Out-Null
    Copy-Item $exeBuilt $OutDir

    # 3. windeployqt
    Step 'Run windeployqt6'
    & (Join-Path $MsysBin 'windeployqt6.exe') --release --no-translations --no-compiler-runtime (Join-Path $OutDir "$Target.exe")
    Check 'windeployqt6'

    # 4. dependency closure
    Step 'Close the DLL dependency set'
    Close-Deps

    # 5. required plugins
    Step 'Check required Qt plugins'
    foreach ($p in @('platforms\qwindows.dll', 'platforms\qoffscreen.dll', 'imageformats\qsvg.dll', 'iconengines\qsvgicon.dll') + $ExtraPlugins) {
        $dst = Join-Path $OutDir $p
        if (-not (Test-Path $dst)) {
            if (-not (Test-Path (Join-Path $Plugins $p))) { Fail "plugin not found: $p" }
            New-Item -ItemType Directory -Force (Split-Path $dst) | Out-Null
            Copy-Item (Join-Path $Plugins $p) $dst
            Write-Host "    copied plugin: $p"
        }
    }
    Close-Deps

    # 6. runtime folders, licence and readme of the program
    Step ('Copy ' + ($Folders -join ', ') + ', LICENSE, README.md')
    foreach ($f in $Folders) { Copy-Item (Join-Path $Repo $f) (Join-Path $OutDir $f) -Recurse }
    Copy-Item (Join-Path $Repo 'LICENSE') $OutDir
    Copy-Item (Join-Path $Repo 'README.md') $OutDir

    # 7. third-party licences and notices
    Step 'Collect licences of bundled MSYS2 packages'
    $pkgs = @{}
    foreach ($f in Get-ChildItem $OutDir -Recurse -Filter *.dll) {
        $rel = $f.FullName.Substring($OutDir.Length + 1)
        if ($rel -notlike '*\*') { $src = Join-Path $MsysBin $rel } else { $src = Join-Path $Plugins $rel }
        if (-not (Test-Path $src)) { continue }
        $o = & $Pacman -Qo ($src -replace '\\', '/')
        Check "pacman -Qo $src"
        if (($o | Out-String) -notmatch 'is owned by (\S+) (\S+)') { Fail "cannot parse pacman -Qo for $src" }
        $key = $Matches[1]
        if (-not $pkgs.ContainsKey($key)) { $pkgs[$key] = @{ Version = $Matches[2]; Dlls = @() } }
        $pkgs[$key].Dlls += $rel
    }
    $lines = @()
    foreach ($key in ($pkgs.Keys | Sort-Object)) {
        $info = & $Pacman -Qi $key
        Check "pacman -Qi $key"
        $lic = 'UNKNOWN'
        foreach ($l in $info) { if ($l -match '^Licenses\s*:\s*(.+)$') { $lic = $Matches[1].Trim() } }
        $short = $key -replace '^mingw-w64-ucrt-x86_64-', ''
        $ld = Join-Path $MsysRoot "share\licenses\$short"
        if (Test-Path $ld) {
            Copy-Item $ld (Join-Path $OutDir "licenses\$short") -Recurse
            $note = ''
        } else {
            $note = ' [no licence folder in the MSYS2 package]'
            Write-Host "    no licence folder for $key"
        }
        $lines += ("{0} {1} | Licenses: {2} | DLLs: {3}{4}" -f $key, $pkgs[$key].Version, $lic, ($pkgs[$key].Dlls -join ', '), $note)
    }
    $head = @(
        "${ProgName}: third-party notices", '',
        'This folder bundles these MSYS2 (UCRT64) packages. Licence texts are in the licences folder.', '')
    $tail = @('',
        'Qt 6 is used under the LGPL-3.0 and linked dynamically. The Qt DLLs in this folder can be replaced by your own build of the same Qt version. The Qt source code is available from https://download.qt.io/ and through the MSYS2 package sources.',
        '',
        "$ProgName itself is MIT licensed (see LICENSE). Its source code is at $RepoUrl.")
    Set-Content -Path (Join-Path $OutDir 'THIRD-PARTY-NOTICES.txt') -Value ($head + $lines + $tail) -Encoding UTF8
    Write-Host "    $($pkgs.Count) packages"

    # 8. prove the package runs without MSYS2
    Step 'Self-containment checks (PATH = System32 and Windows only)'
    $r = Run-Packaged '--version' $null
    Expect-Ok '--version' $r
    if ($r.Out -notmatch ('^' + [regex]::Escape($ProgName) + ' (\d\S*)')) { Fail "unexpected --version output: $($r.Out)" }
    $version = $Matches[1]
    Write-Host "    version text: $($r.Out)"
    Expect-Ok '--selftest' (Run-Packaged '--selftest' 'offscreen')
    $png = Join-Path (Split-Path $OutDir) "$Target-package-check.png"
    if (Test-Path $png) { Remove-Item $png }
    Expect-Ok '--screenshot' (Run-Packaged "--screenshot `"$png`"" $null)
    if (-not (Test-Path $png) -or (Get-Item $png).Length -le 20480) { Fail "screenshot missing or under 20 kB: $png" }
    Write-Host "    screenshot: $png ($((Get-Item $png).Length) bytes)"

    # 9. summary
    Step 'Summary'
    $all = Get-ChildItem $OutDir -Recurse -File
    Write-Host ("    files: {0}, total: {1:N1} MB" -f $all.Count, (($all | Measure-Object Length -Sum).Sum / 1MB))
    $all | Sort-Object Length -Descending | Select-Object -First 5 | ForEach-Object {
        Write-Host ("    {0,8:N2} MB  {1}" -f ($_.Length / 1MB), $_.FullName.Substring($OutDir.Length + 1)) }

    # 10. zip
    if ($Zip) {
        $zipPath = "$OutDir-$version-win64.zip"
        Step "Write $zipPath"
        if (Test-Path $zipPath) { Remove-Item $zipPath }
        Compress-Archive -Path $OutDir -DestinationPath $zipPath
        Write-Host ("    zip size: {0:N1} MB ({1} bytes)" -f ((Get-Item $zipPath).Length / 1MB), (Get-Item $zipPath).Length)
    }

    # 11. Start Menu shortcut
    if ($Shortcut) {
        $lnk = Join-Path $env:APPDATA "Microsoft\Windows\Start Menu\Programs\$ProgName.lnk"
        Step "Create shortcut $lnk"
        $exe = Join-Path $OutDir "$Target.exe"
        $s = (New-Object -ComObject WScript.Shell).CreateShortcut($lnk)
        $s.TargetPath = $exe; $s.WorkingDirectory = $OutDir; $s.IconLocation = "$exe,0"; $s.Save()
        Write-Host "    $lnk"
    }
    Write-Host 'DONE'
} catch {
    Fail $_.Exception.Message
}
