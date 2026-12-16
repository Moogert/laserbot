<#
.SYNOPSIS
  One-command Windows MSVC C++20 build, synthetic benchmark generation, 47-assertion test run,
  and optional live 3D Production HMI startup for LaserBot (Big-Boi-Laser).

.EXAMPLE
  .\robotics-rt\scripts\build_and_run_windows.ps1 -StartServer
#>
param(
    [switch]$StartServer,
    [int]$Port = 48220
)

$ErrorActionPreference = 'Stop'
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$rtDir    = Join-Path $repoRoot 'robotics-rt'
$sbDir    = Join-Path $repoRoot 'scanner-bench'

# Locate Visual Studio vcvars64.bat (2022 or 2019)
$vcvarsCandidates = @(
    'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat',
    'C:\Program Files\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat',
    'C:\Program Files (x86)\Microsoft Visual Studio\2019\BuildTools\VC\Auxiliary\Build\vcvars64.bat',
    'C:\Program Files (x86)\Microsoft Visual Studio\2019\Community\VC\Auxiliary\Build\vcvars64.bat'
)
$vcvars = $vcvarsCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $vcvars) {
    throw "Could not find Visual Studio vcvars64.bat (install MSVC v142/v143 C++ Build Tools)."
}

Write-Host "[1/4] Compiling C++20 binaries (/O2 /openmp /arch:AVX)..." -ForegroundColor Cyan
cmd /c "`"$vcvars`" >nul && cl.exe /nologo /O2 /EHsc /std:c++20 /arch:AVX `"$sbDir\miraco_uvc_capture.cpp`" /Fe:`"$sbDir\miraco_uvc_capture.exe`" /Fo:`"$sbDir\miraco_uvc_capture.obj`" && cl.exe /nologo /O2 /EHsc /openmp /std:c++20 /arch:AVX `"$rtDir\tools\gen_test_clouds.cpp`" /Fe:`"$rtDir\tools\gen_test_clouds.exe`" /Fo:`"$rtDir\tools\gen_test_clouds.obj`" && cl.exe /nologo /O2 /EHsc /openmp /std:c++20 /arch:AVX `"$rtDir\tests\synthetic_pipeline_tests.cpp`" /Fe:`"$rtDir\tests\synthetic_pipeline_tests.exe`" /Fo:`"$rtDir\tests\synthetic_pipeline_tests.obj`" && cl.exe /nologo /O2 /EHsc /openmp /std:c++20 /arch:AVX `"$rtDir\src\remote\operator_server.cpp`" /Fe:`"$rtDir\operator_server.exe`" /Fo:`"$rtDir\operator_server.obj`""
if ($LASTEXITCODE -ne 0) { throw "MSVC compilation failed (exit=$LASTEXITCODE)" }

$testData = Join-Path $rtDir 'test_data'
if (-not (Test-Path (Join-Path $testData '08_multisided_housing\08_multisided_housing_scanner.ply'))) {
    Write-Host "[2/4] Generating synthetic 3D benchmark datasets in $testData..." -ForegroundColor Cyan
    & "$rtDir\tools\gen_test_clouds.exe" --out-dir $testData
    if ($LASTEXITCODE -ne 0) { throw "Synthetic generator failed" }
} else {
    Write-Host "[2/4] Synthetic test_data already present." -ForegroundColor DarkGray
}

Write-Host "[3/4] Running 47-assertion modular & A/B combo verification suite..." -ForegroundColor Cyan
$livePly = Join-Path $sbDir 'live_uvc_capture_ur12_meters.ply'
if (Test-Path $livePly) {
    & "$rtDir\tests\synthetic_pipeline_tests.exe" --test-data $testData --live-ply $livePly
} else {
    & "$rtDir\tests\synthetic_pipeline_tests.exe" --test-data $testData
}
if ($LASTEXITCODE -ne 0) { throw "Verification suite failed" }

if ($StartServer) {
    Write-Host "[4/4] Starting Production 3D HMI Server on 127.0.0.1:$Port..." -ForegroundColor Green
    & "$rtDir\operator_server.exe" --port $Port --repo-root $repoRoot
} else {
    Write-Host "[4/4] Build & verification complete. Pass -StartServer to launch the 3D HMI." -ForegroundColor Green
}
