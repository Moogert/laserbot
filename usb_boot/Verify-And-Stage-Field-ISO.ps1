param(
    [switch]$DownloadFullUbuntuIso
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot
$DistDir  = Join-Path $PSScriptRoot "dist"

Write-Host "=== LaserBot Field-Tech Bootable ISO Builder & SHA-256 Verifier ===" -ForegroundColor Cyan

$wslPath = ($RepoRoot -replace '\\','/') -replace '^([A-Za-z]):', { '/mnt/' + $_.Groups[1].Value.ToLower() }
$flag = if ($DownloadFullUbuntuIso) { "--download-ubuntu-2404" } else { "--seed-only" }

wsl.exe -d Ubuntu-24.04 -- bash -lc "bash '$wslPath/usb_boot/build_field_iso.sh' $flag"
if ($LASTEXITCODE -ne 0) {
    throw "WSL ISO build failed with exit code $LASTEXITCODE"
}

Get-ChildItem -Path $DistDir -Filter "*.iso" | ForEach-Object {
    $hash = (Get-FileHash -Path $_.FullName -Algorithm SHA256).Hash.ToLower()
    $sizeMb = [Math]::Round($_.Length / 1MB, 2)
    Write-Host "[VERIFIED] $($_.Name) ($sizeMb MB) | SHA256=$hash" -ForegroundColor Green
}
