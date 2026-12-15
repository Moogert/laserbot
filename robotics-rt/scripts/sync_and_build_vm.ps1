<#
.SYNOPSIS
  Boots Ubuntu-24.04-ROS2 VM, syncs LaserBot C++20 + ROS 2 sources, runs the 42-assertion CTest suite on GCC 13,
  builds bigboi_ros2_viz with colcon, and prepares URScript programs for Dockerized URSim validation.
#>
$ErrorActionPreference = 'Stop'
$vmxFile = 'C:\Users\js\Documents\Virtual Machines\Ubuntu-24.04-ROS2\vm\Ubuntu-24.04-ROS2\Ubuntu-24.04-ROS2.vmx'
$vmLog   = 'C:\Users\js\Documents\Virtual Machines\Ubuntu-24.04-ROS2\vm\Ubuntu-24.04-ROS2\vmware.log'
$vmrun   = 'C:\Program Files (x86)\VMware\VMware Workstation\vmrun.exe'
$sshExe  = 'C:\Program Files\Git\usr\bin\ssh.exe'
$scpExe  = 'C:\Program Files\Git\usr\bin\scp.exe'
$keyPath = 'C:\Users\js\.ssh\bigboi_vm_ed25519'
$repoDir = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path

$running = & $vmrun -T ws list
if ($running -notmatch 'Ubuntu-24\.04-ROS2') {
    Write-Host "[1/4] Starting Ubuntu-24.04-ROS2 VM..." -ForegroundColor Cyan
    $startOut = & $vmrun -T ws start $vmxFile nogui 2>&1
    if ($LASTEXITCODE -ne 0) {
        if ((Test-Path $vmLog) -and ((Get-Content $vmLog -Raw) -match 'VTDisabled|MSR\s+0x3a\s*=\s*0x1')) {
            throw @"
Intel VT-x is still locked OFF by HP Z820 BIOS (MSR 0x3a = 0x1).
HP Z820 (J63 BIOS) Double-F10 Rule:
  1. Reboot -> press F10 -> Security -> System Security.
  2. Set 'Virtualization Technology (VTx)' = Enable (and keep 'Trusted Execution' = Disable).
  3. IMPORTANT: Press F10 INSIDE 'System Security' to accept (do NOT press Esc!).
  4. Go to File -> Save Changes and Exit -> F10, and let the Z820 perform a full cold power-off latch.
"@
        }
        throw "vmrun start failed: $startOut"
    }
}

Write-Host "[2/4] Waiting for Ubuntu 24.04 Guest IP..." -ForegroundColor Cyan
$vmIp = $null
for ($i = 0; $i -lt 45; $i++) {
    $ipOut = & $vmrun -T ws getGuestIPAddress $vmxFile 2>&1
    if ($LASTEXITCODE -eq 0 -and $ipOut -match '^\d+\.\d+\.\d+\.\d+$') {
        $vmIp = $ipOut.Trim()
        break
    }
    Start-Sleep -Seconds 3
}
if (-not $vmIp) { throw "Could not acquire VM IP address within 135s." }
Write-Host "Connected to Ubuntu 24.04 VM at $vmIp" -ForegroundColor Green

Write-Host "[3/4] Syncing robotics-rt/ and scanner-bench/ to ubuntu@$vmIp..." -ForegroundColor Cyan
& $sshExe -i $keyPath -o StrictHostKeyChecking=no "ubuntu@$vmIp" "mkdir -p ~/laserbot ~/ros2_ws/src"
& $scpExe -i $keyPath -o StrictHostKeyChecking=no -r "$repoDir\robotics-rt" "$repoDir\scanner-bench" "ubuntu@${vmIp}:~/laserbot/"

Write-Host "[4/4] Building C++20 / OpenMP 42-Test Suite & ROS 2 Jazzy Package..." -ForegroundColor Cyan
$remoteCmd = @'
set -e
cd ~/laserbot/robotics-rt
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure

if [ ! -f /opt/ros/jazzy/setup.bash ] && [ -x /usr/local/bin/install-bigboi-ros2-jazzy.sh ]; then
  echo "Running first-boot ROS 2 Jazzy provisioning..."
  sudo /usr/local/bin/install-bigboi-ros2-jazzy.sh
fi

if [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
  ln -sfn ~/laserbot/robotics-rt/ros2_bigboi_viz ~/ros2_ws/src/bigboi_ros2_viz
  cd ~/ros2_ws
  colcon build --symlink-install
  echo "=== Ubuntu 24.04 C++20 (42/42) + ROS 2 Jazzy Build Verified! ==="
fi
'@
& $sshExe -i $keyPath -o StrictHostKeyChecking=no "ubuntu@$vmIp" ($remoteCmd -replace "`r`n", "`n")
