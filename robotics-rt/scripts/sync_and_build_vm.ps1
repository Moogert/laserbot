# Syncs robotics-rt/ and scanner-bench/ into the Ubuntu-24.04-ROS2 VM and builds both CTest & ROS 2 Jazzy colcon packages
$ErrorActionPreference = 'Stop'
$vmxFile = 'C:\Users\js\Documents\Virtual Machines\Ubuntu-24.04-ROS2\vm\Ubuntu-24.04-ROS2\Ubuntu-24.04-ROS2.vmx'
$vmrun   = 'C:\Program Files (x86)\VMware\VMware Workstation\vmrun.exe'
$sshExe  = 'C:\Program Files\Git\usr\bin\ssh.exe'
$scpExe  = 'C:\Program Files\Git\usr\bin\scp.exe'
$keyPath = 'C:\Users\js\.ssh\bigboi_vm_ed25519'
$repoDir = 'C:\Users\js\.gemini\antigravity\scratch\big-boi-laser'

$running = & $vmrun list
if ($running -notmatch 'Ubuntu-24\.04-ROS2') {
    Write-Host "Starting Ubuntu-24.04-ROS2 VM..."
    & $vmrun -T ws start $vmxFile gui
}

Write-Host "Waiting for VM Guest IP..."
$vmIp = $null
for ($i = 0; $i -lt 40; $i++) {
    $ipOut = & $vmrun -T ws getGuestIPAddress $vmxFile 2>&1
    if ($LASTEXITCODE -eq 0 -and $ipOut -match '^\d+\.\d+\.\d+\.\d+$') {
        $vmIp = $ipOut.Trim()
        break
    }
    Start-Sleep -Seconds 3
}
if (-not $vmIp) { throw "Could not acquire VM IP address." }
Write-Host "Connected to Ubuntu 24.04 VM at $vmIp"

& $sshExe -i $keyPath -o StrictHostKeyChecking=no "ubuntu@$vmIp" "mkdir -p ~/big-boi-laser ~/ros2_ws/src"
& $scpExe -i $keyPath -o StrictHostKeyChecking=no -r "$repoDir\robotics-rt" "$repoDir\scanner-bench" "ubuntu@${vmIp}:~/big-boi-laser/"

$remoteCmd = @'
set -e
echo "=== Building C++20 / OpenMP Robotics Suite on Ubuntu 24.04 (GCC 13) ==="
cd ~/big-boi-laser/robotics-rt
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure

if [ -f /opt/ros/jazzy/setup.bash ]; then
  echo "=== Building ROS 2 Jazzy Visualization & UR12e Trajectory Package ==="
  source /opt/ros/jazzy/setup.bash
  ln -sfn ~/big-boi-laser/robotics-rt/ros2_bigboi_viz ~/ros2_ws/src/bigboi_ros2_viz
  cd ~/ros2_ws
  colcon build --symlink-install
  echo "ROS 2 build complete! Run: source ~/ros2_ws/install/setup.bash && ros2 run bigboi_ros2_viz bigboi_viz_node"
else
  echo "ROS 2 Jazzy background installer is still running — monitor via: tail -f /var/log/bigboi-ros2-install.log"
fi
'@
& $sshExe -i $keyPath -o StrictHostKeyChecking=no "ubuntu@$vmIp" ($remoteCmd -replace "`r`n", "`n")
