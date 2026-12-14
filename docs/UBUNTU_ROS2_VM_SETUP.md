# Ubuntu 24.04 LTS + ROS 2 Jazzy VMware Setup & Open-Source Stack

## 1. Pre-Built VMware Workstation Environment

A dedicated **Ubuntu 24.04 LTS (Noble) + ROS 2 Jazzy Jalisco** VMware Workstation 17 Pro image is pre-configured on this workstation at:

* **VMX Path:** `C:\Users\js\Documents\Virtual Machines\Ubuntu-24.04-ROS2\vm\Ubuntu-24.04-ROS2\Ubuntu-24.04-ROS2.vmx`
* **Resources:** `12 vCPUs`, `32 GB RAM`, `80 GB` thin-provisioned SSD, `USB 3.1 xHCI` (`usb_xhci`, ready for MIRACO USB passthrough), `vmxnet3` networking.
* **Credentials & SSH:** User `ubuntu` (console password `bigboi`, passwordless `sudo`), SSH key `C:\Users\js\.ssh\bigboi_vm_ed25519`.
* **Pre-Baked Cloud-Init (`cidata-seed.iso`):**
  * Installs `/etc/udev/rules.d/99-revopoint-miraco.rules` (`2207:0005` & `2207:0006` non-root USB/V4L2 permissions).
  * Installs `/usr/local/bin/install-bigboi-ros2-jazzy.sh` with `ros-jazzy-desktop`, `ros-jazzy-ur`, `ros-jazzy-ur-description`, `ros-jazzy-moveit`, `ros-jazzy-pcl-conversions`, `ros-jazzy-foxglove-bridge`, `libeigen3-dev`, `libpcl-dev`, `libopencv-dev`, `libomp-dev`, and `v4l-utils`.

### Enabling Intel `VT-x` on the HP Z820 Host (One-Time BIOS Step)
1. Power on or reboot the HP Z820 and press **`F10`** at the HP splash screen to enter BIOS Setup.
2. Navigate to **`Security` → `System Security`**.
3. Enable **`Virtualization Technology (VTx)`** (and `VTd` if desired).
4. Press **`F10`** to accept, then **`File` → `Save Changes and Exit`** (HP Z820 chipsets require a cold power latch on `VT-x` toggle, which the BIOS performs automatically).

---

## 2. Booting, Syncing & Building Inside the VM

Once `VT-x` is enabled, start the VM headless or in the VMware GUI:

```powershell
& 'C:\Program Files (x86)\VMware\VMware Workstation\vmrun.exe' -T ws start `
  'C:\Users\js\Documents\Virtual Machines\Ubuntu-24.04-ROS2\vm\Ubuntu-24.04-ROS2\Ubuntu-24.04-ROS2.vmx' nogui
```

Run the provisioning installer inside the VM (first boot only):

```bash
sudo /usr/local/bin/install-bigboi-ros2-jazzy.sh
```

Then sync and build `laserbot` from Windows PowerShell in one command:

```powershell
.\robotics-rt\scripts\sync_and_build_vm.ps1 -VmIp <VM_IP_ADDRESS>
```

---

## 3. Open-Source Robotics Libraries Integration Roadmap

To maximize reliability and avoid reinventing wheels while keeping DDS serialization off the critical path:

1. **Vendor-Agnostic Workcell (`robotics-rt/urdf/bigboi_workcell.urdf.xacro`):**
   * Uses official `ur_description` macros (`ur5e`, `ur10e`/`ur12e`, `ur20`) or drop-in `kuka`/`fanuc`/`abb` URDF macros with the MIRACO bracket, RelFar `FWH20` head (`0.800 m` standoff), and `180 mm` rear QBH fiber collision cylinder:
     ```bash
     xacro robotics-rt/urdf/bigboi_workcell.urdf.xacro ur_type:=ur10e focus_standoff:=0.800 > /tmp/bigboi.urdf
     ```
2. **In-Process C++ Planning Libraries:**
   * **`PCL` + `Eigen3` + [`ros-industrial/noether`](https://github.com/ros-industrial/noether):** Link `pcl::VoxelGrid`, `pcl::NormalEstimationOMP`, and SwRI `noether` mesh/point-cloud raster planners directly inside the C++ planning binary.
   * **`MoveIt 2` C++ API / `Pinocchio` + `HPP-FCL`:** Exact convex-hull CAD collision checking against the scanned non-target obstacle cloud.
   * **`OpenCV` (`cv::aruco::CharucoDetector` + `cv::calibrateHandEye`):** Cross-check Tsai-Lenz and Daniilidis solvers against 3D sphere/boss Kabsch RMS residuals (`< 0.25 mm`).
3. **Deterministic 500 Hz Execution Driver:**
   * **[SDU `ur_rtde`](https://gitlab.com/sdurobotics/ur_rtde):** Stream pre-verified `servoJ` / blended `moveL` passes at `500 Hz` from a `SCHED_FIFO` C++ thread while toggling digital output `CN6.Pin2` synchronously.
