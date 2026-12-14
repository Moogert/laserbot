# Revopoint MIRACO Headless UVC Protocol & Multi-Domain Vision Guide

![MIRACO Live Calibrated RGB-D Registration](images/miraco_live_rgbd_registered.png)

## 1. Pure OS UVC Headless Capture (`Zero Proprietary SDK`)

When placed in **PC Mode**, the **Revopoint MIRACO** enumerates as a standard USB 3.0 Composite UVC device (`USB\VID_2207&PID_0005`, bound automatically to `usbvideo.sys` on Windows and `uvcvideo` / V4L2 on Linux). No vendor driver or license file is required.

### UVC Stream Layout (`scanner-bench/miraco_uvc_capture.cpp`)

| UVC Interface | Device Name | Active Mode | Frame Size | Binary Payload Layout |
| :--- | :--- | :--- | :--- | :--- |
| **`MI_00`** | `DepthCam` | MediaType `[6]`: `800×1200 @ 30 fps Y16` | `1,920,000 B` | **Bytes `0 .. 959,999`:** Hardware-rectified `800×600 uint16` metric depth (`Z16`, **`0.1 mm / unit`**)<br>**Bytes `960,000 .. 1,439,999`:** Synchronized `800×600 uint8` **Left-IR (`850 nm`)**<br>**Bytes `1,440,000 .. 1,919,999`:** Synchronized `800×600 uint8` **Right-IR (`850 nm`)** |
| **`MI_02`** | `RGBCam` | MediaType `[0]`: `2000×1500 @ 30 fps NV12` | `4,500,000 B` | `2000×1500` Y-luma plane (`3,000,000 B`) + interleaved `UV` chroma plane (`1,500,000 B`) |

### Factory Calibration & Coordinate Conventions (`miraco_A23B12265D6I01M27_factory_calib.json`)
* **Near-Pair Stereo Depth Intrinsics (`800×600`, active in UVC Mode 6):**
  * $f_x = f_y = 1147.035\text{ px}$, $c_x = 185.689\text{ px}$, $c_y = 342.142\text{ px}$, scale $= 0.1\text{ mm/unit}$.
* **RGB Intrinsics (`2000×1500`):**
  * $f_x = 1538.550\text{ px}$, $f_y = 1542.355\text{ px}$, $c_x = 1004.045\text{ px}$, $c_y = 744.970\text{ px}$.
* **Depth-to-RGB Extrinsic Convention:**
  $$\mathbf{P}_{\text{rgb}} = \mathbf{R}\left(\mathbf{P}_{\text{depth}} + \mathbf{T}\right)$$
* **Cold-Wake Projector Note:** After >30 s of UVC idle, MIRACO's internal `850 nm` structured-light projector takes ~`10–20` frames (`~0.4–0.7 s`) to lock stereo exposure. `miraco_uvc_capture.cpp` dynamically polls up to `36` frames until valid `Z16` lock exceeds `2.5%` of FOV and packs synchronized `850 nm` Left-IR intensity into the `.ply` `alpha` byte (`28-byte` `RGBA` binary stride).

---

## 2. Multi-Contaminant Detection, Buffer & Moddable Boundary (`segmentation_and_planner.hpp`)

1. **Clean-Substrate Baseline Estimation:**
   * Samples the 80th-percentile luminance ($L_{\text{ref}}$) of non-table part points so contaminant thresholds self-adapt to dull cast iron vs. bright ground steel.
2. **Three-Class Scoring (`0..100%`, Default Threshold `45%`):**
   * **Rust (`CONTAM_RUST`):** Ferric redness excess $R - \frac{1}{2}(G+B)$ + moderate `850 nm` oxide absorption (`IR ∈ [65, 125]`).
   * **Grease / Heavy Oil (`CONTAM_GREASE`):** Low diffuse luminance ($L < 64$) + warm hydrocarbon tint + strong `850 nm` NIR absorption (`IR ∈ [15, 65]`). Triggers high-frequency (`3500 Hz`), low-duty (`22%`) **`8: Spiral-Star`** vaporization when dominant.
   * **Dirt / Grime (`CONTAM_GRIME`):** Matte surface darkening ($\Delta L = L_{\text{ref}} - L \ge 36$) without pure ferric orange chroma.
3. **Coplanar Hole- & Wall-Safe Buffer (`bufferMm`, Default `+8 mm`):**
   * Positive buffer values dilate the cleaning mask across `5 mm` spatial surface cells **only** where solid metal support exists (`totalCount > 0`) **and** surface normals remain coplanar ($\mathbf{n}_i \cdot \mathbf{n}_{\text{seed}} \ge 0.85$). Through-holes, bearing bores, part edges, and perpendicular pocket walls are never crossed.
4. **3D Moddable Boundary Fence:**
   * Auto-fits around active contaminants (`+12 mm` margin) on load and supports interactive **`Shift + Left-Drag`** 3D raycast cropping in the HMI viewport or explicit `X1/X2/Y1/Y2` bounds.

---

## 3. Daylight, High-Interference & Low-Light Vision Playbook

| Regime | Telemetry Trigger | Built-In C++ Mode | Hardware / Foundation-Model Upgrade Path |
| :--- | :--- | :--- | :--- |
| **Indoor Shop (`150–1,500 lux`)** | `ir_sat <= 12%`, `luma >= 35` | `ACTIVE_IR_RGBD` | Standard operation |
| **Partial Bay Daylight (`15k–60k lux`)** | `ir_sat > 12%` (solar NIR speckle dropouts) | `MIXED_SPARSE_Z_RGB` (local tangent completion from surviving `Z16` anchors; preserves `≥25 mm` holes) | **[PromptDA](https://promptda.github.io/)** (CVPR 2025) conditioned on surviving metric `Z16` + `2000×1500` RGB |
| **Direct Outdoor Sun (`100k lux`)** | IR fully saturated | `RGB_METRIC_PRIOR` | **2-Pose Eye-in-Hand RGB Wrist Sweep** (`Δy = 100 mm` using known robot FK $\Delta T_{\text{base}}^{\text{rgb}}$) + **[NVIDIA FoundationStereo](https://nvlabs.github.io/FoundationStereo/)**, **[MapAnything](https://map-anything.github.io/)**, or **[VGGT](https://vgg-t.github.io/)** |
| **Dark Bay / Shadow (`< 10 lux`)** | `rgb_luma < 35` (`Z16` + `850 nm` IR unaffected!) | `LOW_LIGHT_ACTIVE_IR` (uses `850 nm` NIR oxide/grease absorption + gain-normalized chroma) | Add a **`$35` cross-polarized 24V high-CRI coaxial LED ring** around MIRACO (eliminates both `0-lux` darkness and shiny steel specular glare!) |
| **`2000W` Laser Plume** | `CN8.Pin3 == 0V` (`Processing`) | Hardware-interlocked scan block | Gate UVC capture off `CN8.Pin3` + `150 ms` air-knife purge + **1064–1080 nm OD6 notch protective window** |
