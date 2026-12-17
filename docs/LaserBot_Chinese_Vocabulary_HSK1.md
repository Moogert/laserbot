# LaserBot Technical Chinese Vocabulary & Phrasebook (HSK 1 Friendly)

> **How to use this guide at HSK 1:**
> You don't need to memorize complex characters all at once. Every entry below gives:
> 1. **简体中文 (Simplified Chinese)** — for reading WeChat messages, UI labels, or slides.
> 2. **Pinyin (with tones)** — for speaking and listening in meetings.
> 3. **HSK-1 Breakdown** — how the compound word is built from simple roots (e.g., `光 guāng = light`, `点 diǎn = dot/point`, `线 xiàn = line`).
> 4. **Plug-and-Play Phrases** — simple HSK-1 sentence frames (`我 wǒ`, `我们 wǒmen`, `看 kàn`, `开 kāi`, `关 guān`, `好 hǎo`, `行不行 xíng bù xíng`) where you just drop in the jargon word.

---

## 1. HSK 1 Bridge: Words You Already Know → Engineering Meanings

| HSK 1 Word | Pinyin | Everyday Meaning | How It's Used in LaserBot |
| :--- | :--- | :--- | :--- |
| **点** | `diǎn` | o'clock / a little | Point / vertex / spot (`点云` = point cloud) |
| **线** | `xiàn` | line / thread | Wire / cable / beam line (`光纤` = optical fiber) |
| **面** | `miàn` | face / side | Surface / plane (`表面` = surface) |
| **光** | `guāng` | light | Laser / optical (`激光` = laser, `红光` = red guide) |
| **开 / 关** | `kāi / guān` | open / close | Turn ON / OFF, open/close shutter |
| **高 / 低** | `gāo / dī` | tall / low | High / low power, height `Z` |
| **大 / 小** | `dà / xiǎo` | big / small | Large object, threshold size |
| **快 / 慢** | `kuài / màn` | fast / slow | Feedrate / scan speed |
| **上 / 下 / 左 / 右 / 前 / 后** | `shàng / xià / zuǒ / yòu / qián / hòu` | directions | `+Z / -Z / +Y / -Y / +X / -X` workcell axes |
| **看 / 查 / 测** | `kàn / chá / cè` | look / check / measure | Inspect, verify, measure |
| **问题** | `wèntí` | question / problem | Bug, fault, interlock error |
| **可以 / 不行** | `kěyǐ / bù xíng` | can / no-go | Approved (`READY`) / Blocked (`FAULT`) |

---

## 2. Core System & Hardware (核心系统与硬件)

### A. Robot Arm & Cell (机械臂与工作站)

| English | 简体中文 | Pinyin | HSK-1 Breakdown / Memory Hook |
| :--- | :--- | :--- | :--- |
| **Robot arm** | 机械臂 | `jīxièbì` | machine (`机械`) + arm (`臂`) |
| **Base** (pedestal) | 底座 | `dǐzuò` | bottom (`底`) + seat (`座`) |
| **Joint** (`J1..J6`) | 关节 | `guānjié` | joint / node |
| **Wrist** | 手腕 | `shǒuwàn` | hand (`手`) + wrist (`腕`) |
| **Flange** (`Tool0`) | 法兰盘 | `fǎlánpán` | flange (`法兰` phonetic) + disc (`盘`) |
| **End-of-Arm Tooling (EoAT)** | 末端执行器 | `mòduān zhíxíngqì` | end-tip (`末端`) + executor (`执行器`) |
| **Bracket / Mount** | 支架 | `zhījià` | support (`支`) + frame (`架`) |
| **Worktable** | 工作台 | `gōngzuòtái` | work (`工作`) + table (`台`) |
| **Mobile tracked base** ("tank") | 履带移动底盘 | `lǚdài yídòng dǐpán` | tracks (`履带`) + mobile (`移动`) + chassis (`底盘`) |
| **Cable / Dresspack** | 线束 / 拖链 | `xiànshù / tuōliàn` | wire-bundle (`线束`) / drag-chain (`拖链`) |
| **Torque** (bolt spec) | 扭矩 | `niǔjǔ` | twist (`扭`) + moment (`矩`) |

### B. 2000W Laser & Optics (激光器与光学)

| English | 简体中文 | Pinyin | HSK-1 Breakdown / Memory Hook |
| :--- | :--- | :--- | :--- |
| **Laser** | 激光 | `jīguāng` | excited (`激`) + light (`光`) |
| **Laser cleaning head** | 激光清洗头 | `jīguāng qīngxǐ tóu` | laser + clean-wash (`清洗`) + head (`头`) |
| **Galvo scanner** | 振镜 | `zhènjìng` | vibrating (`振`) + mirror (`镜`) |
| **Focal length / Standoff** (`F800mm`) | 焦距 / 工作距离 | `jiāojù / gōngzuò jùlí` | focal-distance (`焦距`) / working-distance |
| **Optical fiber** (`QBH`) | 光纤 | `guāngxiān` | light (`光`) + fiber (`纤`) |
| **Bend radius** | 弯曲半径 | `wānqū bànjìng` | bend (`弯曲`) + radius (`半径`) |
| **Red guide pointer** (`650 nm`) | 红光指示 | `hóngguāng zhǐshì` | red-light (`红光`) + pointer (`指示`) |
| **Power / Duty cycle** (`%`) | 功率 / 占空比 | `gōnglǜ / zhànkōngbǐ` | power-rate / occupied-space-ratio |
| **Frequency** (`Hz`) | 频率 | `pínlǜ` | frequency-rate |
| **Water chiller** | 水冷机 | `shuǐlěngjī` | water (`水`) + cold (`冷`) + machine (`机`) |
| **Waveform / Scan pattern** (`0..8`) | 扫描波形 / 图案 | `sǎomiáo bōxíng / tú'àn` | scan (`扫描`) + wave-shape (`波形`) |

### C. 3D Scanner & Workstation Hardware (三维扫描仪与主机)

| English | 简体中文 | Pinyin | HSK-1 Breakdown / Memory Hook |
| :--- | :--- | :--- | :--- |
| **3D Scanner** (`MIRACO`) | 三维扫描仪 | `sānwéi sǎomiáoyí` | 3-dimension (`三维`) + scan-meter (`扫描仪`) |
| **Structured light / Active IR** | 结构光 / 主动红外 | `jiégòuguāng / zhǔdòng hóngwài` | structure-light / active red-outer (`红外` = IR) |
| **Blast shield / Shutter** | 防护挡板 / 快门 | `fánghù dǎngbǎn / kuàimén` | protect-board (`防护挡板`) / shutter (`快门`) |
| **Depth camera / RGB camera** | 深度相机 / 彩色相机 | `shēndù xiàngjī / cǎisè xiàngjī` | depth (`深度`) / color (`彩色`) + camera (`相机`) |
| **GPU / VRAM** | 显卡 / 显存 | `xiǎnkǎ / xiǎncún` | display-card (`显卡`) / display-memory (`显存`) |
| **Blower fan** (workstation) | 涡轮散热 | `wōlún sànrè` | turbine (`涡轮`) + dissipate-heat (`散热`) |

---

## 3. 3D Vision, Scanning & Adaptive Planning (三维视觉与自适应扫描)

| English | 简体中文 | Pinyin | HSK-1 Breakdown / Context |
| :--- | :--- | :--- | :--- |
| **Point cloud** | 点云 | `diǎnyún` | dot (`点`) + cloud (`云`) — literal translation! |
| **Surfel** (surface element) | 面元 | `miànyuán` | surface (`面`) + unit (`元`) |
| **Surface normal** | 法向量 | `fǎxiàngliàng` | perpendicular (`法`) + vector (`向量`) |
| **Voxel** | 体素 | `tǐsù` | volume (`体`) + element (`素`) |
| **Field of View (FOV)** | 视场角 | `shìchǎngjiǎo` | view (`视`) + field (`场`) + angle (`角`) |
| **Auto-Scan / NBV** | 自动扫描 / 最佳视角规划 | `zìdòng sǎomiáo / zuìjiā shìjiǎo guīhuà` | auto-scan / best-viewpoint planning |
| **Scout pose** (View 0) | 侦察位 / 初始视角 | `zhēncháwèi / chūshǐ shìjiǎo` | scout-position / initial viewpoint |
| **Frontier** (unseen boundary) | 边界前沿 | `biānjiè qiányán` | boundary (`边界`) + frontier (`前沿`) |
| **Occlusion / Shadow** | 遮挡 / 阴影 | `zhēdǎng / yīnyǐng` | block-cover (`遮挡`) / shadow (`阴影`) |
| **Stitching / Registration** | 拼接 / 配准 | `pīnjiē / pèizhǔn` | piece-together (`拼接`) / align-accurate (`配准`) |
| **Calibration** (`Eye-in-Hand`) | 手眼标定 | `shǒuyǎn biāodìng` | hand (`手`) + eye (`眼`) + calibrate (`标定`) |
| **Calibration board** (`24 rings`) | 标定板 | `biāodìngbǎn` | calibration (`标定`) + board (`板`) |
| **Daylight washout / Glare** | 强光过曝 / 反光 | `qiángguāng guòbào / fǎnguāng` | strong-light overexpose / reflect-light |
| **Low-light / Dark** | 低光照 / 暗环境 | `dī guāngzhào / àn huánjìng` | low (`低`) + light (`光照`) |
| **Rust** | 铁锈 | `tiěxiù` | iron (`铁`) + rust (`锈`) |
| **Grease / Oil** | 油污 / 油脂 | `yóuwū / yóuzhī` | oil (`油`) + dirt (`污`) |
| **Dirt / Grime** | 灰尘 / 污垢 | `huīchén / wūgòu` | dust (`灰尘`) / grime (`污垢`) |
| **Threshold** | 阈值 | `yùzhí` | threshold-value |
| **Buffer / Margin** | 缓冲区 / 余量 | `huǎnchōngqū / yúliàng` | buffer-zone / extra-margin |
| **Bolt hole / Void** | 螺栓孔 / 空洞 | `luóshuān kǒng / kōngdòng` | bolt-hole / empty-hole (`空洞`) |
| **Boundary box (ROI)** | 感兴趣区域 / 边界框 | `gǎnxìngqù qūyù / biānjièkuàng` | ROI / boundary-frame (`框`) |

---

## 4. Kinematics, Path Planning & Safety (运动学、路径规划与安全)

| English | 简体中文 | Pinyin | HSK-1 Breakdown / Context |
| :--- | :--- | :--- | :--- |
| **Forward Kinematics (FK)** | 正运动学 | `zhèng yùndòngxué` | forward (`正`) + motion-study (`运动学`) |
| **Inverse Kinematics (IK)** | 逆运动学 | `nì yùndòngxué` | reverse (`逆`) + motion-study (`运动学`) |
| **Singularity** | 奇异点 | `qíyìdiǎn` | strange (`奇异`) + point (`点`) |
| **Wrist flip** (`180°` jump) | 手腕翻转 | `shǒuwàn fānzhuǎn` | wrist (`手腕`) + flip-turn (`翻转`) |
| **Out of reach / Workspace** | 超出可达范围 | `chāochū kědá fànwéi` | exceed (`超出`) + reachable-range (`可达范围`) |
| **Collision check** | 碰撞检测 | `pèngzhuàng jiǎncè` | bump-hit (`碰撞`) + inspect-test (`检测`) |
| **Clearance** | 安全间隙 | `ānquán jiànxì` | safety (`安全`) + gap (`间隙`) |
| **Toolpath / Trajectory** | 轨迹 / 路径 | `guǐjì / lùjìng` | track-trace (`轨迹`) / road-path (`路径`) |
| **Stepover** (pass spacing) | 行距 / 步距 | `hángjù / bùjù` | row-distance / step-distance |
| **Lead-in / Lead-out** | 引入 / 引出 | `yǐnrù / yǐnchū` | lead-in (`入`) / lead-out (`出`) |
| **Skip-pass** (thin sheet) | 跳行扫描 | `tiàoháng sǎomiáo` | jump-row (`跳行`) + scan |
| **Thermal damage / Burn** | 热损伤 / 烧伤 | `rè sǔnshāng / shāoshāng` | heat (`热`) + damage / burn (`烧`) |
| **Safety interlock** | 安全联锁 | `ānquán liánsuǒ` | safety + linked-lock (`联锁`) |
| **E-Stop** | 急停 | `jítíng` | urgent (`急`) + stop (`停`) |
| **Dry run** (red guide only) | 空跑 / 红光预览 | `kōngpǎo / hóngguāng yùlǎn` | empty-run (`空跑`) / red-light preview |
| **Verify & Touch-up** | 复检与补洗 | `fùjiǎn yǔ bǔxǐ` | re-check (`复检`) + patch-clean (`补洗`) |

---

## 5. Software, AI & Repo Terms (软件、AI 与开发)

| English | 简体中文 | Pinyin | Notes |
| :--- | :--- | :--- | :--- |
| **HMI / User Interface** | 人机界面 | `rénjī jièmiàn` | human-machine (`人机`) + interface (`界面`) |
| **Config file** | 配置文件 | `pèizhì wénjiàn` | config + document/file (`文件`) |
| **Debug log** | 调试日志 | `tiáoshì rìzhì` | debug (`调试`) + daily-log (`日志`) |
| **Synthetic data / Simulation** | 仿真 / 合成数据 | `fǎngzhēn / héchéng shùjù` | simulate (`仿真`) / synthetic data |
| **Unit test / Verification** | 单元测试 / 验证 | `dānyuán cèshì / yànzhèng` | unit-test / verify (`验证`) |
| **VLM / Local AI model** | 视觉语言模型 / 本地大模型 | `shìjué yǔyán móxíng / běndì dàmóxíng` | vision-language model / local LLM |
| **Commit / Push** (Git) | 提交 / 推送 | `tíjiāo / tuīsòng` | submit (`提交`) / push (`推送`) |
| **ISO boot image** | 系统启动镜像 | `xìtǒng qǐdòng jìngxiàng` | system start mirror-image |

---

## 6. Plug-and-Play Phrases for Meetings & the Shop Floor

Use these simple **HSK-1 grammar frames** with the jargon words swapped in:

### Asking & Inspecting
1. **"Can we look at the 3D point cloud?"**
   - 我们看一下**点云**，好吗？
   - `Wǒmen kàn yíxià diǎnyún, hǎo ma?`
2. **"Does this part fit inside the workcell size limit?"**
   - 这个零件有没有**超出可达范围**？
   - `Zhège língjiàn yǒu méiyǒu chāochū kědá fànwéi?`
3. **"Let's run Auto-Scan first to check the frontiers."**
   - 我们先**开自动扫描**，看一下**边界前沿**。
   - `Wǒmen xiān kāi zìdòng sǎomiáo, kàn yíxià biānjiè qiányán.`
4. **"Why is there a shadow / occlusion here?"**
   - 这里为什么有**遮挡**？
   - `Zhèlǐ wèishénme yǒu zhēdǎng?`

### Safety & Testing (Shop Floor)
5. **"Is the scanner blast shield closed?"**
   - 扫描仪的**防护挡板关**好了吗？
   - `Sǎomiáoyí de fánghù dǎngbǎn guān hǎo le ma?`
6. **"Laser OFF — let's do a red-guide dry run first."**
   - **关激光**，我们先做一次**红光预览**（**空跑**）。
   - `Guān jīguāng, wǒmen xiān zuò yícì hóngguāng yùlǎn (kōngpǎo).`
7. **"Don't burn the thin sheet metal — turn on skip-pass."**
   - 别**烧伤**薄板，**开跳行扫描**。
   - `Bié shāoshāng báobǎn, kāi tiàoháng sǎomiáo.`
8. **"Check for wrist flips and cable bend radius."**
   - 检查一下有没有**手腕翻转**，还有**光纤弯曲半径**。
   - `Jiǎnchá yíxià yǒu méiyǒu shǒuwàn fānzhuǎn, háiyǒu guāngxiān wānqū bànjìng.`
9. **"Hit E-Stop if clearance is too small!"**
   - 如果**安全间隙**太小，马上按**急停**！
   - `Rúguǒ ānquán jiànxì tài xiǎo, mǎshàng àn jítíng!`

### Calibration & Targets
10. **"Let's do 8-pose Hand-Eye calibration with the 24-ring board."**
    - 我们用**标定板**做**手眼标定**。
    - `Wǒmen yòng biāodìngbǎn zuò shǒuyǎn biāodìng.`
11. **"Only clean the rust and grease; skip the bolt holes."**
    - 只洗**铁锈**和**油污**，避开**螺栓孔**。
    - `Zhǐ xǐ tiěxiù hé yóuwū, bìkāi luóshuān kǒng.`
12. **"All 56 tests passed — I will push to GitHub."**
    - 56个**测试**都通过了，我**推送**到 GitHub。
    - `Wǔshíliù ge cèshì dōu tōngguò le, wǒ tuīsòng dào GitHub.`

---

## 7. Quick Pronunciation & Tone Survival Tips (HSK 1)
- **`j / q / x`** (`机械` *jīxiè*, `清洗` *qīngxǐ*, `光纤` *guāngxiān*): Keep your tongue flat behind your lower teeth—never curl it back like English *"ch/sh"*.
- **`zh / ch / sh`** (`振镜` *zhènjìng*, `超出` *chāochū*, `深度` *shēndù*): Curl the tip of your tongue slightly back.
- **2-Syllable Compounds:** Most Chinese engineering terms are **2+2 chunks** (`激光` *jīguāng* + `清洗` *qīngxǐ* + `头` *tóu*). Pausing briefly between chunks makes you much easier to understand!

---

## 8. Presentation Flow, Transitions & Q&A Survival Kit (演讲流程与问答句型)

Designed so you can smoothly present slides and handle technical Q&A using **HSK-1 grammar + LaserBot jargon**.

### A. Opening & Framing the Goal
1. **"Hello everyone, today I'll introduce our LaserBot project."**
   - 大家好，今天我介绍一下我们的 **LaserBot** 项目。
   - `Dàjiā hǎo, jīntiān wǒ jièshào yíxià wǒmen de LaserBot xiàngmù.`
2. **"Our system has three goals: first, don't burn the metal; second, clean completely; third, optimize speed."**
   - 我们有三个目标：第一，不**烧伤**金属；第二，**清洗**干净；第三，**速度**快。
   - `Wǒmen yǒu sān ge mùbiāo: dì-yī, bù shāoshāng jīnshǔ; dì-èr, qīngxǐ gānjìng; dì-sān, sùdù kuài.`
3. **"We use a Scan → Plan → Zap pipeline."**
   - 我们用 "**扫描 → 规划 → 清洗**" 的流程。
   - `Wǒmen yòng "sǎomiáo → guīhuà → qīngxǐ" de liúchéng.`

### B. Walking Through Slides & Diagrams
4. **"Let's look at the next slide / this diagram."**
   - 我们看下一页 / 看这张图。
   - `Wǒmen kàn xià yí yè / kàn zhè zhāng tú.`
5. **"On the left is the 3D scanner; on the right is the laser head."**
   - 左边是**三维扫描仪**，右边是**激光清洗头**。
   - `Zuǒbian shì sānwéi sǎomiáoyí, yòubian shì jīguāng qīngxǐ tóu.`
6. **"First step: Scout scan. Second step: find frontiers. Third step: solve IK."**
   - 第一步：**侦察**扫描。第二步：找**边界前沿**。第三步：算**逆运动学**。
   - `Dì-yī bù: zhēnchá sǎomiáo. Dì-èr bù: zhǎo biānjiè qiányán. Dì-sān bù: suàn nì yùndòngxué.`
7. **"Why do we separate perception from 500 Hz motion? Because safety is most important."**
   - 为什么分开**感知**和 **500 Hz 运动**？因为**安全**最重要。
   - `Wèishénme fēnkāi gǎnzhī hé wǔbǎi hèzī yùndòng? Yīnwèi ānquán zuì zhòngyào.`

### C. Handling Q&A (When Colleagues Ask Hard Questions)
8. **"Good question! Let me explain."**
   - 好问题！我解释一下。
   - `Hǎo wèntí! Wǒ jiěshì yíxià.`
9. **"Right now it's a hardware limit (800 mm focal standoff / 2 GB GPU)."**
   - 现在是**硬件限制**（800 毫米**焦距** / 2G **显存**）。
   - `Xiànzài shì yìngjiàn xiànzhì (bābǎi háomǐ jiāojù / liǎng G xiǎncún).`
10. **"Sorry, I didn't catch that — could you say it more slowly?"**
    - 对不起，我没听懂，可以说慢一点吗？
    - `Duìbuqǐ, wǒ méi tīngdǒng, kěyǐ shuō màn yìdiǎn ma?`
11. **"Can you point to that part on the diagram?"**
    - 你可以指一下图上的那个地方吗？
    - `Nǐ kěyǐ zhǐ yíxià tú shàng de nàge dìfang ma?`
12. **"Our next step is upgrading the GPUs and testing on real rusty parts."**
    - 我们下一步是升级**显卡**，在真零件上测试。
    - `Wǒmen xià yí bù shì shēngjí xiǎnkǎ, zài zhēn língjiàn shàng cèshì.`

---

## 9. Numbers, Units & Specs Aloud (数字、单位与规格读法)

| Written Spec | Spoken Chinese | Pinyin | Meaning |
| :--- | :--- | :--- | :--- |
| **`mm`** (millimeter) | 毫米 | `háomǐ` | `800 mm` = 八百毫米 (`bābǎi háomǐ`) |
| **`m`** (meter) | 米 | `mǐ` | `0.800 m` = 零点八米 (`líng diǎn bā mǐ`) |
| **`nm`** (nanometer) | 纳米 | `nàmǐ` | `850 nm` = 八百五十纳米 (`bābǎi wǔshí nàmǐ`) |
| **`°`** (degree) | 度 | `dù` | `180°` = 一百八十度 (`yìbǎi bāshí dù`) |
| **`°C`** (Celsius) | 摄氏度 | `shèshìdù` | `135°C` = 一百三十五度 (`yìbǎi sānshíwǔ dù`) |
| **`W`** (watt) | 瓦 | `wǎ` | `2000W` = 两千瓦 (`liǎng qiān wǎ`) |
| **`Hz / kHz`** | 赫兹 / 千赫兹 | `hèzī / qiānhèzī` | `500 Hz` = 五百赫兹 (`wǔbǎi hèzī`) |
| **`ms`** (millisecond) | 毫秒 | `háomiǎo` | `15 ms` = 十五毫秒 (`shíwǔ háomiǎo`) |
| **`N·m`** (torque) | 牛米 | `niúmǐ` | `8 N·m` = 八牛米 (`bā niúmǐ`) |
| **`%`** (percent) | 百分之…… | `bǎifēnzhī...` | `35%` = 百分之三十五 (`bǎifēnzhī sānshíwǔ`) |
| **`56 / 56`** (tests) | 56个全部通过 | `wǔshíliù ge quánbù tōngguò` | All 56 tests passed |

---

## 10. Deep-Dive Engineering Jargon (进阶核心术语)

| English | 简体中文 | Pinyin | Literal Meaning / Context |
| :--- | :--- | :--- | :--- |
| **Split-Plane Architecture** | 双平面架构 | `shuāng píngmiàn jiàgòu` | Dual-plane architecture (Perception vs. 500 Hz RTDE) |
| **Tool Center Point (TCP)** | 工具中心点 | `gōngjù zhōngxīndiǎn` | Tool center point (`F800mm` focal spot) |
| **24-Coded-Ring Board** | 24编码圆环标定板 | `èrshísì biānmǎ yuánhuán biāodìngbǎn` | Revopoint Near-Mode calibration board |
| **Hand-Eye `AX = XB`** | 无参考手眼方程 | `wú cānkǎo shǒuyǎn fāngchéng` | Reference-free relative pose solver (`0.007 mm`) |
| **6-Face Surfel Chart** | 六面体素面元图 | `liùmiàn tǐsù miànyuántú` | Cube-map projection (`+Z, -X, +Y...`) |
| **PCA Eigenvalue Axis** | 主成分分析主轴 | `zhǔchéngfèn fēnxī zhǔzhóu` | Picks galvo sweep axis across rust streak |
| **Viterbi Dynamic Programming** | 维特比动态规划 | `wéitèbǐ dòngtài guīhuà` | Globally optimal flip-free IK branch path |
| **Damped Least-Squares (DLS)** | 阻尼最小二乘 | `zǔní zuìxiǎo èrchéng` | Singularity-safe Jacobian IK (`KUKA / FANUC`) |
| **5-Capsule Collision** | 五胶囊碰撞体 | `wǔ jiāonáng pèngzhuàngtǐ` | Arm links + scanner + beam-cone collision guard |
| **Hardwired Interlock (`CN6/CN8`)** | 硬件安全联锁接口 | `yìngjiàn ānquán liánsuǒ jiēkǒu` | 24V `Laser Start` & `Shutter Closed` hardware loop |
| **Pyrometer** (`1 kHz`) | 高温计 | `gāowēnjì` | High-temperature meter (`135°C` thin-sheet cutoff) |
| **Plume / Plasma Sensor** | 羽流传感器 | `yǔliú chuángǎnqì` | Detects ablation plume intensity for speed boost |
| **Thin Auto Sheet** (`0.8 mm`) | 汽车薄钢板 | `qìchē báo gāngbǎn` | Thin car sheet requiring `35%` power + skip-pass |
| **Workcell Envelope** | 工作站包络尺寸 | `gōngzuòzhàn bāoluò chǐcùn` | Max part size (`680×950 mm` flat, `380×420×450 mm` 3D) |
| **18-Pose Candidate Dome** | 18视角候选穹顶 | `shíbā shìjiǎo hòuxuǎn qióngdǐng` | 12 wall-orbit + 6 oblique candidate NBV viewpoints |
| **Zero-Drift Voxel Fusion** | 无漂移体素融合 | `wú piāoyí tǐsù rónghé` | FK-aligned `3.5 mm` multi-view stitching (`0.069 mm` RMS) |
| **Spatial VLM Prior** | 空间视觉语言先验 | `kōngjiān shìjué yǔyán xiānyàn` | Semantic advisor (`Qwen2.5-VL` / `Qwen3.5-2B`) |

