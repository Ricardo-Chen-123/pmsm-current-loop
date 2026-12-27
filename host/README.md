# host/ — PMSM 电流环上位机（Windows 桌面版，v0.3.0）

**下载即用**：从 [Releases](https://github.com/Ricardo-Chen-123/pmsm-current-loop/releases/latest) 下载 `PMSM_Host.exe`（Windows 10/11 x64，单文件、免安装、不需要 Python）。
也可以用仓库源码运行：`python host/desktop/pmsm_host.py`（启动即进演示模式可加 `--demo`）。

<p align="center"><img src="preview.png" alt="桌面上位机演示模式预览" width="960"></p>

## 三大功能页签

界面顶部为全局串口/遥测栏（串口、波特率、连接、演示模式、`BIN` 格式切换、`TLM` 周期切换），下方分 3 个页签：

### 1. 实时波形
- **十字线读数**（默认开启）：鼠标进入绘图区显示横竖虚线十字，竖线自动吸附最近采样点，横轴（时间）、纵轴（数值）均带蓝底标签，曲线交点有圆点标记，下方读数条给出精确时间与各可见通道值。
- **Simulink 式免修饰键游标**（告别 `Shift+` / `Ctrl+`）：
  - `游标 A`（黄）/ `游标 B`（粉）按钮在数据区放置游标，`一键双游标` 一次放好两个；顶部胶囊把手直接显示位置。
  - **鼠标靠近把手 ±7 px 内直接按住左键拖动**即可移动 A 或 B，不需要任何键盘修饰键；A/B 之间浅黄阴影高亮。
  - 也可点 `点选游标` 进入“左键点击放置游标”模式，顶部实时显示 `A / B / Δt / 1/Δt` 与各可见通道 `Δy`。
  - `清游标` 或双击复位视图可清除/还原。
- **暂停与历史回看（类 VOFA+ 时间轴）**：
  - `暂停` 按钮冻结画面但**继续后台收数与缓存**（可记录、可测量），再按一次恢复实时跟随。
  - 底部横向时间轴滑块可直接拖动查看**任意历史时刻**的波形（拖动时自动进入暂停回看，避免边滚边被新数据推走），右侧显示当前窗口时间范围，点 `回到最新` 立即恢复实时跟随。
- **鼠标滚轮缩放**：
  - 普通滚轮：以鼠标所在时间位置为锚点放大/缩小横轴（X 时间窗范围 0.002 s ~ 120 s）。
  - `Shift + 滚轮`：缩放纵轴（Y 幅值倍率）。
  - 未开 `点选游标` 时，**按住左键拖动 = 平移时间窗**（平移后自动暂停跟随）。
  - `双击` / `中键` / `复位视图`：恢复默认窗口与 Y 缩放。
- **时基与通道**：默认通道 `iq_ref,iq,id,ia,ib,vbus`，可自定义名称与显隐；时基支持「按采样率」或「按到达时间」；`NaN` 通道/点自动断开不画假线。
- **导出与记录**：支持记录（上限 30 万行）、导出记录/缓存 CSV（带 BOM，Excel 直接打开）、导出波形 PNG；通道上限缓存 131072 点/通道（10 kHz 下约 13 s）。

### 2. 参数与阶跃
- **参数面板**（`Kp / Ki / Kpd / Kid / Ilim` 五行，滑块 + 数字框双向同步）：
  - `下发参数 (SET)` 逐条发送 `SET <名> <值>`；板端经 `SrvParam_Update()` → `Cfg_Validate()` 双缓冲校验后回 `PARAM Kp=... Ki=...` 回执，面板按**板端实际生效值**反向同步（失败回 `ERR PARAM_RANGE`，不伪造成功）。
  - `读取 (GET PARAM)` 主动回读当前生效参数；`恢复面板默认值` 只恢复面板显示（不下发）。
  - 参数面板改 `Kp/Ki` 时同步作用于演示模型的闭环 PI，方便无硬件时立即观察整定效果。
- **阶跃响应自动测量**：
  - 设置 `初始给定 base`、`目标值 ref`、观察时长（默认 `15 ms`），点 `下发阶跃并自动测量`：
    1. 先下发 `IQREF <base>`（等 220 ms 稳态）→ 施加 `IQREF <ref>` 阶跃并记录施加时刻 `t_mark`；
    2. 观察窗结束后自动在 `t_mark` 附近搜索阶跃沿（回溯到最后一个基线采样点作 `t0`，避免把 `t0` 定在跳变后导致 `tr` 漏检）；
    3. 自动计算 6 项指标卡：**超调 σ%**、**上升时间 tr (10→90%)**、**调节时间 ts (±2% 带，未稳定显示 >观察窗)**、**峰值时间 tp**、**稳态误差 ess**、**稳态纹波峰峰值**。
  - 右侧专属阶跃波形图叠加 ±2% 稳定带（绿）、`t0` 基准线（白虚线）、10%/90% 点（蓝）、超调峰值点（橙）、`ts` 时刻（青），并默认叠加 `iq_ref` 参考阶跃线（蓝方波）；`适配最近阶跃窗口` 一键缩放。
  - `仅分析当前缓存` 可对「演示模式自动方波」或板端正在运行的波形直接做离线阶跃分析（在「实时波形」页也能用 `十字线/游标` 手动复核）。
  - 支持导出指标 CSV、阶跃曲线 CSV 与阶跃响应图 PNG（可直接做论文插图）。
  - 安全设计：阶跃功能本身只改 `IQREF` 给定变量，**不强开 PWM**；真实功率级如需先启动运行，需手动勾选 `阶跃前自动发 START`（默认关闭）。演示模式下自动方波激励在手动阶跃测试时自动关闭以免干扰定位。
- **采样率与电流环带宽的物理约束（重要）**：
  - 当前默认 PI 按 `R=0.30 Ω, L=100 µH, f_bw=800 Hz` 整定：`Kp≈0.503, Ki≈1508`，理论 tr 仅 **≈0.18 ms**、超调 **≈24.5%**。
  - 若上报周期为 5 ms（200 Hz）或 10 ms，0.18 ms 的上升沿和超调尖峰**物理上采不到**；要做快速电流阶跃指标测量，必须提高遥测帧率并同步设置时基的采样率（演示模式以 **10 kHz 全速率**上报，实测超调 24.46%、tr 0.182 ms、ts 1.10 ms）。界面会按实际采样间隔给出 `⚠ 采样间隔相对 tr 偏粗` 提示。

### 3. 频域自验证 Bode
- **数据来源三种方式**：
  1. `演示模型 DFT 扫频`：后台线程跑与 `simulation/scripts/sweep_dft.py` **同一离散递推与同步 DFT** 模型的多点扫频（支持进度条与取消），无需硬件即可验证完整流程；
  2. `下发板载扫频`：发送 `SWEEP START ...`（当前 MCU 固件诚实回 `ERR SWEEP_NOT_IMPL`，板载 DFT 注入规划在 P4/C3 阶段实现，收到 `SWEEP_PT` 频点时上位机已预留解析与曲线显示）；
  3. `导入频响 CSV` / `叠加参考 CSV`：导入/叠加 `simulation/results/sweep_dft.csv` 或外部实测频响文件，方便与理论地图逐点对比。
- **Bode 绘图**（纯 PySide6 `QPainter` 绘制，不依赖 matplotlib/pyqtgraph，单文件 exe 体积小）：
  - 对数频率双子图（上：幅频 dB，下：相频 °），支持视图切换：`L`（开环 L，默认）、`T`（闭环 T，标注 -3 dB 带宽点）、`S4`（同时画 `S / T / CS / PS` 四条灵敏度曲线）；
  - 可勾选 `叠加解析模型曲线`（黄色虚线）验证 DFT 离散误差，显示解析 PM 与实测 ΔPM 偏差；
  - 支持 `去旋转延时补偿 (Ts)` 参数，把每个频点的测量相位补偿 `exp(+jω·τ)` 后再反推 `L = T/(1−T)`；
  - 鼠标十字线贯穿幅频/相频两个子图，实时显示频率、增益(dB)与相位(°)；可导出 Bode PNG。
- **自动裕度指标卡**：闭环 `-3 dB` 带宽（相对直流增益降 3.0103 dB）、相位裕度 PM（所有 0 dB 交越中的最差值）、增益裕度 GM（相位交越处最差 dB 裕度）、0 dB 交越频率 fc、等效延时 τ（换算为 Ts 倍数）、峰值灵敏度 `Ms / Mt`。
  - 已验证仓库 17 点 50–2000 Hz 基线（Kp=1.9, Ki=3770, R=2 Ω, L=1 mH）：`PM=71.55°`（解析 71.63°，误差 **-0.08°**）、`GM=15.21 dB`、带宽 `433.1 Hz`、`τ≈1.77 Ts`、`Ms=1.27`。

## 上行协议（MCU → 上位机，混合流自动兼容）

上位机使用 `StreamParser` 混合解析字节流，**JustFloat 二进制帧、FireWater 文本 CSV、命名键值行与调试日志可同时混传**：

1. **JustFloat 二进制（默认，`BIN 1`）**：每帧 N 个小端 float32 + 固定 4 字节帧尾 `00 00 80 7F`（IEEE754 `+Inf`）。默认 6 通道 28 字节/帧。
   - 解析器锁定通道数 N 后只在精确偏移 `pos + 4N` 校验帧尾，**绝不会把浮点字节里恰好出现的 `0x0A` 当换行符**，支持任意碎包/跨包重组；两帧之间夹 ASCII 日志行时自动按行提取日志。
2. **FireWater 文本 CSV（`BIN 0`）**：`0.0,1.2,0.3,nan,nan,24.1`（行首可选 `$`/`>`）。
3. **命名格式**：`iq_ref=2.0,iq=1.98,id=0.12`（未知通道名自动追加）。
4. **日志/状态/回执行分流**：`BOOT OK`、`state=IDLE`、`PARAM ...`、`PONG ...`、`OK ...`、`ERR ...` 一律进入日志区并同步更新 `MCU 状态` 卡片或参数面板，**绝不计入「解析错误」或波形通道**；真正无法识别且长得像数据帧的行才计入解析错误。
5. `nan`（含二进制 IEEE754 NaN 或文本 `nan`）视为无效点：波形断开，不算解析错误。

## 下行协议（上位机 → MCU）

所有下行命令为 ASCII 文本行（结尾 `\n`）。当前固件 `User/service/srv_cmd.c` 已完整实现并在 PC 通过单测与 DLL 端到端联测：

| 命令 | 板端行为与回执 |
|---|---|
| `PING` | 回 `PONG state=IDLE faults=0x0 tlm_ms=5 bin=1 iq_ref=0`（上位机据此更新 MCU 状态） |
| `START` / `STOP` | 调 `App_Sm_RequestRun(true/false)`，回 `OK START` / `OK STOP`；状态迁移时另发 `state=...` 文本行 |
| `GET PARAM` | 回 `PARAM Kp=... Ki=... Kpd=... Kid=... Ilim=... iq_ref=... rev=...` |
| `SET Kp\|Ki\|Kpd\|Kid\|Ilim <v>` | 经 `SrvParam_Update()` + `Cfg_Validate()` 校验；成功回完整 `PARAM ...`（`revision` 自增，控制周期边界重装增益），越界/NaN 回 `ERR PARAM_RANGE` / `ERR BAD_VALUE` |
| `IQREF <A>`（或 `STEP <A>`） | 设置 q 轴电流参考变量（自动按 `i_limit_a` 限幅，**不强开 PWM**），回 `OK iq_ref=<实际值>` |
| `FAULT CLR`（或 `CLRFLT`） | 先撤运行请求 `App_Sm_RequestRun(false)` 防自动重启，再清软件故障锁存并复位状态机；故障源仍在回 `ERR FAULT_ACTIVE` |
| `BIN 0` / `BIN 1` | 切换 FireWater 文本 / JustFloat 二进制遥测格式，回 `OK bin=0` / `OK bin=1` |
| `TLM <ms>` | 设置遥测上报周期（0=关闭上报，范围 0..10000 ms），回 `OK tlm_ms=<ms>` |
| `SWEEP ...` | 板载 DFT 扫频尚未实现，明确回 `ERR SWEEP_NOT_IMPL`（请先用上位机 Bode 页演示 DFT） |

## MCU 侧遥测来源与串口驱动说明

- **通道映射**：`[iq_ref, iq, id, ia, ib, vbus]`。
  - `iq_ref / iq / id` 来自 `SrvSnapshot_Read()`（seqlock 控制快照）；在 P3 电流环 ISR 尚未运行（快照 `tick_ms == 0`）时，`iq_ref` 回显 `App_Sm_GetIqRef()` 便于联调给定链路。
  - `ia / ib / vbus` 来自 `HalSense_ReadCurrents / ReadVbus`；当前 ADC 仍是桩返回 false 时填 **NaN**（上位机自动断开显示），不伪造数据。
- **非阻塞串口**（`User/bsp/bsp_uart.c`）：TX 2048 B 环形缓冲 + `TXE` 中断逐字节发送（入队即返回，不占用 10 kHz 控制周期 CPU）；RX 512 B 环形缓冲 + `RXNE` 中断接收；主循环 `SrvTelem_Poll()` 每次最多取 256 B 组行，并按周期发遥测帧。
  - 发送前检查 `BspUart_TxFree()` 是否够一整帧（28 B），不够则**整帧丢弃并计数**（`SrvTelem_GetFrameDropCount()`），绝不发半帧破坏上位机帧同步。

### 115200 波特率带宽预算（必看）

115200 8N1 物理极限 ≈ **11.52 KB/s**。6 通道 JustFloat 一帧 = **28 字节**：

| 遥测周期 `TLM` | 名义帧率 | 6ch 二进制带宽需求 | 115200 下是否可持续 |
|---|---|---|---|
| `5` ms（默认） | 200 Hz | 5.6 KB/s | ✅ 充裕（还剩一半以上带宽发日志/回执） |
| `2` ms | 500 Hz | 14.0 KB/s | ❌ 超出极限，会触发整帧丢弃，自动降速到链路极限 |
| `1` ms | 1000 Hz | 28.0 KB/s | ❌ 超出极限（需 ≥ 300 kbaud 波特率，如 921600） |

- 需要高带宽测阶跃（>1 kHz）时：要么在 CubeMX/串口工具改用 **921600 波特率**（≈92 KB/s，6ch JF 可支持 ~3 kHz，3ch 可 ~5 kHz，上位机波特率框手动填入），要么换更高带宽接口（USB CDC / 以太网）。在 115200 下给阶跃指标测量限速是**物理定律**，不是软件 bug。

## 接线

USART2：PD5(TX) / PD6(RX)，经 USB-TTL 接 PC（USB-TTL 的 RXD 接板子 PD5、TXD 接 PD6、GND 共地），默认 **115200 8N1**。A 板 J18 预留串口：pin4=PD5、pin3=PD6、pin2=GND。

## 源码、自测与打包

```
host/
  README.md            本文件
  preview.png          桌面版演示截图（十字线 + A/B 游标 + 底部历史时间轴）
  desktop/
    pmsm_host.py       PySide6 主界面（三大页签、命令/串口线程、演示闭环）
    pmsm_analysis.py   纯逻辑层：StreamParser / 阶跃指标 / DFT 扫频模型 / L=T/(1-T) 频域反推
    pmsm_widgets.py    QPainter 绘图控件：WaveformWidget / BodeWidget（零第三方绘图库）
    test_host.py       逻辑自测（仓库内 44 项；脱离仓库时 39 项 + CSV 项自动跳过）
    requirements.txt   PySide6-Essentials==6.12.1, pyserial==3.5
    build_exe.bat      PyInstaller 单文件打包脚本
```

```bat
pip install -r requirements.txt pyinstaller
python pmsm_host.py          :: 直接运行
python pmsm_host.py --demo   :: 启动即演示模式（10 kHz 全速率模型）
python test_host.py          :: 逻辑自测
build_exe.bat                :: 生成 dist\PMSM_Host.exe（自动包含同目录 pmsm_analysis / pmsm_widgets）
```

## 待做

- [ ] 拿到 A 板后在真实串口链路做联调冒烟（当前已完成 Keil 0 错 0 警编译、C 单测 34 项与 PC 端真实 C DLL↔上位机往返验证，但**尚未上板实测 UART2 收发**）
- [ ] 板载扫频自验证（P4 / C3）：`SWEEP START` 注入与整周期 DFT 上报 `SWEEP_PT`，接入 Bode 页第三数据源
- [ ] P3 电流环 TIM1 更新中断跑通后，`ia/ib/vbus` 由 ADC 实采填入，`iq/iq_ref` 由快照同拍发布，阶跃测试配合高波特率或高速缓存抓取完成实测
