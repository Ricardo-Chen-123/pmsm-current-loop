# host/ — PMSM 电流环上位机（Windows 桌面版）

**下载即用**：从 [Releases](https://github.com/Ricardo-Chen-123/pmsm-current-loop/releases/latest) 下载 `PMSM_Host.exe`（约 36 MB，Windows 10/11 x64，单文件、免安装、不需要 Python）。
也可以直接用仓库源码运行：`python host/desktop/pmsm_host.py`。

<p align="center"><img src="preview.png" alt="桌面上位机演示模式预览" width="880"></p>

## 功能

| 区域 | 功能 |
|---|---|
| 串口 | pyserial 枚举 COM 口，波特率 115200 ~ 2 Mbps（默认 115200 8N1），连接/断开，状态指示；阻塞读线程（无轮询空转），写串口线程安全 |
| 通道 | 通道名按上报顺序配置（默认 `iq_ref,iq,id,ia,ib,vbus`），每通道勾选显示/隐藏、实时数值（约 8 Hz 刷新）；默认勾选 `iq_ref / iq / id`，相电流与母线按需勾选；运行中通道数变化自动补齐，不越界 |
| 波形 | 实时多通道波形，0.2 / 0.5 / 1 / 2 / 5 / 10 / 20 s 时间窗，公共 Y 轴自动缩放；按像素列 min/max 聚合保留尖峰；鼠标悬停逐点读数；暂停冻结 |
| 光标 | `Shift+左键` 设光标 A，`Ctrl+左键` 设光标 B，右键清除；顶部读数实时给出 Δt、1/Δt 与各可见通道 Δy（测阶跃时间/纹波幅值） |
| 时基 | 「按采样率」（默认 1000 Hz，适合扫频/DFT 分析）或「按到达时间」 |
| 记录 | 开始/停止记录（上限 30 万行）；「导出记录」导出采集行，「导出缓存」直接把当前波形缓存导出为 CSV（均带 BOM，Excel 直接打开） |
| 命令 | 文本行下发（回车发送，自动加 `\n`），↑/↓ 调历史（最近 50 条），快捷按钮 `PING / START / STOP`，收发日志（保留最近 400 条） |
| 记忆 | 自动记住上次的串口、波特率、时间窗、时基、采样率与窗口大小 |
| 演示 | 无硬件时内置 2 阶模型（ωn=2π·55 rad/s，ζ=0.55，iq 2 A 阶跃 4 s 周期）+ 相电流/母线电压 |

## 性能

10 kHz 采样、5 s 时间窗、3 个可见通道（5 万点/通道）下，单帧波形绘制约 **6 ms**（优化前约 32 ms）；20 s 窗口、6 通道、13 万点/通道的最坏情况约 17 ms/帧，仍能维持 30 fps 刷新。缓存每通道最多 131072 点（10 kHz 下约 13 s），更长的时间轴会自动丢弃最旧数据；需要长时间记录请用「开始记录」或导出缓存。

## 接线

USART2：PD5(TX) / PD6(RX)，经 USB-TTL 接 PC（TX/RX 交叉、共地），115200 8N1。A 板 J18 预留串口：pin4=PD5、pin3=PD6、pin2=GND。

## 上行协议（MCU → 上位机）

按 **行** 分隔（`\n`，`\r\n` 亦可），ASCII 文本，支持两种格式：

1. **VOFA FireWater 风格**（逗号分隔纯数值，按通道顺序）

   ```
   0.000,0.000,0.012,0.010,-0.005,24.01
   2.000,1.987,0.118,1.963,-0.992,24.02
   ```

2. **命名格式**（`name=value` 或 `name:value`，逗号分隔；未知名字自动追加通道）

   ```
   iq_ref=2.0,iq=1.98,id=0.12,ia=1.96,ib=-0.99,vbus=24.0
   ```

- `nan` 视为无效点（波形断开，不算解析错误）；含其他非数字字段的整行计入「解析错误」。
- 行首可选 `$` 或 `>` 前缀（自动忽略）。

### 带宽提醒

115200 8N1 约 11.5 KB/s 文本吞吐：

| 通道数 | 每帧字符 | 115200 可持续速率 | 建议 |
|---|---|---|---|
| 3（`iq_ref,iq,id`） | ~25 | ≈ 450 Hz | 够用 |
| 6 | ~55 | ≈ 200 Hz | 1 kHz 采样在 ISR 内**降采样**输出（如每 5 拍发 1 帧） |
| 6 | ~55 | 需 1 kHz | 波特率升到 921600（≈92 KB/s，可支持 ~1.6 kHz） |

> 建议 MCU 侧 ISR 只做 `snprintf` 进环形缓冲，主循环/串口中断慢慢发，避免打印拖慢 10 kHz 电流环。

## 下行协议（上位机 → MCU）

上位机只负责按行发送文本（结尾 `\n`），命令语义由 MCU 定义。约定一套最小命令集：

| 命令 | 含义 |
|---|---|
| `PING` | 连通测试，MCU 回 `PONG` 或状态行 |
| `START` / `STOP` | 启动 / 停止电流环或采样上报 |
| `SET Kp 0.35` | 写参数（`SET <名> <值>`，参数名 MCU 侧自定义） |
| `SWEEP START <f0> <f1> <amp> <cycles>` | （预留）d 轴正弦扫频，配合模块 4 自验证 |

## 源码与构建

```
host/
  README.md            本文件
  preview.png          桌面版演示截图（演示模式 + A/B 光标测量）
  desktop/
    pmsm_host.py       PySide6 单文件源码（约 1500 行）
    test_host.py       核心逻辑自测（协议解析 / 环形缓冲 / 格式化，19 项）
    requirements.txt   PySide6-Essentials==6.12.1, pyserial==3.5
    build_exe.bat      PyInstaller 单文件打包脚本
```

```bat
pip install -r requirements.txt pyinstaller
python pmsm_host.py          :: 直接运行
python pmsm_host.py --demo   :: 启动即演示模式
python test_host.py          :: 无窗口逻辑自测
build_exe.bat                :: 生成 dist\PMSM_Host.exe
```

## 待做

- [ ] 与板端实际上报/命令协议联调（当前按上文协议预留）
- [ ] 板载自验证联动：扫频采集 → 一键导出 → 自动调用 `simulation/scripts/` 算 Bode / PM
- [ ] 多帧拼接或二进制协议（JustFloat 兼容），用于 > 1 kHz 高通道数场景
