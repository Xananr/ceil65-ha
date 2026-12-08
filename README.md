# ceil65-ha

小米/易来吸顶灯 **`yeelink.light.ceil65`**（ESP32-C3-WROOM-02）的替换固件，接入 Home Assistant。

原始固件是 NuttX + WAMR AOT（非 ESP-IDF），无法直接改配置；本仓库是从 4MB 原厂备份反推引脚与串口协议后重写的固件。

## 功能

| 功能 | 状态 |
|---|---|
| 双色温调光（亮度 + 色温 2700–6500K） | ✅ 已实测 |
| 市电监测（有无市电 + 实测频率） | ✅ 已实现，阈值待现场校正 |
| 雷达串口收发（读参数表 / 写参数） | ✅ 已实测 |
| 雷达「有人/无人」上报 | ⚠️ **未破解**，见下文 |
| HA MQTT 自动发现 | ✅ 已实现 |
| OTA（网络 / 网页传 .bin） | ✅ 已实现 |
| 雷达 UART 引脚在 HA 里动态修改 | ✅ 已实现 |

## 引脚

| GPIO | 用途 | 依据 |
|---|---|---|
| 4 | 冷光 PWM（LEDC ch0） | 实测 |
| 5 | 暖光 PWM（LEDC ch1） | 实测 |
| 1 | 市电过零检测（板上 5.1k 下拉） | 实测，**必须走 ADC**，`digitalRead` 恒为 0 |
| 0 | 雷达 TX → ESP RX | 排除法推断（唯一未被占用的可用焊盘） |
| 3 | 雷达 RX ← ESP TX | **未证实**，可用 HA 里的「雷达 TX 引脚」改或设 255 关闭 |
| 2 | LEDC ch0（补光 `FillLight`，本机型未装） | 固件静态表 |
| 3 | 无 LED 连线 | 手电筒透光验证 |

原厂 LEDC 分配表：`ch0→GPIO2, ch1→GPIO3, ch2→GPIO4, ch3→GPIO5`，本机实际只用 4/5。

## 雷达协议（`EDQ15K_VA`，版本 `0x54C2`）

串口 **115200 8N1**，命令以 `\r\n` 结尾，文本协议。

```
#get al          → 一屏参数
#set rg <n>      → 同时写 mt_range 与 ps_range（疑似 0.01m，620 = 6.2m）
#set dl <n>      → delay，「超时无人移动时间」
#set pt <n>      → photo，光感阈值
#set mt<i> <n>   → motion_thd[i]，i = 0..9
#set ps<i> <n>   → presence_thd[i]，i = 0..9
```

`#get al` 返回样例：

```
VERSION:EDQ15K_VA_0x54C2
mt_range = 620
ps_range = 620
photo = 0
delay = 10
motion_thd[0] = 7200
motion_thd[1] = 3000
...
presence_thd[0] = 1000
...
```

其它 `#get xx`（st/ss/sd/rs/ms/ol/ps/mt/status）一律返回 `command error!`。

### 未解决的问题：人体状态从哪来

- 米家 App「人体感应设置」页有「移动检测情况：无人」，说明状态确实存在。
- 但原厂固件里**只有上面这些命令**（已把 AOT 模块全域字符串扫过），不存在状态查询命令。
- 原厂代码里有 `GT_Get_RadarStatus (%02x)` 与 `[GT]-1-2-3> %s Hd(%02x) <3-2-1-`，说明是**雷达主动吐行、固件解析**。
- 实测：180s / 200s 两轮录制（含挥手、走近走远），UART 上 **0 字节**。
- 曾观察到上电横幅与偶发单字节 `0x00`，疑似模块重启。

结论：当前固件不伪造「有人/无人」，只暴露「雷达字节数」「雷达最后一行」「雷达有数据」三个诊断实体，等协议破解后再加。

## 首次使用：WiFi 配置

WiFi **不写死在固件里**，运行时配置、存 NVS。

1. 上电后如果没保存过 WiFi（或连不上），设备会自动开热点 **`ceil65-setup`**（开放网络）。
2. 手机连上热点，一般会直接弹出配置页；没弹就浏览器打开 `http://192.168.4.1/`。
3. 填 SSID、密码、MQTT broker，保存后自动重启并连路由器。

连不上路由器时也会回落热点，**不会因为填错 WiFi 变砖**。

也可以编译前放一份出厂默认：复制 `src/secrets.example.h` 为 `src/secrets.h` 填好（该文件不进仓库）。没有也能编译。

## HA 接入

MQTT + 自动发现，无需手写 YAML。

Base topic：`ceil65/`

暴露的实体：

| 实体 | 类型 | 话题 |
|---|---|---|
| 主灯 | light | `ceil65/light/state` ← `ceil65/light/set` |
| 市电 | binary_sensor | `ceil65/mains/state` |
| 市电频率 / 纹波 | sensor | `ceil65/mains/freq`（`{"hz":50.0,"mv":420}`） |
| 雷达有数据 | binary_sensor | `ceil65/radar/active` |
| 雷达最后一行 / 字节数 | sensor | `ceil65/radar/line` / `ceil65/radar/bytes` |
| 雷达 RX / TX 引脚 | number | `ceil65/radar/rx` / `ceil65/radar/tx` |
| 雷达波特率 | select | `ceil65/radar/baud` |
| 雷达重新初始化 | button | `ceil65/radar/reinit` |
| WiFi 信号 / 运行时间 | sensor | `ceil65/rssi` / `ceil65/uptime` |
| 可用性 | — | `ceil65/avail`（LWT） |

### 雷达引脚热改

HA 里直接改「雷达 RX 引脚 / TX 引脚 / 波特率」，设备会立即 `Serial.end()` + 重新 `begin()` 并重发整套初始化参数，无需重编译。改完的值写进 NVS，掉电保留。

被占用的引脚会被拒绝：`1`（市电采样）、`4`/`5`（PWM）、`20`/`21`（USB）。TX 设 `255` 表示只收不发。

确认好正确引脚后，把 `src/main.cpp` 里的 `RADAR_RX` / `RADAR_TX` 默认值改掉，再删掉不需要的诊断实体，就固化了。

## 升级（两种，都不用拆机）

1. **网页**：`http://<设备IP>/update`，选 `.bin` 上传，自动重启。
2. **网络 OTA**：`pio run -t upload --upload-port ceil65.local`，或 Arduino IDE 的 OTA 端口。

分区表用的是 PlatformIO 默认双 app 布局（`app0` 0x10000 / `app1` 0x150000，各 1.25MB），OTA 有空间。

## 编译 / 首次烧录

```bash
# 编译
pio run -e ceil65

# 首次（串口，需 IO9 接地进下载模式）
esptool --chip esp32c3 --port /dev/cu.wchusbserial2110 --baud 460800 \
  --before no_reset --after no_reset write-flash \
  --flash-mode dio --flash-freq 80m --flash-size 4MB \
  0x0 .pio/build/ceil65/bootloader.bin \
  0x8000 .pio/build/ceil65/partitions.bin \
  0xe000 ~/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin \
  0x10000 .pio/build/ceil65/firmware.bin
```

凭据：`src/secrets.h` 是**可选**的出厂默认 WiFi，模板见 `src/secrets.example.h`。不加也行，首次开机进配置热点。

## 市电监测原理与校正

GPIO1 是分压后的市电检测节点，电压幅值达不到 C3 的数字高门限（所以原厂走 ADC）。固件每 3 秒采 200 点（约 1ms 一点，200ms 窗口≈10 个市电周期），计算：

- 峰峰值 `ripple`（mV）→ 判有无市电
- 带上迟滞的均值上穿次数 → 频率 `hz`

判据：`ripple ≥ 40mV` 且 `40 < hz < 60` 认为有市电。**首次上机请先看 HA 里的「市电纹波」实体**，若空载也有 40mV 以上噪声，把 `MAINS_RIPPLE_ON` 调高。

## 安全

驱动是非隔离的，**接 220V 时板地带电**。任何接线、拆板、测电阻/蜂鸣档操作前必须断开市电，并用电压档确认 0V。

## 致谢 / 参考

- 原厂固件备份：4MB，SHA256 `fd34e85083bd852485feb4046226a07e7c06a29303f0d1d10b1b15d079a7c5c1`
- 反汇编工具：capstone（`CS_ARCH_RISCV | CS_MODE_RISCV32 | CS_MODE_RISCVC`）

## License

MIT
