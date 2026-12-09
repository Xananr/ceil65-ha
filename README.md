# ceil65-ha

小米/易来吸顶灯 **`yeelink.light.ceil65`**（ESP32-C3-WROOM-02）的替换固件，接入 Home Assistant。

原始固件是 NuttX + WAMR AOT（非 ESP-IDF），无法直接改配置；本仓库是从 4MB 原厂备份反推引脚与串口协议后重写的固件。

## 当前固件：ESPHome（ceil-1677）

本仓库根目录的 `firmware.factory.bin` / `firmware.ota.bin` 与 `manifest.json` 是 **ESPNome 固件**，设备名 `ceil-1677`，上电强制关灯。当前版本 **1.0.3**。下方大段内容是最初 Arduino/MQTT 固件的历史记录。

**v1.0.1 起 API 与 OTA 均为明文**：HA 添加 `ceil-1677` 时不再弹"输入加密密钥"，直接配对即可；OTA 上传也不再需要 key。代价是同网段任何人都能连接设备/刷固件，仅适用于可信内网。**v1.0.2 起网页 `/` `/config` `/update` 也免密码直连**（此前自作主张加的 digest 认证已移除），同样仅限可信内网。

**v1.0.3 修复两项**：
1. **调光线性化**：原厂 NuttX LEDC duty 掩码 `0x3ff`=10bit 线性（1024 级），ESPNome 默认 gamma 2.8 导致低亮度死区（网页亮度 31→实际 duty 22/8191≈0.3%，肉眼灭；34 才微微亮）。改 `gamma_correct: 1.0` 恢复线性，分度只比原厂更细（LEDC 13bit）。
2. **雷达引脚反推修正**：按 WROOM-02 datasheet + 现场接线记录，排除 flash(6-10)/市电(1)/PWM(4/5)/烧录(20/21)/未引出(11-17) 后，物理可用仅 0/3/18/19。默认改为 **RX=GPIO3 / TX=GPIO0**（雷达 TX→ESP RX 交叉）；HA 里由 number(0-21 / 0-255) 改为 select 下拉，TX 的"禁用(只接收)"代替荒唐的 255 引脚号。**引脚方向仍属推断，未实测收到雷达数据，可在 HA 内切换验证。**

- 首次串口烧录用 `firmware.factory.bin`（含 bootloader + 分区表）。
- 从 Arduino 固件 OTA 升级可用 `firmware.ota.bin`；注意旧分区表 app 槽只有 1.25MB，升级后仍是旧表。要换新表必须串口烧 factory。

### 在线更新检查（本仓库即更新源）

设备内 `update` 实体每 6 小时（或 HA 里手动点"检查更新"）访问本仓库的
`https://raw.githubusercontent.com/Xananr/ceil65-ha/main/manifest.json`，与固件内编译的
`project.version` 做**字符串相等**比对：

- 相等 → "已是最新"，不提示。
- 不等 → HA 出现可更新提示，点"安装"后从 `manifest.builds[].ota.path`（相对路径，指向本仓库的
  `firmware.ota.bin`）下载，用 `ota.md5` 强校验后刷入，失败自动回滚。

**发布新版的固定流程**（改一处漏一处就会导致检查失效）：

1. 改 `ceil65.yaml` 的 `esphome.project.version`（纯数字点分，如 `1.0.1`）。
2. `esphome compile ceil65.yaml` 重新编译。
3. 把新 `firmware.factory.bin` / `firmware.ota.bin` 覆盖到仓库根目录。
4. 改 `manifest.json`：`version` 改成与步骤 1 完全相同的字符串；`ota.md5` 改成
   `md5 -q firmware.ota.bin` 的实测值；`path` 保持 `firmware.ota.bin`。
5. push 后设备下次检查即可发现新版本。

HTTPS 拉取依赖 ESP-IDF CA 证书包（http_request 自动启用）+ SNTP 校时，否则证书有效期校验失败。

## 功能（以下为最初 Arduino/MQTT 固件记录）

| 功能 | 状态 |
|---|---|
| 双色温调光（亮度 + 色温 2700–6500K） | ✅ 已实测 |
| 市电监测（有无市电 + 实测频率） | ✅ 已实现，阈值待现场校正 |
| 雷达串口收发（读参数表 / 写参数） | ✅ 已实测 |
| 雷达「有人/无人」上报 | ⚠️ **未破解**，见下文 |
| HA MQTT 自动发现 | ✅ 已实现 |
| OTA（网络 / 网页传 .bin） | ✅ 已实现 |
| OTA 写入中断电 / 新固件起不来 → 自动回滚 | ✅ 已实现，未上机实测 |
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

被占用的引脚会被拒绝：`1`（市电采样）、`4`/`5`（PWM）、`11`–`17`（`VDD_SPI` 与内部 SPI flash，碰了立即复位）、`20`/`21`（USB）。TX 设 `255`（或任何 `200`–`255` 的值）表示只收不发。

> 1.0.0 只挡了 `1/4/5/20/21`，把 RX 设成 `12` 会被接受并写进 NVS，重启后当场访问冲突、无限重启，WiFi 永远起不来 —— 必须重新接线烧录。1.1.0 已封死这一段。

确认好正确引脚后，把 `src/main.cpp` 里的 `RADAR_RX` / `RADAR_TX` 默认值改掉，再删掉不需要的诊断实体，就固化了。

## 升级（两种，都不用拆机）

1. **网页**：`http://<设备IP>/update`，选 `.bin` 上传，自动重启。
2. **网络 OTA**：`pio run -t upload --upload-port ceil65.local`，或 Arduino IDE 的 OTA 端口。

分区表用的是 PlatformIO 默认双 app 布局（`app0` 0x10000 / `app1` 0x150000，各 1.25MB），OTA 有空间。

### 断电与失败自动回滚

**写入阶段断电不会切分区。** Arduino 的 `Update.end()` 要等全部数据写完、镜像头与可启动性校验通过后，才调用 `esp_ota_set_boot_partition()`（`Updater.cpp:262`）。在这之前断电，otadata 没动，重启照旧跑旧固件。

**切换后起不来会回滚。** 这套 bootloader 本身是 `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`，但 Arduino 的 `initArduino()` 默认会在 `setup()` 之前就调 `verifyOta()`（weak，默认 `true`）把新固件标记为「有效」，等于把回滚关掉。本固件用 core 留的钩子接管了这件事：

```cpp
extern "C" bool verifyRollbackLater() { return true; }   // 推迟确认
```

于是确认时机变成固件自己说了算：**新固件必须跑满 15 秒**（`OTA_CONFIRM_MS`，此时主循环在转、WiFi/AP 已处理完毕）才调用 `esp_ota_mark_app_valid_cancel_rollback()`。在这 15 秒内：

- 崩溃重启 → bootloader 看到 `PENDING_VERIFY`，判定失败，**回滚到旧固件**
- 主动断电 → 同上，回滚

串口会打印 `[ota] 新固件自检通过，已确认` 或回滚发生在旧固件启动时。

> 验证依据：`nm` 查 `firmware.elf`，`verifyRollbackLater` 是强符号（T）覆盖了 core 的 weak 定义；`esp_ota_mark_app_valid_cancel_rollback` 存在于镜像中，说明回滚代码在核心库编译时确实被启用。**尚未在硬件上实测回滚过程。**

## 网页入口按网络状态分级

配置热点是开放网络（无密码），谁能连上谁就是管理员，所以在里面**不注册**设备控制、清空配置和固件升级路由：

| 路由 | 配置模式（未连路由器） | 已连路由器 |
|---|---|---|
| `/` 状态页 | ✅（不显示升级链接） | ✅ |
| `/config` | ✅ WiFi + MQTT 完整配置 | ✅ 仅 MQTT；WiFi 只读并提示如何重配 |
| `/update` 固件升级 | ❌ 403 | ✅ |
| `/factory` 清空配置 | ❌ 403 | ✅ |
| `/on` `/off` `/bri` `/k` 灯控 | ❌ 403 | ✅ |

WiFi 配置只在「还没连上网络」时开放；连上之后要改 WiFi，断电重启即可回到热点模式。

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

GPIO1 是分压后的市电检测节点，电压幅值达不到 C3 的数字高门限（所以原厂走 ADC）。固件每 3 秒采 200 点（约 850us 一点，≈170ms 窗口≈8.5 个市电周期），计算：

- 峰峰值 `ripple`（mV）→ 判有无市电
- 带上迟滞的均值上穿次数 → 频率 `hz`

判据：`ripple ≥ 40mV` 且 `40 < hz < 60` 认为有市电。**首次上机请先看 HA 里的「市电纹波」实体**，若空载也有 40mV 以上噪声，把 `MAINS_RIPPLE_ON` 调高。

采样是**分片非阻塞**的：每次 `loop()` 只采一个点就返回。1.0.0 一次性阻塞 170ms，期间雷达 RX 环形缓冲（256B）会溢出、Web 与 MQTT 都会卡顿；而且点间隔一旦被拉长，用固定 `dt` 算出的频率会偏（实测 54.6Hz vs 真值 50Hz），所以改用每点实际时间戳计算。

## 兜底机制

| 场景 | 兜底 | 状态 |
|---|---|---|
| 没配 WiFi / 连不上路由器 | 自动开热点 `ceil65-setup`，DNS 劫持直接弹配置页 | 已有 |
| 配置模式下的攻击面 | 开放热点里不注册升级/清配置/灯控路由，一律 403 | 新增 |
| 配置改坏但仍能启动 | 网页 `/factory` 清空 NVS 回配置热点（仅已连网时可用） | 新增 |
| 断电/崩溃导致启动循环 | RTC 内存重启计数，连续 4 次异常启动自动清空 WiFi/雷达配置并强开热点 | 新增 |
| OTA 写入过程中断电 | 分区切换在全部写完并校验后才发生，重启仍跑旧固件 | 框架保证 |
| OTA 切完但新固件起不来 | 15 秒内未自检确认 → bootloader 回滚到旧固件 | 新增 |
| NVS 里存了非法引脚/波特率 | 启动时校验，回落到出厂默认 | 新增 |
| RX 与 TX 设成同一脚 | 拒绝，保持原值 | 新增 |
| 雷达发二进制、长时间无 `\n` | 800ms 无换行丢弃残包，不再吞掉后续真实行 | 新增 |
| HA 下发的 JSON 超过 80 字节 | 缓冲提升到 192（实测 HA 完整 payload 82 字节） | 新增 |

重启计数放在 RTC 内存：**断电不累积，只有软复位（OTA / 网页保存重启）才计数**，稳定跑满 30 秒即清零。

## 已知限制

- **回滚窗口 15 秒。** OTA 后新固件正常跑满 15 秒才被确认；这期间断电会回到旧固件。要调整改 `OTA_CONFIRM_MS`。
- **回滚只能救「起不来」，救不了「起得来但功能坏」。** 例如灯不亮、雷达读不到，固件照常跑满 15 秒就会被确认。这种情况用 `/update` 重新刷回旧版本。
- **回滚机制未在硬件上实测**，依据是 core 自带的 sdkconfig 配置与链接符号。
- **`/config`、`/update` 无账号认证**。配置热点已裁掉升级入口，但已连网状态下同一局域网内任何人都能刷固件。不建议放到不可信网段。
- **无硬件看门狗**，`loop()` 卡死后不会自动重启。
- `60Hz` 供电（发电机等）会被判为「无市电」，因为频率窗口是 `(40, 60)` 开区间。

## 测试

纯逻辑层抽在 `src/logic.h`（不依赖 Arduino），固件和主机测试共用同一份实现。

```bash
cd test
g++ -std=c++17 -O1 -Wall -Wextra -o /tmp/t_logic test_logic.cpp && /tmp/t_logic
```

覆盖：引脚白名单（含 flash 段）、RX/TX 同脚、波特率白名单、色温映射全扫、市电判定（断电/正弦/削顶/小信号/掉电/时间戳回绕）、雷达行解析（空行/二进制/无换行/超长）、MQTT 解析（截断/越界/畸形）、字符串截断、变砖链条推演。

测试里 `*Legacy` 系列断言的是 1.0.0 的行为，**故意保留为失败**，用来说明缺陷真实存在；同名无后缀的是修复版，应当全绿。

## 安全

驱动是非隔离的，**接 220V 时板地带电**。任何接线、拆板、测电阻/蜂鸣档操作前必须断开市电，并用电压档确认 0V。

## 致谢 / 参考

- 原厂固件备份：4MB，SHA256 `fd34e85083bd852485feb4046226a07e7c06a29303f0d1d10b1b15d079a7c5c1`
- 反汇编工具：capstone（`CS_ARCH_RISCV | CS_MODE_RISCV32 | CS_MODE_RISCVC`）

## License

MIT
