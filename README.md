# ceil65 — ESPHome 替换固件

Yeelight 吸顶灯（型号 `yeelink.light.ceil65`，ESP32-C3-WROOM-02，4MB flash）的 ESPHome 固件。
替代原厂 NuttX/WAMR 固件和此前的 Arduino+MQTT 固件。

## 为什么换成 ESPHome

HA 里原生自动发现（`_esphomelib._tcp` mDNS），不需要 MQTT broker。
电视能被 HA 自动发现是因为 `_airplay`/`_hap` 这类 mDNS 服务；ESPHome 广播
`_esphomelib._tcp`，HA 的 ESPHome 集成监听它，所以烧完就能在"设备与服务"里看到卡片。

## 已验证事实（来自实测，不是推断）

| 项目 | 结论 | 依据 |
|---|---|---|
| 主控 | ESP32-C3，4MB flash | 串口 `MIIO MODEL yeelink.light.ceil65` / `ARCH ESP32C3` |
| 冷光 | GPIO4 | 实测 PWM 点亮 |
| 暖光 | GPIO5 | 实测 PWM 点亮 |
| GPIO3 | 无 LED 连线；原厂 LEDC ch1 分配在此（补光能力） | 手电筒透光 + 原厂固件静态表 |
| GPIO1 真正用途 | 市电分压检测（2.1M+5.1k，峰值约 0.8V），原厂用于墙壁开关/灵动开关计数 | 电阻实测 + 原厂字符串 `Light_SwitchCounter`/`switch_count`/`WIFI Rst` + 说明书 |
| 开关重置 | 连续开关 8 次，第 9 次上电重置 WiFi、呼吸闪烁进配网 | Yeelight 说明书；原厂字符串佐证 |
| 雷达 | `EDQ15K_VA` 0x54C2，115200 8N1 文本协议 | 直连 TTL 抓到 `VERSION:` 横幅 |
| 雷达引脚 | ESP32 RX=GPIO6（接雷达 TX），TX=GPIO7（接雷达 RX） | v1.0.8 现场实测：`reinit rx=6 tx=7` 后 `#get al` 回一屏参数 |
| 雷达命令 | `#get al` / `#set rg\|dl\|pt\|mt%d\|ps%d` | 直连轮询实测有 `set ok` 回包 |
| 雷达状态 | **未破解** | 我们监控的 UART RX 线上 380s 录制（含挥手）0 字节；原厂固件无状态查询命令，状态应为雷达主动上报。GPIO3 上原厂是否有数据未直接抓到 |

## 功能状态

- ✅ 灯光拆分为独立实体（**v1.0.6 起**）：HA 里是"冷光 C"和"暖光 W"两盏单色灯，各自独立亮度；不再有 cwww 色温混合实体
  - **v1.0.3 起线性调光**：`gamma_correct: 1.0`，对齐原厂 10bit/1024 级线性 duty；ESPHome 默认 gamma 2.8 曾造成低亮度死区（31 灭、34 才亮）
  - **v1.0.6 起**：GPIO3 按原厂 LEDC ch1 能力补回"GPIO3 补光通道"亮度实体。本机无补光灯，主要用于反推/测量；注意 GPIO3 已被 LEDC 占用，不能同时做雷达 RX。
- ✅ 上电强制关灯（`restore_mode: ALWAYS_OFF`，不保存/恢复状态），不会因断电前开着而来电亮起
- ✅ WiFi 运行时可配（**v1.0.7 起不编译任何 SSID/密码**；连不上开 `ceil-1677-setup` 开放热点 + captive portal，凭据存 NVS）
- ✅ HA 原生自动发现 + 原生 API + OTA（v1.0.1 起均为**明文**，HA 添加设备无需填加密密钥）
  - 注意：明文 API/OTA 意味着同网段任何人可连设备/刷固件，仅适用于可信内网
- ✅ 在线更新检查：HA 固件更新实体每 6h 或手动点"检查更新"，访问仓库 `manifest.json` 比对 `project.version`，有新版本则显示并安装（md5 强校验，失败回滚）。仓库 `Xananr/ceil65-ha` 已公开作为更新源。**v1.0.10 起源地址改为 `https://fastly.jsdelivr.net/gh/Xananr/ceil65-ha@latest/manifest.json`**（`raw.githubusercontent.com` 和 `cdn.jsdelivr.net` 实测 TLS 超时；`@main` 会缓存旧 manifest，发布 1.0.9 后仍返回 1.0.8，`@latest` 指向最新 Release 实测立即生效）；HTTP 超时从 4.5s 提到 15s，看门狗 60s。每次发版后需 purge `https://purge.jsdelivr.net/gh/Xananr/ceil65-ha@latest/manifest.json`。发新版流程见仓库 README
- ✅ 网页 `/` 状态页、`/config`、`/update`（**v1.0.2 起免密码直连**，无任何认证；仅限可信内网）
- ✅ 雷达 UART：RX/TX/波特率可在 HA 里热改，收到的行转发到"雷达最后一行"文本实体和日志
  - **v1.0.8 起默认值实测固化为 RX=GPIO6 / TX=GPIO7**（本机是 embedded flash，GPIO6/7 可用）；此前“GPIO6–10 不可用”的排除假设是错的。RX/TX 下拉仍开放全部 GPIO0–GPIO21，TX 保留"禁用(只接收)"。
  - HA 按钮"雷达测试：#get al"直接发送 `#get al\r\n`；回包参数会解析到传感器实体。
- ✅ 雷达参数调试（**v1.0.8 起**）：HA 里可调"雷达探测范围设定 R"(`#set rg`)、"雷达无人延时设定 T"(`#set dl`)、"雷达光感阈值设定 P"(`#set pt`)，以及按段号调"移动阈值(当前段) M"/"存在阈值(当前段) S"(`#set mt<i>`/`#set ps<i>`)；"雷达：恢复原厂参数 D"一键写回原厂默认；传感器显示回读的 `mt_range/ps_range/photo/delay`。
- ⚠️ 市电检测原始电压：当前 ESPHome 轮询 ADC 采样率远低于 50Hz，读数接近 0V 属正常；**不能判断有无市电或测频率**，仅保留为诊断原始值。原厂 GPIO1 真正用途是墙壁开关计数，连续 8 次开关后第 9 次上电重置 WiFi；本固件尚未实现该重置逻辑。
- ⚠️ 雷达"有人/无人" presence 实体：**未做**（协议未破解，不伪造）
- ⚠️ 市电频率 Hz：**未做**（ESPHome adc 是轮询，做不到 Arduino 版 1ms×200 点高速采样）

## 引脚

| GPIO | 用途 | 备注 |
|---|---|---|
| 0 | 空闲 | v1.0.6 前曾误设为雷达 RX |
| 1 | 市电分压检测（ADC） | 原厂用于墙壁开关计数/第9次上电重置WiFi；当前仅诊断原始值，禁止改作雷达 |
| 2 | 空闲 | v1.0.6 前曾误设为雷达 TX |
| 3 | 补光 PWM（原厂 LEDC ch1） | v1.0.6 起占用，本机无补光灯；不能做雷达 RX |
| 6 | 雷达 RX（**实测固化**） | 接雷达 TX；v1.0.8 起默认 |
| 7 | 雷达 TX（**实测固化**） | 接雷达 RX；v1.0.8 起默认 |
| 4 | 冷光 PWM（LEDC ch2） | 占用 |
| 5 | 暖光 PWM（LEDC ch3） | 占用 |
| 20/21 | USB | 占用 |

v1.0.8 起 RX/TX 默认已固化为 GPIO6/7，下拉仍开放 GPIO0–GPIO21 供进一步反推。1（市电分压）、3（补光）、4/5（灯 PWM）、20/21（USB）不应再占用；11–17 在本模组未引出。此前"GPIO6–10 是内置 flash 不可用"的说法对本芯片不成立：esptool 显示 embedded flash 4MB (XMC)，GPIO6/7 可正常作 UART。

## 编译与烧录

```bash
cd firmware/ceil65-esphome
esphome compile ceil65.yaml
# USB-TTL 接烧录脚：GND/GND, TX->RX, RX->TX；不接 VCC（板子自己供电）
# IO9 接地并保持 -> 上电/复位 -> 全程按住直到烧录完成，进下载模式
# 全片擦除+烧录必须在同一条 esptool 命令里用 --erase-all 完成（v5 不支持命令 chaining）
esphome upload ceil65.yaml --device /dev/cu.wchusbserial2110
# 之后 OTA：esphome upload ceil65.yaml --device ceil-1677.local
# 明文 OTA（v1.0.1 起），无需密码/key
```

esptool 直接烧录时，ESPHome 产物在 `.esphome/build/ceil-1677/build/firmware.factory.bin`（首次）或 `firmware.ota.bin`（后续 OTA）。

## HA 接入

烧完开机后：设置 → 设备与服务 → 应该自动出现 `ceil-1677` 设备 → 添加。
设备名 = 固定前缀 `ceil` + 该板 eFuse MAC 末 2 字节（本机 MAC `34:fa:1c:aa:16:77` → 后缀 `1677`）。
注意：从 `ceil65` 改名的这台设备在 HA 里是**新设备**，旧的 `ceil65` 条目需要手动删除。
v1.0.1 起 API 为明文，HA 添加时不弹密钥框，直接配对即可。旧加密版固件升级到 v1.0.1 后，HA 里的设备条目可能需要删除重新添加（加密配置变了）。
不再需要 MQTT，也不依赖 Mosquitto 容器。

## 待验证（下次继续）

1. **雷达 TX/RX 脚位与方向**：✅ v1.0.8 已实测固化为 RX=GPIO6 / TX=GPIO7。剩余工作是观察参数写入后对探测行为的影响，
   必要时收窄/删除 RX/TX 下拉实体。
2. **雷达状态上报**：破解后加 presence 二进制传感器。原厂线索：`GT_Get_RadarStatus (%02x)`
   和 `Hd(%02x)` 单字节打印，可能是事件触发的短帧；未抓到前不伪造实体。
3. **GPIO1/市电**：原厂用于墙壁开关计数（连续 8 次开关后第 9 次上电重置 WiFi），本固件只暴露轮询 ADC 原始值（约 0.004V），
   不能判断有无市电/频率，也未实现重置逻辑。若要做，需 IDF ADC oneshot + 定时采样；即便重做，旧 Arduino 版实测噪声底
   2–81mV，单纯幅值阈值也不可靠，必须配 40–60Hz 频率门限。

## 与旧固件的关系

- 原厂 4MB 备份：`firmware/yeelight-ceil65-orig-4MB.bin`，SHA256 `fd34e85083bd852485feb4046226a07e7c06a29303f0d1d10b1b15d079a7c5c1`
- Arduino+MQTT 固件源码：`firmware/ceil65-pio/`（GitHub `Xananr/ceil65-ha`），保留作参考
- Mosquitto 容器已从 N100 删除（`/mnt/sata2-4/docker/mosquitto`、`/mnt/sata2-4/Configs/Mosquitto`）
