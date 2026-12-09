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
| GPIO3 | 无 LED 连线 | 手电筒透光检查 |
| 市电检测 | GPIO1，板上 5.1k 下拉，50Hz，幅值达不到数字高门限 | 电阻实测 + 需走 ADC |
| 雷达 | `EDQ15K_VA` 0x54C2，115200 8N1 文本协议 | 直连 TTL 抓到 `VERSION:` 横幅 |
| 雷达命令 | `#get al` / `#set rg\|dl\|pt\|mt%d\|ps%d` | 直连轮询实测有 `set ok` 回包 |
| 雷达状态 | **未破解** | 我们监控的 UART RX 线上 380s 录制（含挥手）0 字节；原厂固件无状态查询命令，状态应为雷达主动上报。GPIO3 上原厂是否有数据未直接抓到 |

## 功能状态

- ✅ 双色温调光（cwww，2700–6500K），HA 里是灯实体，带亮度+色温
  - **v1.0.3 起线性调光**：`gamma_correct: 1.0`，对齐原厂 10bit/1024 级线性 duty；ESPNome 默认 gamma 2.8 曾造成低亮度死区（31 灭、34 才亮）
- ✅ 上电强制关灯（`restore_mode: ALWAYS_OFF`，不保存/恢复状态），不会因断电前开着而来电亮起
- ✅ WiFi 运行时可配（两套密码尝试 + 连不上开 `ceil-1677-setup` 热点 + captive portal）
- ✅ HA 原生自动发现 + 原生 API + OTA（v1.0.1 起均为**明文**，HA 添加设备无需填加密密钥）
  - 注意：明文 API/OTA 意味着同网段任何人可连设备/刷固件，仅适用于可信内网
- ✅ 在线更新检查：HA 固件更新实体每 6h 或手动点"检查更新"，访问仓库 `manifest.json` 比对 `project.version`，有新版本则显示并安装（md5 强校验，失败回滚）。仓库 `Xananr/ceil65-ha` 已公开作为更新源，固件与 manifest 存于仓库根目录。发新版流程见仓库 README
- ✅ 网页 `/` 状态页、`/config`、`/update`（**v1.0.2 起免密码直连**，无任何认证；仅限可信内网）
- ✅ 雷达 UART：RX/TX/波特率可在 HA 里热改，收到的行转发到"雷达最后一行"文本实体和日志
  - **v1.0.5 起**：RX/TX 下拉开放 ESP32-C3 全部 GPIO0–GPIO21，仅用于反推验证；默认 RX=GPIO3 / TX=GPIO0 仍是按 WROOM-02 datasheet + 现场接线的反推值，方向未经实测确认。TX 保留"禁用(只接收)"。
  - **v1.0.5 起**：HA 按钮"雷达测试：#get al"直接发送 `#get al\r\n`，可配合逐脚切换反推雷达 TX/RX。
- ⚠️ 市电检测原始电压：当前 ESPHome 轮询 ADC 采样率远低于 50Hz，读数接近 0V 属正常；**不能判断有无市电或测频率**，仅保留为诊断原始值。
- ⚠️ 雷达"有人/无人" presence 实体：**未做**（协议未破解，不伪造）
- ⚠️ 市电频率 Hz：**未做**（ESPHome adc 是轮询，做不到 Arduino 版 1ms×200 点高速采样）

## 引脚

| GPIO | 用途 | 备注 |
|---|---|---|
| 0 | 雷达 TX（**默认反推值**；方向未实测确认） | HA 里可改，或设"禁用(只接收)" |
| 1 | 市电分压检测（ADC） | 占用；当前读数无实用价值，但物理上仍禁止改作雷达 |
| 3 | 雷达 RX（**默认反推值**；原厂 LEDC 表有 ch1→GPIO3，但该脚无 LED 连线） | HA 里可改 |
| 4 | 冷光 PWM | 占用 |
| 5 | 暖光 PWM | 占用 |
| 20/21 | USB | 占用 |

v1.0.5 起 RX/TX 下拉不再拦截任何脚（GPIO0–GPIO21 全开放），但 1（市电分压）、4/5（灯 PWM）、11–17（VDD_SPI/内部 flash）、20/21（UART0 烧录）仅用于临时反推，确认后请固化到实测脚。

## 编译与烧录

```bash
cd firmware/ceil65-esphome
esphome compile ceil65.yaml
# USB-TTL 接烧录脚：GND/GND, TX->RX, RX->TX；不接 VCC（板子自己供电）
# IO9 接地 -> 上电 -> 松手，进下载模式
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

1. **雷达 TX/RX 脚位与方向**：默认 TX=GPIO0 / RX=GPIO3 都是反推值，未经实测确认。
   v1.0.5 已开放全部 GPIO0–GPIO21 并加"雷达测试：#get al"按钮：先把 TX 切到候选脚并按按钮，
   用示波器/TTL 看雷达排针哪根线发出 `#get al\r\n`；再把 RX 切到另一侧候选脚，看"雷达最后一行"
   是否收到 `VERSION:EDQ15K_VA...` 和参数回包。确认后把默认值固化并收窄下拉。
2. **雷达状态上报**：破解后加 presence 二进制传感器。原厂线索：`GT_Get_RadarStatus (%02x)`
   和 `Hd(%02x)` 单字节打印，可能是事件触发的短帧；未抓到前不伪造实体。
3. **市电检测**：当前轮询 ADC 读数（约 0.004V）不能用于有无市电/频率判断。
   要么删掉这个实体，要么后续改用 IDF ADC oneshot + 定时器中断做 1ms×200 点采样；
   即使重做，旧 Arduino 版实测噪声底 2–81mV，单纯幅值阈值也不可靠，必须配 40–60Hz 频率门限。

## 与旧固件的关系

- 原厂 4MB 备份：`firmware/yeelight-ceil65-orig-4MB.bin`，SHA256 `fd34e85083bd852485feb4046226a07e7c06a29303f0d1d10b1b15d079a7c5c1`
- Arduino+MQTT 固件源码：`firmware/ceil65-pio/`（GitHub `Xananr/ceil65-ha`），保留作参考
- Mosquitto 容器已从 N100 删除（`/mnt/sata2-4/docker/mosquitto`、`/mnt/sata2-4/Configs/Mosquitto`）
