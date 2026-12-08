/*
 * yeelink.light.ceil65  ——  Home Assistant 固件
 *
 * 一块板子同时干三件事：
 *   1) 双色温调光（PWM，HA 灯实体，亮度 + 色温）
 *   2) 市电监测（GPIO1 上的 50Hz 检测节点，ADC 采样判有无 + 实测频率）
 *   3) 雷达串口（GPIO0 RX，115200 8N1，文本协议）—— 当前进度：能收发、能读参数表，
 *      人体上报格式尚未破解，固件做「收到什么就报什么」，不臆造有人/无人
 *
 * HA 接入：MQTT + 自动发现（零手写配置）
 * 升级：ArduinoOTA（网络） + 网页 /update（传 .bin），都不用拆机
 *
 * ---- 引脚 ----
 *   GPIO4  冷光 PWM          (LEDC ch0)          已实测
 *   GPIO5  暖光 PWM          (LEDC ch1)          已实测
 *   GPIO1  市电过零检测       (板上 5.1k 下拉)    已实测，必须走 ADC
 *   GPIO0  雷达 TX -> ESP RX  (排除法得出)        推断
 *   GPIO3  雷达 RX <- ESP TX  (该脚无 LED 连线)   未证实，见 RADAR_TX_ENABLED
 *
 * ---- 雷达协议（实测，115200 8N1，命令以 \r\n 结尾） ----
 *   "#get al"          -> 回一屏参数：VERSION / mt_range / ps_range / photo /
 *                         delay / motion_thd[0..9] / presence_thd[0..9]
 *   "#set rg <n>"      -> 同时改 mt_range 与 ps_range（疑似 0.01m，620 = 6.2m）
 *   "#set dl <n>"      -> delay，对应 App「超时无人移动时间」
 *   "#set pt <n>"      -> photo，光感阈值
 *   "#set mt<i> <n>"   -> motion_thd[i]
 *   "#set ps<i> <n>"   -> presence_thd[i]
 *   其它 "#get xx" 一律回 "command error!"
 */

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <DNSServer.h>
#include <esp_ota_ops.h>
#include "logic.h"

// 出厂默认 WiFi 是可选的：有 secrets.h 就用里面的，没有就首次开机进配置热点
#if __has_include("secrets.h")
  #include "secrets.h"
#else
  #define WIFI_SSID  ""
  #define WIFI_PASS  ""
#endif

#define FW_VERSION  "1.2.0"
#define BUILD_STAMP __DATE__ " " __TIME__
#define AP_SSID     "ceil65-setup"

// ------------------------------------------------------------------ OTA 回滚
// Arduino core 的 initArduino() 会在 setup() 之前跑：
//   运行分区状态 == PENDING_VERIFY → 调 verifyOta()（weak，默认 return true）
//   → 立刻 esp_ota_mark_app_valid_cancel_rollback()
// 结果：新固件只要能进 setup 就被判“有效”，bootloader 的回滚机制等于被关掉
//（本套 bootloader 其实是 CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y 的）。
//
// 这里用 core 留的钩子把确认时机接回本固件：
//   返回 true = 推迟确认，由本固件自检通过后自己调 mark_valid。
//   若自检失败/中途崩溃/断电，bootloader 下次启动会把该分区判失败并回滚到旧固件。
extern "C" bool verifyRollbackLater() { return true; }

// 自检窗口：跑满这么久且主循环一直在转，才认为新固件可用。
// 太短容易被通电抖动误判，太长则 OTA 后立刻断电会被回滚。
#define OTA_CONFIRM_MS 15000

// ------------------------------------------------------------------ 引脚
using ceil65::PIN_COLD;
using ceil65::PIN_WARM;
using ceil65::PIN_MAINS;
#define RADAR_RX 0
#define RADAR_TX 3
#define RADAR_TX_NONE 255
 
// 雷达 UART 引脚/波特率在运行时可变（HA 里配置），以下是出厂默认值。
// 不能占用的引脚：1(市电采样)、4/5(冷/暖 PWM)、11..17(VDD_SPI 与内部 flash)、20/21(USB)。
#define RADAR_BAUDS ceil65::BAUDS
static const uint32_t RADAR_BAUD_DEFAULT = 115200;

// ------------------------------------------------------------------ PWM
static const int CH_COLD = 0;
static const int CH_WARM = 1;
static const int PWM_FREQ = 1000;
static const int PWM_BITS = 10;
using ceil65::PWM_MAX;
using ceil65::CCT_MIN;
using ceil65::CCT_MAX;

// ------------------------------------------------------------------ 市电
static const int MAINS_N = 200;        // 200 点 @ ~850us = 170ms 窗口，约 8.5 个市电周期
static const int MAINS_RIPPLE_ON = 40; // mV 峰峰值，高于此认为有市电（可用 HA 里的纹波实体校正）
static const int MAINS_RIPPLE_OFF = 20;// mV 迟滞下阈，防抖
static const uint32_t MAINS_STEP_US = 850;
static const uint32_t MAINS_PERIOD_MS = 3000;
uint16_t sampBuf[MAINS_N];
uint32_t sampT[MAINS_N];               // 每点实际时间戳(us)：采样拆到多次 loop，间隔不再等距

// ------------------------------------------------------------------ 运行时状态
bool  lightOn = true;
int   bright = 180;        // 0..255
int   kelvin = 4000;
bool  mainsPresent = false;
float mainsHz = 0.0f;
int   mainsRipple = 0;

unsigned long lastRadarPokeMs = 0;
unsigned long radarBytes = 0;
unsigned long radarLastRxMs = 0;
unsigned long radarLastByteMs = 0;
char  radarLine[96];
char  radarLast[96] = "";
static ceil65::LineReader lr;

// ------------------------------------------------------------------ 配置（NVS）
struct Cfg {
  char host[48];
  uint16_t port;
  char user[32];
  char pass[48];
  char name[24];
  // 雷达 UART：可在 HA 里直接改，确认后固化
  uint8_t  radarRx;     // 0..21
  uint8_t  radarTx;     // 0..21，>=200 表示不发送
  uint32_t radarBaud;   // 9600..921600
  // WiFi：运行时配置，存 NVS
  char wSsid[33];
  char wPass[65];
};
Cfg cfg;
Preferences prefs;

WiFiClient net;
PubSubClient mqtt(net);
WebServer web(80);
HardwareSerial Radar(1);
DNSServer dns;
bool apMode = false;

// ------------------------------------------------------------------ 小工具
String topic(const char *suffix) { return String("ceil65/") + suffix; }

void deviceBlock(char *out, size_t n) {
  snprintf(out, n,
           "\"dev\":{\"ids\":[\"ceil65_c3\"],\"name\":\"吸顶灯 ceil65\","
           "\"mf\":\"custom\",\"mdl\":\"ceil65-C3\",\"sw\":\"%s\"}", FW_VERSION);
}

void publishDiscovery(const char *component, const char *object, const char *payload) {
  String t = String("homeassistant/") + component + "/ceil65/" + object + "/config";
  mqtt.publish(t.c_str(), payload, true);
}

void publishAllDiscovery() {
  char dev[128];
  deviceBlock(dev, sizeof(dev));
  char j[640];

  snprintf(j, sizeof(j),
           "{\"name\":\"主灯\",\"uniq_id\":\"ceil65_light\",\"schema\":\"json\","
           "\"cmd_t\":\"ceil65/light/set\",\"stat_t\":\"ceil65/light/state\","
           "\"avty_t\":\"ceil65/avail\",\"brightness\":true,\"brightness_scale\":255,"
           "\"supported_color_modes\":[\"color_temp\"],\"min_kelvin\":%d,\"max_kelvin\":%d,"
           "\"ic\":\"mdi:ceiling-light\",%s}", CCT_MIN, CCT_MAX, dev);
  publishDiscovery("light", "light", j);

  snprintf(j, sizeof(j),
           "{\"name\":\"市电\",\"uniq_id\":\"ceil65_mains\",\"stat_t\":\"ceil65/mains/state\","
           "\"avty_t\":\"ceil65/avail\",\"pl_on\":\"ON\",\"pl_off\":\"OFF\","
           "\"ic\":\"mdi:power-plug\",%s}", dev);
  publishDiscovery("binary_sensor", "mains", j);

  snprintf(j, sizeof(j),
           "{\"name\":\"市电频率\",\"uniq_id\":\"ceil65_freq\",\"stat_t\":\"ceil65/mains/freq\","
           "\"avty_t\":\"ceil65/avail\",\"unit_of_meas\":\"Hz\",\"dev_cla\":\"frequency\","
           "\"stat_cla\":\"measurement\",\"val_tpl\":\"{{ value_json.hz }}\","
           "\"ic\":\"mdi:sine-wave\",%s}", dev);
  publishDiscovery("sensor", "freq", j);

  snprintf(j, sizeof(j),
           "{\"name\":\"市电纹波\",\"uniq_id\":\"ceil65_ripple\",\"stat_t\":\"ceil65/mains/freq\","
           "\"avty_t\":\"ceil65/avail\",\"unit_of_meas\":\"mV\",\"stat_cla\":\"measurement\","
           "\"val_tpl\":\"{{ value_json.mv }}\",\"ic\":\"mdi:pulse\",%s}", dev);
  publishDiscovery("sensor", "ripple", j);

  snprintf(j, sizeof(j),
           "{\"name\":\"雷达有数据\",\"uniq_id\":\"ceil65_radar_active\","
           "\"stat_t\":\"ceil65/radar/active\",\"avty_t\":\"ceil65/avail\","
           "\"pl_on\":\"ON\",\"pl_off\":\"OFF\",\"ic\":\"mdi:radar\",%s}", dev);
  publishDiscovery("binary_sensor", "radar_active", j);

  snprintf(j, sizeof(j),
           "{\"name\":\"雷达最后一行\",\"uniq_id\":\"ceil65_radar_line\","
           "\"stat_t\":\"ceil65/radar/line\",\"avty_t\":\"ceil65/avail\","
           "\"ic\":\"mdi:text-box-outline\",%s}", dev);
  publishDiscovery("sensor", "radar_line", j);

  snprintf(j, sizeof(j),
           "{\"name\":\"雷达字节数\",\"uniq_id\":\"ceil65_radar_bytes\","
           "\"stat_t\":\"ceil65/radar/bytes\",\"avty_t\":\"ceil65/avail\","
           "\"stat_cla\":\"total_increasing\",\"ent_cat\":\"diagnostic\",%s}", dev);
  publishDiscovery("sensor", "radar_bytes", j);

  // ---- 雷达 UART 可在 HA 里调，调完再固化 ----
  snprintf(j, sizeof(j),
           "{\"name\":\"雷达 RX 引脚\",\"uniq_id\":\"ceil65_radar_rx\","
           "\"cmd_t\":\"ceil65/radar/rx/set\",\"stat_t\":\"ceil65/radar/rx\","
           "\"avty_t\":\"ceil65/avail\",\"min\":0,\"max\":21,\"step\":1,\"mode\":\"box\","
           "\"ic\":\"mdi:import\",\"ent_cat\":\"config\",%s}", dev);
  publishDiscovery("number", "radar_rx", j);

  snprintf(j, sizeof(j),
           "{\"name\":\"雷达 TX 引脚\",\"uniq_id\":\"ceil65_radar_tx\","
           "\"cmd_t\":\"ceil65/radar/tx/set\",\"stat_t\":\"ceil65/radar/tx\","
           "\"avty_t\":\"ceil65/avail\",\"min\":0,\"max\":255,\"step\":1,\"mode\":\"box\","
           "\"ic\":\"mdi:export\",\"ent_cat\":\"config\",%s}", dev);
  publishDiscovery("number", "radar_tx", j);

  snprintf(j, sizeof(j),
           "{\"name\":\"雷达波特率\",\"uniq_id\":\"ceil65_radar_baud\","
           "\"cmd_t\":\"ceil65/radar/baud/set\",\"stat_t\":\"ceil65/radar/baud\","
           "\"avty_t\":\"ceil65/avail\",\"ops\":[\"9600\",\"19200\",\"38400\",\"57600\","
           "\"115200\",\"230400\",\"460800\",\"921600\"],"
           "\"ic\":\"mdi:speedometer\",\"ent_cat\":\"config\",%s}", dev);
  publishDiscovery("select", "radar_baud", j);

  snprintf(j, sizeof(j),
           "{\"name\":\"雷达重新初始化\",\"uniq_id\":\"ceil65_radar_reinit\","
           "\"cmd_t\":\"ceil65/radar/reinit\",\"avty_t\":\"ceil65/avail\","
           "\"ic\":\"mdi:restart\",\"ent_cat\":\"config\",%s}", dev);
  publishDiscovery("button", "radar_reinit", j);

  snprintf(j, sizeof(j),
           "{\"name\":\"WiFi 信号\",\"uniq_id\":\"ceil65_rssi\",\"stat_t\":\"ceil65/rssi\","
           "\"avty_t\":\"ceil65/avail\",\"unit_of_meas\":\"dBm\",\"dev_cla\":\"signal_strength\","
           "\"stat_cla\":\"measurement\",\"ent_cat\":\"diagnostic\",%s}", dev);
  publishDiscovery("sensor", "rssi", j);

  snprintf(j, sizeof(j),
           "{\"name\":\"运行时间\",\"uniq_id\":\"ceil65_uptime\",\"stat_t\":\"ceil65/uptime\","
           "\"avty_t\":\"ceil65/avail\",\"unit_of_meas\":\"s\",\"dev_cla\":\"duration\","
           "\"stat_cla\":\"total_increasing\",\"ent_cat\":\"diagnostic\",%s}", dev);
  publishDiscovery("sensor", "uptime", j);
}

// ------------------------------------------------------------------ 灯
void pwmWrite(int ch, int v) {
  if (v < 0) v = 0;
  if (v > PWM_MAX) v = PWM_MAX;
  ledcWrite(ch, v);
}

void applyLight() {
  int c = 0, w = 0;
  ceil65::duty(kelvin, bright, lightOn, &c, &w);   // 越界值在逻辑层夹住
  pwmWrite(CH_COLD, c);
  pwmWrite(CH_WARM, w);
}

void publishLightState() {
  if (!mqtt.connected()) return;
  char j[128];
  snprintf(j, sizeof(j),
           "{\"state\":\"%s\",\"brightness\":%d,\"color_mode\":\"color_temp\",\"color_temp_kelvin\":%d}",
           lightOn ? "ON" : "OFF", bright, kelvin);
  mqtt.publish(topic("light/state").c_str(), j, true);
}

// ------------------------------------------------------------------ 市电采样
// 1.1.0：改成分片非阻塞采样。原来一次性阻塞 170ms+，
// 期间雷达 RX 环形缓冲(256B)会溢出、Web 与 MQTT 都会卡。
static int  sampIdx = 0;
static unsigned long sampNextUs = 0;
static bool sampBusy = false;
static bool mainsBooted = false;
static unsigned long lastMainsMs = 0;

void finishMains() {
  ceil65::Mains m = ceil65::evalMainsT(sampBuf, sampT, MAINS_N, mainsPresent,
                                       MAINS_RIPPLE_ON, MAINS_RIPPLE_OFF);
  mainsRipple = m.ripple;

  bool changed = (m.present != mainsPresent);
  mainsPresent = m.present;
  mainsHz = mainsPresent ? m.hz : 0.0f;

  if (changed) {
    Serial.printf("[mains] %s ripple=%dmV hz=%.2f\n",
                  mainsPresent ? "ON" : "OFF", m.ripple, m.hz);
    if (mqtt.connected())
      mqtt.publish(topic("mains/state").c_str(), mainsPresent ? "ON" : "OFF", true);
  }
  if (mqtt.connected()) {
    char j[96];
    snprintf(j, sizeof(j), "{\"hz\":%.2f,\"mv\":%d}", mainsHz, mainsRipple);
    mqtt.publish(topic("mains/freq").c_str(), j, true);
  }
}

// 每 loop 调一次：到点采一个样本就返回，绝不等待
void mainsTick() {
  unsigned long nowMs = millis();

  if (!sampBusy) {
    if (mainsBooted && (nowMs - lastMainsMs) < MAINS_PERIOD_MS) return;
    sampBusy = true;
    sampIdx = 0;
    sampNextUs = micros();
    return;
  }

  unsigned long now = micros();
  if ((long)(now - sampNextUs) < 0) return;      // 还没到下一个采样点

  sampBuf[sampIdx] = (uint16_t)analogReadMilliVolts(PIN_MAINS);
  sampT[sampIdx]   = (uint32_t)now;
  sampIdx++;
  sampNextUs = now + MAINS_STEP_US;

  if (sampIdx >= MAINS_N) {
    finishMains();
    sampBusy = false;
    mainsBooted = true;
    lastMainsMs = nowMs;
  }
}

// ------------------------------------------------------------------ 雷达
void radarSend(const char *cmd) {
  if (cfg.radarTx >= 200) return;   // 发送被禁用
  Radar.print(cmd);
  Radar.print("\r\n");
}

// 白名单只在 logic.h 里维护一份：除了市电/PWM/USB，
// 还必须封死 GPIO11(VDD_SPI) 与 GPIO12..17(内部 SPI flash)，否则配成 UART 会立即复位。
bool radarPinAllowed(int p) { return ceil65::pinAllowed(p); }

void radarBegin() {
  Radar.end();
  delay(20);
  int tx = (cfg.radarTx >= 200) ? -1 : (int)cfg.radarTx;
  Radar.begin(cfg.radarBaud, SERIAL_8N1, cfg.radarRx, tx);
  delay(30);
  while (Radar.available()) Radar.read();
  lr.reset();
  radarLastByteMs = 0;
  Serial.printf("[radar] uart rx=%u tx=%d baud=%lu\n",
                cfg.radarRx, tx, (unsigned long)cfg.radarBaud);
}

void radarInit() {
  // 复刻原厂上电初始化：整套参数发一遍（也顺便验证「必须初始化才会上报」这个猜测）
  radarSend("#set rg 620");
  radarSend("#set dl 10");
  radarSend("#set pt 0");
  static const int MT[10] = {7200, 3000, 3000, 2000, 1250, 1250, 1250, 1250, 1250, 1250};
  char c[24];
  for (int i = 0; i < 10; i++) {
    snprintf(c, sizeof(c), "#set mt%d %d", i, MT[i]);
    radarSend(c);
  }
  for (int i = 0; i < 10; i++) {
    snprintf(c, sizeof(c), "#set ps%d %d", i, 1000);
    radarSend(c);
  }
  radarSend("#get al");
}

void radarPoll() {
  while (Radar.available()) {
    int c = Radar.read();
    if (c < 0) break;
    radarBytes++;
    radarLastRxMs = millis();
    radarLastByteMs = radarLastRxMs;

    if (lr.feed(c, radarLine, sizeof(radarLine))) {
      ceil65::safeCopy(radarLast, sizeof(radarLast), radarLine);
      Serial.printf("[radar] %s\n", radarLast);
      if (mqtt.connected()) mqtt.publish(topic("radar/line").c_str(), radarLast, true);
    }
  }

  // 脏数据保护：雷达若发的是二进制，可能长时间不出现 \n。
  // 1.0.0 会把半个包一直攒在缓冲里，把后续真实行整段吞掉。
  if (lr.len > 0 && radarLastByteMs && (millis() - radarLastByteMs > 800)) {
    Serial.printf("[radar] 丢弃无换行残包 %d 字节\n", lr.len);
    lr.reset();
  }
}

// ------------------------------------------------------------------ MQTT
void publishRadarCfg() {
  if (!mqtt.connected()) return;
  mqtt.publish(topic("radar/rx").c_str(), String(cfg.radarRx).c_str(), true);
  // 回读真实值：禁用时就是 255。1.0.0 回读 3（默认 RX 脚），界面与实际不符。
  mqtt.publish(topic("radar/tx").c_str(), String(cfg.radarTx).c_str(), true);
  mqtt.publish(topic("radar/baud").c_str(), String(cfg.radarBaud).c_str(), true);
}

void saveRadarCfg() {
  prefs.begin("ceil65", false);
  prefs.putUChar("r_rx", cfg.radarRx);
  prefs.putUChar("r_tx", cfg.radarTx);
  prefs.putULong("r_baud", cfg.radarBaud);
  prefs.end();
}

void onMqtt(char *t, uint8_t *p, unsigned int len) {
  // HA 的 JSON 可达 82 字节以上（state+brightness+color_mode+color_temp_kelvin），
  // 1.0.0 用 80 字节缓冲会把 color_temp_kelvin 整段截掉。
  char s[192];
  unsigned int n = len < sizeof(s) - 1 ? len : sizeof(s) - 1;
  memcpy(s, p, n);
  s[n] = 0;
  String tp(t);

  if (tp == "ceil65/light/set") {
    ceil65::LightCmd c = ceil65::parseLight(s);
    if (c.hasState)  lightOn = c.on;
    if (c.hasBri)    bright  = c.bri;
    if (c.hasKelvin) kelvin  = c.kelvin;
    applyLight();
    publishLightState();
    return;
  }

  if (tp == "ceil65/radar/rx/set") {
    int pin = atoi(s);
    if (ceil65::pinsCompatible(pin, cfg.radarTx)) {
      cfg.radarRx = (uint8_t)pin;
      saveRadarCfg(); radarBegin(); radarInit(); publishRadarCfg();
      Serial.printf("[radar] RX -> %d\n", pin);
    } else {
      Serial.printf("[radar] RX %d 被拒绝（占用/flash/与 TX 同脚）\n", pin);
      publishRadarCfg();
    }
    return;
  }

  if (tp == "ceil65/radar/tx/set") {
    int pin = atoi(s);
    if (pin == RADAR_TX_NONE) {
      cfg.radarTx = RADAR_TX_NONE;
      saveRadarCfg(); radarBegin(); publishRadarCfg();
      Serial.println("[radar] TX 已禁用（只收不发）");
    } else if (ceil65::pinsCompatible(cfg.radarRx, pin)) {
      cfg.radarTx = (uint8_t)pin;
      saveRadarCfg(); radarBegin(); radarInit(); publishRadarCfg();
      Serial.printf("[radar] TX -> %d\n", pin);
    } else {
      Serial.printf("[radar] TX %d 被拒绝（占用/flash/与 RX 同脚）\n", pin);
      publishRadarCfg();
    }
    return;
  }

  if (tp == "ceil65/radar/baud/set") {
    uint32_t b = (uint32_t)strtoul(s, nullptr, 10);
    if (ceil65::baudAllowed(b)) {
      cfg.radarBaud = b;
      saveRadarCfg(); radarBegin(); radarInit(); publishRadarCfg();
      Serial.printf("[radar] baud -> %lu\n", (unsigned long)b);
    } else {
      Serial.printf("[radar] baud %lu 被拒绝\n", (unsigned long)b);
      publishRadarCfg();
    }
    return;
  }

  if (tp == "ceil65/radar/reinit") {
    radarBegin();
    radarInit();
    Serial.println("[radar] reinit");
    return;
  }
}

void mqttEnsure() {
  if (cfg.host[0] == 0) return;
  if (!WiFi.isConnected()) return;
  if (mqtt.connected()) return;
  static unsigned long lastTry = 0;
  if (lastTry && millis() - lastTry < 5000) return;
  lastTry = millis();

  String lwt = topic("avail");
  bool ok;
  if (cfg.user[0]) ok = mqtt.connect(cfg.name, cfg.user, cfg.pass, lwt.c_str(), 0, true, "offline");
  else             ok = mqtt.connect(cfg.name, nullptr, nullptr, lwt.c_str(), 0, true, "offline");

  if (ok) {
    Serial.println("[mqtt] connected");
    mqtt.publish(lwt.c_str(), "online", true);
    publishAllDiscovery();
    publishLightState();
    mqtt.publish(topic("mains/state").c_str(), mainsPresent ? "ON" : "OFF", true);
    mqtt.publish(topic("radar/bytes").c_str(), String(radarBytes).c_str(), true);
    publishRadarCfg();
  } else {
    Serial.printf("[mqtt] fail rc=%d\n", mqtt.state());
  }
}

// ------------------------------------------------------------------ Web
// 配置值会拼进 HTML 属性，必须转义：SSID/设备名里带 ' 或 < 会破坏页面（存储型 XSS）
String htmlEsc(const char *s) {
  String o;
  if (!s) return o;
  for (const char *p = s; *p; p++) {
    switch (*p) {
      case '<':  o += "&lt;";  break;
      case '>':  o += "&gt;";  break;
      case '&':  o += "&amp;"; break;
      case '"':  o += "&quot;"; break;
      case '\'': o += "&#39;"; break;
      default:   o += *p;
    }
  }
  return o;
}

void sendStatus() {
  String h = "<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'>";
  h += "<style>body{font-family:-apple-system,sans-serif;max-width:520px;margin:24px auto;padding:0 16px;line-height:1.7}</style>";
  h += "<h2>吸顶灯 ceil65</h2>";
  if (apMode) {
    h += "<p><b>配置模式</b>（未连上路由器）<br>热点 " AP_SSID " · IP " +
         WiFi.softAPIP().toString() + "</p>";
  } else {
    h += "<p>已连接 " + String(cfg.wSsid) + "<br>IP " + WiFi.localIP().toString() +
         "<br>RSSI " + String(WiFi.RSSI()) + " dBm</p>";
  }
  h += "<p>固件 " + String(FW_VERSION) + " · " + String(BUILD_STAMP) + "</p>";
  h += "<p>灯：" + String(lightOn ? "开" : "关") + " / 亮度 " + String(bright) +
       " / " + String(kelvin) + "K</p>";
  h += "<p>市电：" + String(mainsPresent ? "有" : "无") + " / " + String(mainsHz, 2) +
       " Hz / 纹波 " + String(mainsRipple) + " mV</p>";
  h += "<p>雷达 UART：RX=" + String(cfg.radarRx) + " TX=" +
       String((int)cfg.radarTx) + (cfg.radarTx >= 200 ? "（只收不发）" : "") + " @ " +
       String(cfg.radarBaud) + "</p>";
  h += "<p>雷达字节：" + String(radarBytes) + "<br>最后一行：" + String(radarLast) + "</p>";
  if (apMode) {
    h += "<p><a href='/config'>配置 WiFi / MQTT</a></p>";
    h += "<p style='color:#666'>配置模式：升级与设备控制入口已关闭。</p>";
  } else {
    h += "<p><a href='/on'>开灯</a> · <a href='/off'>关灯</a> · <a href='/config'>MQTT 设置</a>"
         " · <a href='/update'>固件升级</a></p>";
  }
  web.send(200, "text/html; charset=utf-8", h);
}

void sendConfigPage() {
  String h = "<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'>";
  h += "<style>body{font-family:-apple-system,sans-serif;max-width:520px;margin:24px auto;padding:0 16px}"
       "label{display:block;margin:10px 0 4px}input{width:100%;padding:6px;box-sizing:border-box}</style>";
  h += "<h2>配置</h2><form method=POST action='/config'>";
  if (apMode) {
    // WiFi 只在「还没连上网络」时开放配置
    h += "<h3>WiFi</h3>";
    h += "<label>SSID</label><input name=wssid value='" + htmlEsc(cfg.wSsid) + "'>";
    h += "<label>密码</label><input name=wpass type=password value='' placeholder='留空=不改'>";
  } else {
    h += "<h3>WiFi</h3><p>当前 <b>" + htmlEsc(cfg.wSsid) + "</b>（已连接）<br>"
         "<small>要改 WiFi：断电重启，上电后连热点 " AP_SSID " 再配。</small></p>";
  }
  h += "<h3>MQTT</h3>";
  h += "<label>Broker 地址</label><input name=host value='" + htmlEsc(cfg.host) +
       "' placeholder='192.168.x.x'>";
  h += "<label>端口</label><input name=port value='" + String(cfg.port) + "'>";
  h += "<label>用户名（可空）</label><input name=user value='" + htmlEsc(cfg.user) + "'>";
  // 密码不回显：1.0.0 直接把它写进 value，任何能打开页面的人都能看到明文
  h += String("<label>MQTT 密码（") + (cfg.pass[0] ? "已设置，留空=不改" : "未设置") +
       "）</label><input name=pass type=password value=''>";
  h += "<label>设备名</label><input name=name value='" + htmlEsc(cfg.name) + "'>";
  h += "<label>雷达 RX 引脚（0-10/18/19；11-17 与 1/4/5/20/21 禁用）</label><input name=rrx value='" +
       String(cfg.radarRx) + "'>";
  h += "<label>雷达 TX 引脚（同上，255 = 只收不发）</label><input name=rtx value='" +
       String(cfg.radarTx) + "'>";
  h += "<label>雷达波特率</label><input name=rbaud value='" + String(cfg.radarBaud) + "'>";
  h += "<p><button type=submit>保存并重启</button></p></form>";
  h += "<p><a href='/'>返回</a> · <a href='/factory'>恢复出厂配置</a></p>";
  web.send(200, "text/html; charset=utf-8", h);
}

void setupWeb() {
  web.on("/", sendStatus);
  web.on("/config", HTTP_GET, sendConfigPage);
  web.on("/config", HTTP_POST, []() {
    // safeCopy 保证末字节为 NUL：1.0.0 的 strncpy(n-1) 在输入超长时不留终止符
    ceil65::safeCopy(cfg.host, sizeof(cfg.host), web.arg("host").c_str());
    int p = web.arg("port").toInt();
    cfg.port = (p > 0 && p < 65536) ? (uint16_t)p : 1883;
    ceil65::safeCopy(cfg.user, sizeof(cfg.user), web.arg("user").c_str());
    // 密码留空 = 不改，与 WiFi 密码语义一致（页面上已不回显旧值）
    if (web.arg("pass").length())
      ceil65::safeCopy(cfg.pass, sizeof(cfg.pass), web.arg("pass").c_str());
    String nm = web.arg("name");
    if (nm.length()) ceil65::safeCopy(cfg.name, sizeof(cfg.name), nm.c_str());

    int rrx = web.arg("rrx").toInt();
    int rtx = web.arg("rtx").toInt();
    uint32_t rb = (uint32_t)web.arg("rbaud").toInt();

    // 引脚必须按组合校验：单看一个合法，不代表 RX/TX 不同脚
    int newRx = ceil65::pinAllowed(rrx) ? rrx : (int)cfg.radarRx;
    int newTx = (rtx == RADAR_TX_NONE) ? RADAR_TX_NONE
              : (ceil65::pinAllowed(rtx) ? rtx : (int)cfg.radarTx);
    if (ceil65::pinsCompatible(newRx, newTx)) {
      cfg.radarRx = (uint8_t)newRx;
      cfg.radarTx = (uint8_t)newTx;
    } else if (ceil65::pinsCompatible(newRx, cfg.radarTx)) {
      cfg.radarRx = (uint8_t)newRx;
      Serial.printf("[cfg] TX %d 与 RX %d 冲突，只接受 RX\n", newTx, newRx);
    } else if (ceil65::pinsCompatible(cfg.radarRx, newTx)) {
      cfg.radarTx = (uint8_t)newTx;
      Serial.printf("[cfg] RX %d 与 TX %d 冲突，只接受 TX\n", newRx, newTx);
    } else {
      Serial.println("[cfg] 雷达引脚组合非法，保持原值");
    }
    if (ceil65::baudAllowed(rb)) cfg.radarBaud = rb;

    String wssid = web.arg("wssid");
    String wpass = web.arg("wpass");
    if (wssid.length()) ceil65::safeCopy(cfg.wSsid, sizeof(cfg.wSsid), wssid.c_str());
    if (wpass.length()) ceil65::safeCopy(cfg.wPass, sizeof(cfg.wPass), wpass.c_str());

    prefs.begin("ceil65", false);
    prefs.putString("w_ssid", cfg.wSsid);
    prefs.putString("w_pass", cfg.wPass);
    prefs.putString("host", cfg.host);
    prefs.putUShort("port", cfg.port);
    prefs.putString("user", cfg.user);
    prefs.putString("pass", cfg.pass);
    prefs.putString("name", cfg.name);
    prefs.putUChar("r_rx", cfg.radarRx);
    prefs.putUChar("r_tx", cfg.radarTx);
    prefs.putULong("r_baud", cfg.radarBaud);
    prefs.end();

    web.send(200, "text/html; charset=utf-8",
             "<meta name=viewport content='width=device-width,initial-scale=1'>已保存，正在重启…");
    delay(800);
    ESP.restart();
  });

  // ---- 以下路由只在「已连上路由器」时注册 ----
  // 配置热点是开放网络，谁能连上谁就是管理员；在里面暴露固件升级、
  // 清空配置、设备控制，等于把刷砖入口挂到门口。一律不注册。
  if (!apMode) {

  // 兜底入口：配置改坏时不用拆机，网页一键清空回配置热点
  web.on("/factory", []() {
    prefs.begin("ceil65", false);
    prefs.clear();
    prefs.end();
    web.send(200, "text/html; charset=utf-8",
             "<meta name=viewport content='width=device-width,initial-scale=1'>"
             "已清空配置，重启后进入热点 " AP_SSID "…");
    delay(800);
    ESP.restart();
  });

  web.on("/on", []() { lightOn = true; applyLight(); publishLightState(); web.sendHeader("Location", "/"); web.send(302); });
  web.on("/off", []() { lightOn = false; applyLight(); publishLightState(); web.sendHeader("Location", "/"); web.send(302); });
  web.on("/bri", []() {
    int b = web.arg("v").toInt();
    if (b >= 0 && b <= 255) { bright = b; applyLight(); publishLightState(); }
    web.sendHeader("Location", "/"); web.send(302);
  });
  web.on("/k", []() {
    int k = web.arg("v").toInt();
    if (k >= CCT_MIN && k <= CCT_MAX) { kelvin = k; applyLight(); publishLightState(); }
    web.sendHeader("Location", "/"); web.send(302);
  });

  web.on("/update", HTTP_GET, []() {
    String h = "<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'>";
    h += "<style>body{font-family:-apple-system,sans-serif;max-width:520px;margin:24px auto;padding:0 16px}</style>";
    h += "<h2>固件升级</h2><p>当前版本 " + String(FW_VERSION) + "</p>";
    h += "<form method=POST action='/update' enctype='multipart/form-data'>";
    h += "<input type=file name=firmware accept='.bin'><p><button type=submit>上传并重启</button></p></form>";
    h += "<p><a href='/'>返回</a></p>";
    web.send(200, "text/html; charset=utf-8", h);
  });
  web.on("/update", HTTP_POST, []() {
    bool ok = !Update.hasError();
    web.send(200, "text/plain; charset=utf-8",
             ok ? "镜像已写入并切换，正在重启。新固件需自检 "
                  "15 秒才算生效，这期间断电会自动回滚到旧固件。"
                : "升级失败，仍运行旧固件，可直接重试。");
    if (ok) { delay(600); ESP.restart(); }
  }, []() {
    HTTPUpload &u = web.upload();
    if (u.status == UPLOAD_FILE_START) {
      Serial.printf("[ota] start %s\n", u.filename.c_str());
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
    } else if (u.status == UPLOAD_FILE_WRITE) {
      if (Update.write(u.buf, u.currentSize) != u.currentSize) Update.printError(Serial);
    } else if (u.status == UPLOAD_FILE_END) {
      if (!Update.end(true)) Update.printError(Serial);
      else Serial.printf("[ota] done %u bytes\n", u.totalSize);
    }
  });

  }  // if (!apMode)

  web.onNotFound([]() {
    if (apMode) {
      web.send(403, "text/plain; charset=utf-8",
               "配置模式下只开放 WiFi / MQTT 配置。连上路由器后再访问升级与设备控制。");
    } else {
      web.send(404, "text/plain; charset=utf-8", "not found");
    }
  });

  web.begin();
}

// ------------------------------------------------------------------ WiFi
void startAp() {
  apMode = true;
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID);
  delay(200);
  dns.start(53, "*", WiFi.softAPIP());
  Serial.printf("[wifi] 进入配置模式，热点 %s，打开 http://%s/\n",
                AP_SSID, WiFi.softAPIP().toString().c_str());
}

// 返回 true 表示已连上路由器
bool wifiConnect() {
  if (cfg.wSsid[0] == 0) {
    Serial.println("[wifi] 没有保存的 WiFi");
    startAp();
    return false;
  }
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(cfg.name);
  WiFi.begin(cfg.wSsid, cfg.wPass);
  Serial.printf("[wifi] 连接 %s", cfg.wSsid);
  for (int i = 0; i < 50 && WiFi.status() != WL_CONNECTED; i++) { delay(500); Serial.print('.'); }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[wifi] 已连接 %s\n", WiFi.localIP().toString().c_str());
    return true;
  }
  Serial.println("[wifi] 连接失败，回落到配置热点");
  startAp();
  return false;
}

// ------------------------------------------------------------------ setup
// 连续异常重启计数：放在 RTC 内存，软复位/OTA 保留，断电清零。
// 用来兜住「配置本身有害 → 无限重启 → WiFi/OTA 都进不去」这种变砖。
RTC_NOINIT_ATTR static uint32_t bootGuard;
RTC_NOINIT_ATTR static uint32_t bootMagic;
#define BOOT_MAGIC     0xC3116500u
#define BOOT_GUARD_MAX 4

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.printf("\n=== ceil65 HA firmware %s (%s) ===\n", FW_VERSION, BUILD_STAMP);

  if (bootMagic != BOOT_MAGIC) { bootMagic = BOOT_MAGIC; bootGuard = 0; }
  bootGuard++;
  Serial.printf("[guard] 本次启动计数 %u/%d\n", bootGuard, BOOT_GUARD_MAX);

  if (bootGuard >= BOOT_GUARD_MAX) {
    Serial.println("[guard] 连续异常重启，判定配置有害：清空 WiFi/雷达配置，强制进配置热点");
    prefs.begin("ceil65", false);
    prefs.remove("w_ssid");
    prefs.remove("w_pass");
    prefs.remove("r_rx");
    prefs.remove("r_tx");
    prefs.remove("r_baud");
    prefs.end();
    bootGuard = 0;
  }

  prefs.begin("ceil65", true);
  ceil65::safeCopy(cfg.host, sizeof(cfg.host), prefs.getString("host", "").c_str());
  cfg.port = prefs.getUShort("port", 1883);
  ceil65::safeCopy(cfg.user, sizeof(cfg.user), prefs.getString("user", "").c_str());
  ceil65::safeCopy(cfg.pass, sizeof(cfg.pass), prefs.getString("pass", "").c_str());
  ceil65::safeCopy(cfg.name, sizeof(cfg.name), prefs.getString("name", "ceil65").c_str());
  cfg.radarRx   = prefs.getUChar("r_rx", RADAR_RX);
  cfg.radarTx   = prefs.getUChar("r_tx", RADAR_TX);
  cfg.radarBaud = prefs.getULong("r_baud", RADAR_BAUD_DEFAULT);
  ceil65::safeCopy(cfg.wSsid, sizeof(cfg.wSsid), prefs.getString("w_ssid", WIFI_SSID).c_str());
  ceil65::safeCopy(cfg.wPass, sizeof(cfg.wPass), prefs.getString("w_pass", WIFI_PASS).c_str());
  prefs.end();

  // NVS 里的脏值一律回落到出厂默认，不能带着非法引脚/波特率去开串口
  if (!ceil65::baudAllowed(cfg.radarBaud)) {
    Serial.printf("[cfg] NVS 波特率 %lu 非法，回落 %lu\n",
                  (unsigned long)cfg.radarBaud, (unsigned long)RADAR_BAUD_DEFAULT);
    cfg.radarBaud = RADAR_BAUD_DEFAULT;
  }
  if (!ceil65::pinsCompatible(cfg.radarRx, cfg.radarTx)) {
    Serial.printf("[cfg] NVS 雷达引脚 rx=%u tx=%u 非法，回落 %d/%d\n",
                  cfg.radarRx, cfg.radarTx, RADAR_RX, RADAR_TX);
    cfg.radarRx = RADAR_RX;
    cfg.radarTx = RADAR_TX;
  }
  if (cfg.host[0]) Serial.printf("[cfg] mqtt %s:%u\n", cfg.host, cfg.port);
  else             Serial.println("[cfg] MQTT 未配置，浏览器打开 http://<ip>/config");

  ledcSetup(CH_COLD, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_COLD, CH_COLD);
  ledcSetup(CH_WARM, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_WARM, CH_WARM);
  applyLight();
  Serial.printf("[light] %dK bright=%d\n", kelvin, bright);

  analogSetPinAttenuation(PIN_MAINS, ADC_11db);

  // 雷达放在 WiFi 之后初始化：wifiConnect() 最长阻塞 25s，
  // 提前 init 会让 #get al 的 509 字节回包在 256B 环形缓冲里直接溢出。
  wifiConnect();
  radarBegin();
  radarInit();

  if (!apMode) {
    MDNS.begin(cfg.name);
    ArduinoOTA.setHostname(cfg.name);
    ArduinoOTA.onStart([]() { Serial.println("[ota] begin"); });
    ArduinoOTA.onEnd([]() { Serial.println("[ota] end"); });
    ArduinoOTA.onError([](ota_error_t e) { Serial.printf("[ota] err %d\n", e); });
    ArduinoOTA.begin();
  } else {
    Serial.println("[net] OTA/mDNS 在配置模式下不可用，先用网页 /config 配好 WiFi");
  }

  mqtt.setServer(cfg.host, cfg.port);
  mqtt.setBufferSize(1024);
  mqtt.setCallback(onMqtt);

  setupWeb();
  if (apMode) {
    Serial.printf("[net] http://%s/  /config  /update\n", WiFi.softAPIP().toString().c_str());
  } else {
    Serial.printf("[net] http://%s/  /config  /update  OTA+mDNS 名 %s\n",
                  WiFi.localIP().toString().c_str(), cfg.name);
  }
}

// 自检通过 → 确认新固件。在此之前任何复位都会让 bootloader 回滚。
void otaConfirmIfReady() {
  const esp_partition_t *run = esp_ota_get_running_partition();
  if (!run) { Serial.println("[ota] 取运行分区失败"); return; }

  esp_ota_img_states_t st;
  if (esp_ota_get_state_partition(run, &st) != ESP_OK) {
    Serial.println("[ota] 取分区状态失败");
    return;
  }
  if (st == ESP_OTA_IMG_PENDING_VERIFY) {
    esp_err_t e = esp_ota_mark_app_valid_cancel_rollback();
    Serial.printf("[ota] 新固件自检通过，已确认 err=%d，此后不再回滚\n", (int)e);
  } else {
    Serial.printf("[ota] 运行分区状态=%d，无需确认\n", (int)st);
  }
}

// ------------------------------------------------------------------ loop
void loop() {
  ArduinoOTA.handle();
  web.handleClient();
  if (apMode) dns.processNextRequest();

  if (!apMode && WiFi.status() != WL_CONNECTED) {
    static unsigned long lastWifi = 0;
    if (millis() - lastWifi > 15000) { lastWifi = millis(); WiFi.reconnect(); }
  }

  mqttEnsure();
  if (mqtt.connected()) mqtt.loop();

  radarPoll();
  mainsTick();                     // 每 loop 只采一点，不再阻塞 170ms

  // 自检窗口：跑满 OTA_CONFIRM_MS 才确认新固件；在此之前复位/断电都会回滚到旧固件
  static bool otaConfirmed = false;
  if (!otaConfirmed && millis() > OTA_CONFIRM_MS) {
    otaConfirmed = true;
    otaConfirmIfReady();
  }

  // 稳定跑满 30 秒才认定启动成功，把重启计数清零
  static bool guardCleared = false;
  if (!guardCleared && millis() > 30000) {
    bootGuard = 0;
    guardCleared = true;
    Serial.println("[guard] 启动稳定，重启计数已清零");
  }

  static unsigned long lastPubMs = 0;
  if (millis() - lastPubMs > 3000) {
    lastPubMs = millis();
    if (mqtt.connected()) {
      mqtt.publish(topic("rssi").c_str(), String(WiFi.RSSI()).c_str(), true);
      mqtt.publish(topic("uptime").c_str(), String(millis() / 1000).c_str(), true);
      mqtt.publish(topic("radar/bytes").c_str(), String(radarBytes).c_str(), true);
      bool act = (radarLastRxMs && (millis() - radarLastRxMs < 60000));
      mqtt.publish(topic("radar/active").c_str(), act ? "ON" : "OFF", true);
    }
  }

  if (millis() - lastRadarPokeMs > 30000) {
    lastRadarPokeMs = millis();
    radarSend("#get al");
  }
}
