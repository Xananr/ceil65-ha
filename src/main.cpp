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

// 出厂默认 WiFi 是可选的：有 secrets.h 就用里面的，没有就首次开机进配置热点
#if __has_include("secrets.h")
  #include "secrets.h"
#else
  #define WIFI_SSID  ""
  #define WIFI_PASS  ""
#endif

#define FW_VERSION "1.0.0"
#define AP_SSID    "ceil65-setup"

// ------------------------------------------------------------------ 引脚
static const int PIN_COLD = 4;
static const int PIN_WARM = 5;
static const int PIN_MAINS = 1;
#define RADAR_RX 0
#define RADAR_TX 3
#define RADAR_TX_NONE 255
 
// 雷达 UART 引脚/波特率在运行时可变（HA 里配置），以下是出厂默认值。
// 不能占用的引脚：1(市电采样)、4/5(冷/暖 PWM)、20/21(USB)，改到这些会被拒绝。
static const uint32_t RADAR_BAUDS[] = {9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600};

// ------------------------------------------------------------------ PWM
static const int CH_COLD = 0;
static const int CH_WARM = 1;
static const int PWM_FREQ = 1000;
static const int PWM_BITS = 10;
static const int PWM_MAX = (1 << PWM_BITS) - 1;
static const int CCT_MIN = 2700;
static const int CCT_MAX = 6500;

// ------------------------------------------------------------------ 市电
static const int MAINS_N = 200;        // 200 点 @ ~1ms = 200ms 窗口，约 10 个市电周期
static const int MAINS_RIPPLE_ON = 40; // mV 峰峰值，高于此认为有市电（可用 HA 里的纹波实体校正）
static const int MAINS_RIPPLE_OFF = 20;// mV 迟滞下阈，防抖
uint16_t sampBuf[MAINS_N];

// ------------------------------------------------------------------ 运行时状态
bool  lightOn = true;
int   bright = 180;        // 0..255
int   kelvin = 4000;
bool  mainsPresent = false;
float mainsHz = 0.0f;
int   mainsRipple = 0;

unsigned long lastMainsMs = 0;
unsigned long lastRadarPokeMs = 0;
unsigned long radarBytes = 0;
unsigned long radarLastRxMs = 0;
char  radarLine[96];
int   radarLineLen = 0;
char  radarLast[96] = "";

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
           "\"avty_t\":\"ceil65/avail\",\"min\":0,\"max\":21,\"step\":1,\"mode\":\"box\","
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
  int b = lightOn ? bright : 0;
  float t = (float)(kelvin - CCT_MIN) / (float)(CCT_MAX - CCT_MIN);
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  float f = b / 255.0f;
  pwmWrite(CH_COLD, (int)(f * t * PWM_MAX + 0.5f));
  pwmWrite(CH_WARM, (int)(f * (1 - t) * PWM_MAX + 0.5f));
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
void sampleMains() {
  unsigned long t0 = micros();
  for (int i = 0; i < MAINS_N; i++) {
    sampBuf[i] = (uint16_t)analogReadMilliVolts(PIN_MAINS);
    delayMicroseconds(850);
  }
  unsigned long t1 = micros();
  float dt_us = (float)(t1 - t0) / (float)(MAINS_N - 1);

  uint16_t mn = 65535, mx = 0;
  uint32_t sum = 0;
  for (int i = 0; i < MAINS_N; i++) {
    uint16_t v = sampBuf[i];
    if (v < mn) mn = v;
    if (v > mx) mx = v;
    sum += v;
  }
  int mean = (int)(sum / MAINS_N);
  int ripple = (int)mx - (int)mn;
  int hyst = ripple / 4;
  if (hyst < 8) hyst = 8;

  bool above = (sampBuf[0] > mean + hyst);
  int nUp = 0, firstIdx = -1, lastIdx = -1;
  for (int i = 1; i < MAINS_N; i++) {
    int v = sampBuf[i];
    if (!above && v > mean + hyst) {
      above = true;
      if (firstIdx < 0) firstIdx = i;
      lastIdx = i;
      nUp++;
    } else if (above && v < mean - hyst) {
      above = false;
    }
  }
  float hz = 0.0f;
  if (nUp >= 2 && lastIdx > firstIdx) {
    float span_s = (float)(lastIdx - firstIdx) * dt_us / 1000000.0f;
    if (span_s > 0.01f) hz = (float)(nUp - 1) / span_s;
  }

  mainsRipple = ripple;

  bool nowPresent;
  if (mainsPresent) nowPresent = (ripple >= MAINS_RIPPLE_OFF);
  else              nowPresent = (ripple >= MAINS_RIPPLE_ON) && (hz > 40.0f) && (hz < 60.0f);
  mainsHz = nowPresent ? hz : 0.0f;

  if (nowPresent != mainsPresent) {
    mainsPresent = nowPresent;
    Serial.printf("[mains] %s ripple=%dmV hz=%.2f\n", mainsPresent ? "ON" : "OFF", ripple, hz);
    if (mqtt.connected())
      mqtt.publish(topic("mains/state").c_str(), mainsPresent ? "ON" : "OFF", true);
  }

  if (mqtt.connected()) {
    char j[96];
    snprintf(j, sizeof(j), "{\"hz\":%.2f,\"mv\":%d}", hz, ripple);
    mqtt.publish(topic("mains/freq").c_str(), j, true);
  }
}

// ------------------------------------------------------------------ 雷达
void radarSend(const char *cmd) {
  if (cfg.radarTx >= 200) return;   // 发送被禁用
  Radar.print(cmd);
  Radar.print("\r\n");
}

bool radarPinAllowed(int p) {
  if (p < 0 || p > 21) return false;
  if (p == PIN_MAINS || p == PIN_COLD || p == PIN_WARM) return false;
  if (p == 20 || p == 21) return false;   // USB
  return true;
}

void radarBegin() {
  Radar.end();
  delay(20);
  int tx = (cfg.radarTx >= 200) ? -1 : (int)cfg.radarTx;
  Radar.begin(cfg.radarBaud, SERIAL_8N1, cfg.radarRx, tx);
  delay(30);
  while (Radar.available()) Radar.read();
  radarLineLen = 0;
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
    if (c == '\n') {
      radarLine[radarLineLen] = 0;
      if (radarLineLen > 0 && radarLine[radarLineLen - 1] == '\r') radarLine[--radarLineLen] = 0;
      for (int i = 0; i < radarLineLen; i++)
        if ((uint8_t)radarLine[i] < 0x20 || (uint8_t)radarLine[i] > 0x7e) radarLine[i] = '.';
      if (radarLineLen > 0) {
        strncpy(radarLast, radarLine, sizeof(radarLast) - 1);
        Serial.printf("[radar] %s\n", radarLast);
        if (mqtt.connected()) mqtt.publish(topic("radar/line").c_str(), radarLast, true);
      }
      radarLineLen = 0;
    } else if (radarLineLen < (int)sizeof(radarLine) - 1) {
      radarLine[radarLineLen++] = (char)c;
    }
  }
}

// ------------------------------------------------------------------ MQTT
void publishRadarCfg() {
  if (!mqtt.connected()) return;
  mqtt.publish(topic("radar/rx").c_str(), String(cfg.radarRx).c_str(), true);
  mqtt.publish(topic("radar/tx").c_str(),
               String(cfg.radarTx >= 200 ? RADAR_TX : cfg.radarTx).c_str(), true);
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
  char s[80];
  unsigned int n = len < sizeof(s) - 1 ? len : sizeof(s) - 1;
  memcpy(s, p, n);
  s[n] = 0;
  String tp(t);

  if (tp == "ceil65/light/set") {
    const char *v;
    if ((v = strstr(s, "\"state\""))) {
      if (strstr(v, "OFF")) lightOn = false;
      else if (strstr(v, "ON")) lightOn = true;
    }
    if ((v = strstr(s, "\"brightness\""))) {
      const char *c = strchr(v, ':');
      if (c) { int b = atoi(c + 1); if (b >= 0 && b <= 255) bright = b; }
    }
    if ((v = strstr(s, "\"color_temp_kelvin\""))) {
      const char *c = strchr(v, ':');
      if (c) { int k = atoi(c + 1); if (k >= CCT_MIN && k <= CCT_MAX) kelvin = k; }
    }
    applyLight();
    publishLightState();
    return;
  }

  if (tp == "ceil65/radar/rx/set") {
    int pin = atoi(s);
    if (radarPinAllowed(pin)) {
      cfg.radarRx = (uint8_t)pin;
      saveRadarCfg(); radarBegin(); radarInit(); publishRadarCfg();
      Serial.printf("[radar] RX -> %d\n", pin);
    } else {
      Serial.printf("[radar] RX %d 被拒绝（占用或越界）\n", pin);
      publishRadarCfg();
    }
    return;
  }

  if (tp == "ceil65/radar/tx/set") {
    int pin = atoi(s);
    if (pin == RADAR_TX_NONE) {
      cfg.radarTx = RADAR_TX_NONE;
      saveRadarCfg(); radarBegin(); publishRadarCfg();
      Serial.println("[radar] TX 已禁用");
    } else if (radarPinAllowed(pin)) {
      cfg.radarTx = (uint8_t)pin;
      saveRadarCfg(); radarBegin(); radarInit(); publishRadarCfg();
      Serial.printf("[radar] TX -> %d\n", pin);
    } else {
      Serial.printf("[radar] TX %d 被拒绝（占用或越界）\n", pin);
      publishRadarCfg();
    }
    return;
  }

  if (tp == "ceil65/radar/baud/set") {
    uint32_t b = (uint32_t)strtoul(s, nullptr, 10);
    bool okBaud = false;
    for (uint32_t x : RADAR_BAUDS) if (x == b) okBaud = true;
    if (okBaud) {
      cfg.radarBaud = b;
      saveRadarCfg(); radarBegin(); radarInit(); publishRadarCfg();
      Serial.printf("[radar] baud -> %lu\n", (unsigned long)b);
    } else {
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
  h += "<p>固件 " + String(FW_VERSION) + "</p>";
  h += "<p>灯：" + String(lightOn ? "开" : "关") + " / 亮度 " + String(bright) +
       " / " + String(kelvin) + "K</p>";
  h += "<p>市电：" + String(mainsPresent ? "有" : "无") + " / " + String(mainsHz, 2) +
       " Hz / 纹波 " + String(mainsRipple) + " mV</p>";
  h += "<p>雷达 UART：RX=" + String(cfg.radarRx) + " TX=" +
       String(cfg.radarTx >= 200 ? -1 : (int)cfg.radarTx) + " @ " +
       String(cfg.radarBaud) + "</p>";
  h += "<p>雷达字节：" + String(radarBytes) + "<br>最后一行：" + String(radarLast) + "</p>";
  h += "<p><a href='/on'>开灯</a> · <a href='/off'>关灯</a> · <a href='/config'>MQTT 配置</a>"
       " · <a href='/update'>固件升级</a></p>";
  web.send(200, "text/html; charset=utf-8", h);
}

void sendConfigPage() {
  String h = "<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'>";
  h += "<style>body{font-family:-apple-system,sans-serif;max-width:520px;margin:24px auto;padding:0 16px}"
       "label{display:block;margin:10px 0 4px}input{width:100%;padding:6px;box-sizing:border-box}</style>";
  h += "<h2>配置</h2><form method=POST action='/config'>";
  h += "<h3>WiFi</h3>";
  h += "<label>SSID</label><input name=wssid value='" + String(cfg.wSsid) + "'>";
  h += "<label>密码（留空=不改）</label><input name=wpass type=password value=''>";
  h += "<h3>MQTT</h3>";
  h += "<label>Broker 地址</label><input name=host value='" + String(cfg.host) + "' placeholder='192.168.x.x'>";
  h += "<label>端口</label><input name=port value='" + String(cfg.port) + "'>";
  h += "<label>用户名（可空）</label><input name=user value='" + String(cfg.user) + "'>";
  h += "<label>密码（可空）</label><input name=pass type=password value='" + String(cfg.pass) + "'>";
  h += "<label>设备名</label><input name=name value='" + String(cfg.name) + "'>";
  h += "<label>雷达 RX 引脚（0-21）</label><input name=rrx value='" + String(cfg.radarRx) + "'>";
  h += "<label>雷达 TX 引脚（0-21，255=不发）</label><input name=rtx value='" +
       String(cfg.radarTx) + "'>";
  h += "<label>雷达波特率</label><input name=rbaud value='" + String(cfg.radarBaud) + "'>";
  h += "<p><button type=submit>保存并重启</button></p></form><p><a href='/'>返回</a></p>";
  web.send(200, "text/html; charset=utf-8", h);
}

void setupWeb() {
  web.on("/", sendStatus);
  web.on("/config", HTTP_GET, sendConfigPage);
  web.on("/config", HTTP_POST, []() {
    strncpy(cfg.host, web.arg("host").c_str(), sizeof(cfg.host) - 1);
    int p = web.arg("port").toInt();
    cfg.port = (p > 0 && p < 65536) ? (uint16_t)p : 1883;
    strncpy(cfg.user, web.arg("user").c_str(), sizeof(cfg.user) - 1);
    strncpy(cfg.pass, web.arg("pass").c_str(), sizeof(cfg.pass) - 1);
    String nm = web.arg("name");
    if (nm.length()) strncpy(cfg.name, nm.c_str(), sizeof(cfg.name) - 1);

    int rrx = web.arg("rrx").toInt();
    int rtx = web.arg("rtx").toInt();
    uint32_t rb = (uint32_t)web.arg("rbaud").toInt();
    if (radarPinAllowed(rrx)) cfg.radarRx = (uint8_t)rrx;
    if (rtx == RADAR_TX_NONE || radarPinAllowed(rtx)) cfg.radarTx = (uint8_t)rtx;
    for (uint32_t x : RADAR_BAUDS) if (x == rb) cfg.radarBaud = rb;

    String wssid = web.arg("wssid");
    String wpass = web.arg("wpass");
    if (wssid.length()) strncpy(cfg.wSsid, wssid.c_str(), sizeof(cfg.wSsid) - 1);
    if (wpass.length()) strncpy(cfg.wPass, wpass.c_str(), sizeof(cfg.wPass) - 1);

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
    web.send(200, "text/plain; charset=utf-8", ok ? "升级成功，重启中" : "升级失败");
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
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.printf("\n=== ceil65 HA firmware %s ===\n", FW_VERSION);

  prefs.begin("ceil65", true);
  strncpy(cfg.host, prefs.getString("host", "").c_str(), sizeof(cfg.host) - 1);
  cfg.port = prefs.getUShort("port", 1883);
  strncpy(cfg.user, prefs.getString("user", "").c_str(), sizeof(cfg.user) - 1);
  strncpy(cfg.pass, prefs.getString("pass", "").c_str(), sizeof(cfg.pass) - 1);
  strncpy(cfg.name, prefs.getString("name", "ceil65").c_str(), sizeof(cfg.name) - 1);
  cfg.radarRx   = prefs.getUChar("r_rx", RADAR_RX);
  cfg.radarTx   = prefs.getUChar("r_tx", RADAR_TX);
  cfg.radarBaud = prefs.getULong("r_baud", 115200);
  strncpy(cfg.wSsid, prefs.getString("w_ssid", WIFI_SSID).c_str(), sizeof(cfg.wSsid) - 1);
  strncpy(cfg.wPass, prefs.getString("w_pass", WIFI_PASS).c_str(), sizeof(cfg.wPass) - 1);
  prefs.end();
  if (!radarPinAllowed(cfg.radarRx)) cfg.radarRx = RADAR_RX;
  if (cfg.radarTx < 200 && !radarPinAllowed(cfg.radarTx)) cfg.radarTx = RADAR_TX_NONE;
  if (cfg.host[0]) Serial.printf("[cfg] mqtt %s:%u\n", cfg.host, cfg.port);
  else             Serial.println("[cfg] MQTT 未配置，浏览器打开 http://<ip>/config");

  ledcSetup(CH_COLD, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_COLD, CH_COLD);
  ledcSetup(CH_WARM, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_WARM, CH_WARM);
  applyLight();
  Serial.printf("[light] %dK bright=%d\n", kelvin, bright);

  analogSetPinAttenuation(PIN_MAINS, ADC_11db);

  radarBegin();
  radarInit();

  wifiConnect();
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

  if (millis() - lastMainsMs > 3000) {
    lastMainsMs = millis();
    sampleMains();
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
