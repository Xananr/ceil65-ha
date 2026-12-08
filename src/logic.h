/*
 * ceil65 纯逻辑层
 *
 * 只依赖 libc，不碰 Arduino / ESP-IDF。
 * 目的：main.cpp 与 test/test_logic.cpp 共用同一份实现，
 *       让主机上的单测真正验证固件在跑的那段代码，而不是一份副本。
 *
 * 本文件当前保持与 1.0.0 固件逐字等价（含已知缺陷），
 * 修复也必须落在这里，测试才能守住回归。
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>

namespace ceil65 {

// ---------------------------------------------------------------- 引脚约束
// 与 main.cpp 的引脚分配保持一致
constexpr int PIN_MAINS  = 1;
constexpr int PIN_COLD   = 4;
constexpr int PIN_WARM   = 5;
constexpr int PIN_USB_DM = 20;
constexpr int PIN_USB_DP = 21;
constexpr int PIN_MAX    = 21;

// ESP32-C3 (QFN32 / WROOM-02)：GPIO11 = VDD_SPI，GPIO12..17 = 内部 SPI flash 总线。
// 这两段不是可用 IO，配成 UART 会立刻访问冲突并复位。
constexpr int PIN_FLASH_LO = 11;
constexpr int PIN_FLASH_HI = 17;

constexpr int TX_NONE = 255;

// 1.0.0 现状（保留以便测试复现）：只挡了市电/PWM/USB
inline bool pinAllowedLegacy(int p) {
  if (p < 0 || p > PIN_MAX) return false;
  if (p == PIN_MAINS || p == PIN_COLD || p == PIN_WARM) return false;
  if (p == PIN_USB_DM || p == PIN_USB_DP) return false;
  return true;
}

// 修复版：额外封死 VDD_SPI 与内部 flash 总线
inline bool pinAllowed(int p) {
  if (!pinAllowedLegacy(p)) return false;
  if (p >= PIN_FLASH_LO && p <= PIN_FLASH_HI) return false;
  return true;
}

// RX/TX 组合校验：1.0.0 缺这一层，允许 rx==tx
inline bool pinsCompatibleLegacy(int rx, int tx) {
  if (!pinAllowedLegacy(rx)) return false;
  if (tx < 200 && !pinAllowedLegacy(tx)) return false;
  return true;
}

inline bool pinsCompatible(int rx, int tx) {
  if (!pinAllowed(rx)) return false;
  if (tx < 200 && !pinAllowed(tx)) return false;
  if (tx < 200 && rx == tx) return false;   // 同一脚既收又发，物理上冲突
  return true;
}

// ---------------------------------------------------------------- 波特率
constexpr uint32_t BAUDS[] = {9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600};

inline bool baudAllowed(uint32_t b) {
  for (uint32_t x : BAUDS) if (x == b) return true;
  return false;
}

// ---------------------------------------------------------------- 双色温
constexpr int CCT_MIN = 2700;
constexpr int CCT_MAX = 6500;
constexpr int PWM_MAX = 1023;

inline void duty(int kelvin, int bright, bool on, int *cold, int *warm) {
  int b = on ? bright : 0;
  if (b < 0) b = 0;
  if (b > 255) b = 255;
  int k = kelvin;
  if (k < CCT_MIN) k = CCT_MIN;
  if (k > CCT_MAX) k = CCT_MAX;

  float t = (float)(k - CCT_MIN) / (float)(CCT_MAX - CCT_MIN);
  float f = b / 255.0f;
  *cold = (int)(f * t * PWM_MAX + 0.5f);
  *warm = (int)(f * (1.0f - t) * PWM_MAX + 0.5f);
}

// ---------------------------------------------------------------- 市电判定
struct Mains {
  int   ripple;
  float hz;
  bool  freqValid;
  bool  present;
};

// v: 采样序列(mV)，n: 点数，dt_us: 相邻点间隔(实测)，prevPresent: 上一轮结果
inline Mains evalMains(const uint16_t *v, int n, float dt_us, bool prevPresent,
                       int onThr, int offThr) {
  Mains m = {0, 0.0f, false, false};
  if (!v || n < 8) return m;

  uint16_t mn = 0xFFFF, mx = 0;
  uint32_t sum = 0;
  for (int i = 0; i < n; i++) {
    if (v[i] < mn) mn = v[i];
    if (v[i] > mx) mx = v[i];
    sum += v[i];
  }
  int mean = (int)(sum / (uint32_t)n);
  int ripple = (int)mx - (int)mn;
  int hyst = ripple / 4;
  if (hyst < 8) hyst = 8;

  bool above = (v[0] > mean + hyst);
  int nUp = 0, firstIdx = -1, lastIdx = -1;
  for (int i = 1; i < n; i++) {
    int x = v[i];
    if (!above && x > mean + hyst) {
      above = true;
      if (firstIdx < 0) firstIdx = i;
      lastIdx = i;
      nUp++;
    } else if (above && x < mean - hyst) {
      above = false;
    }
  }

  float hz = 0.0f;
  if (nUp >= 2 && lastIdx > firstIdx && dt_us > 0.0f) {
    float span_s = (float)(lastIdx - firstIdx) * dt_us / 1000000.0f;
    if (span_s > 0.01f) hz = (float)(nUp - 1) / span_s;
  }

  m.ripple    = ripple;
  m.hz        = hz;
  m.freqValid = (hz > 40.0f && hz < 60.0f);

  if (prevPresent) m.present = (ripple >= offThr);
  else             m.present = (ripple >= onThr) && m.freqValid;
  return m;
}

// 时间戳版：采样被拆到多次 loop，点间隔不再严格相等，必须用实测时间戳算频率
inline Mains evalMainsT(const uint16_t *v, const uint32_t *t_us, int n,
                        bool prevPresent, int onThr, int offThr) {
  Mains m = {0, 0.0f, false, false};
  if (!v || !t_us || n < 8) return m;

  uint16_t mn = 0xFFFF, mx = 0;
  uint32_t sum = 0;
  for (int i = 0; i < n; i++) {
    if (v[i] < mn) mn = v[i];
    if (v[i] > mx) mx = v[i];
    sum += v[i];
  }
  int mean = (int)(sum / (uint32_t)n);
  int ripple = (int)mx - (int)mn;
  int hyst = ripple / 4;
  if (hyst < 8) hyst = 8;

  bool above = (v[0] > mean + hyst);
  int nUp = 0, firstIdx = -1, lastIdx = -1;
  for (int i = 1; i < n; i++) {
    int x = v[i];
    if (!above && x > mean + hyst) {
      above = true;
      if (firstIdx < 0) firstIdx = i;
      lastIdx = i;
      nUp++;
    } else if (above && x < mean - hyst) {
      above = false;
    }
  }

  float hz = 0.0f;
  if (nUp >= 2 && lastIdx > firstIdx) {
    uint32_t span_us = t_us[lastIdx] - t_us[firstIdx];   // 无符号差，天然抗回绕
    if (span_us > 10000) hz = (float)(nUp - 1) * 1000000.0f / (float)span_us;
  }

  m.ripple    = ripple;
  m.hz        = hz;
  m.freqValid = (hz > 40.0f && hz < 60.0f);

  if (prevPresent) m.present = (ripple >= offThr);
  else             m.present = (ripple >= onThr) && m.freqValid;
  return m;
}

// ---------------------------------------------------------------- 雷达行读取
struct LineReader {
  enum { CAP = 96 };
  char buf[CAP];
  int  len;

  LineReader() : len(0) {}
  void reset() { len = 0; }

  // 喂一个字节；产出一整行时返回 true 并写入 out（不可打印字节替换为 '.'，去掉行尾 \r）
  bool feed(int c, char *out, size_t outN) {
    if (c == '\n') {
      if (len > 0 && buf[len - 1] == '\r') len--;
      buf[len] = 0;
      for (int i = 0; i < len; i++)
        if ((uint8_t)buf[i] < 0x20 || (uint8_t)buf[i] > 0x7e) buf[i] = '.';
      bool had = (len > 0);
      if (had && out && outN) {
        size_t k = (size_t)len < outN - 1 ? (size_t)len : outN - 1;
        memcpy(out, buf, k);
        out[k] = 0;
      }
      len = 0;
      return had;
    }
    if (len < CAP - 1) buf[len++] = (char)c;
    return false;
  }
};

// ---------------------------------------------------------------- MQTT light/set 解析
struct LightCmd {
  bool hasState;
  bool on;
  bool hasBri;
  int  bri;
  bool hasKelvin;
  int  kelvin;

  LightCmd() : hasState(false), on(false), hasBri(false), bri(0),
               hasKelvin(false), kelvin(0) {}
};

// 1.0.0 现状：strstr 子串匹配 + atoi，无字段边界
inline LightCmd parseLightLegacy(const char *s) {
  LightCmd c;
  if (!s) return c;
  const char *v;

  if ((v = strstr(s, "\"state\""))) {
    if (strstr(v, "OFF"))      { c.hasState = true; c.on = false; }
    else if (strstr(v, "ON"))  { c.hasState = true; c.on = true; }
  }
  if ((v = strstr(s, "\"brightness\""))) {
    const char *p = strchr(v, ':');
    if (p) { int b = atoi(p + 1); if (b >= 0 && b <= 255) { c.hasBri = true; c.bri = b; } }
  }
  if ((v = strstr(s, "\"color_temp_kelvin\""))) {
    const char *p = strchr(v, ':');
    if (p) { int k = atoi(p + 1); if (k >= CCT_MIN && k <= CCT_MAX) { c.hasKelvin = true; c.kelvin = k; } }
  }
  return c;
}

// 严格版：state 只认完整字符串值；数值字段要求以 , } 或空白收尾
inline int jsonIntField(const char *s, const char *key, bool *ok) {
  *ok = false;
  if (!s || !key) return 0;
  const char *v = strstr(s, key);
  if (!v) return 0;
  const char *p = strchr(v, ':');
  if (!p) return 0;
  p++;
  while (*p == ' ') p++;
  if (*p != '-' && (*p < '0' || *p > '9')) return 0;
  char *end = nullptr;
  long x = strtol(p, &end, 10);
  if (end == p) return 0;
  while (*end == ' ') end++;
  if (*end != ',' && *end != '}' && *end != 0) return 0;   // 挡掉 12abc 这类脏值
  *ok = true;
  return (int)x;
}

inline LightCmd parseLight(const char *s) {
  LightCmd c;
  if (!s) return c;

  const char *v = strstr(s, "\"state\"");
  if (v) {
    const char *p = strchr(v, ':');
    if (p) {
      p++;
      while (*p == ' ') p++;
      if (*p == '"') {
        p++;
        if (!strncmp(p, "ON\"", 3))       { c.hasState = true; c.on = true; }
        else if (!strncmp(p, "OFF\"", 4)) { c.hasState = true; c.on = false; }
      }
    }
  }

  bool ok = false;
  int b = jsonIntField(s, "\"brightness\"", &ok);
  if (ok && b >= 0 && b <= 255) { c.hasBri = true; c.bri = b; }

  int k = jsonIntField(s, "\"color_temp_kelvin\"", &ok);
  if (ok && k >= CCT_MIN && k <= CCT_MAX) { c.hasKelvin = true; c.kelvin = k; }

  return c;
}

// ---------------------------------------------------------------- 安全字符串拷贝
// 1.0.0 用的是 strncpy(dst, src, n-1)，src 超长时 dst[n-1] 保持旧值 → 可能无终止符
inline void safeCopy(char *dst, size_t n, const char *src) {
  if (!n) return;
  if (!src) { dst[0] = 0; return; }
  strncpy(dst, src, n - 1);
  dst[n - 1] = 0;
}

}  // namespace ceil65
