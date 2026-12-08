/*
 * ceil65 兜底 / 对抗性测试（主机运行，不依赖硬件）
 *
 * 编译：g++ -std=c++17 -O1 -Wall -Wextra -o /tmp/t_logic test_logic.cpp
 * 运行：/tmp/t_logic
 *
 * 说明：
 *  - "*Legacy" 系列 = 固件 1.0.0 的现行行为，用来说明缺陷真实存在；
 *  - 同名无后缀 = 修复版，用来证明修完之后兜得住。
 *  - 测试只覆盖纯逻辑；时序类（阻塞、WDT、OTA 中断）在报告里单独列。
 */
#include "../src/logic.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace ceil65;

static int gPass = 0, gFail = 0;
static std::vector<std::string> gFailNames;

#define CHECK(cond, fmt, ...)                                  \
  do {                                                         \
    if (cond) { gPass++; }                                     \
    else {                                                     \
      gFail++;                                                 \
      gFailNames.push_back(std::string(#cond));                \
      printf("  FAIL  %-46s | " fmt "\n", #cond, ##__VA_ARGS__); \
    }                                                          \
  } while (0)

static void title(const char *t) { printf("\n== %s ==\n", t); }

// 生成一段正弦采样：mean + amp*sin(2pi*f*t)
static void genSine(uint16_t *v, int n, float dt_us, float hz, int mean, int amp) {
  for (int i = 0; i < n; i++) {
    double t = (double)i * dt_us * 1e-6;
    double x = mean + amp * sin(2.0 * M_PI * (double)hz * t);
    if (x < 0) x = 0;
    if (x > 65535) x = 65535;
    v[i] = (uint16_t)(x + 0.5);
  }
}

int main() {
  const float DT = 850.0f;          // 与固件 delayMicroseconds(850) 一致
  const int   N  = 200;             // MAINS_N

  // ------------------------------------------------------------------ T1 引脚白名单
  title("T1 引脚白名单（变砖风险）");
  {
    // ESP32-C3 内部 SPI flash / VDD_SPI：12-17 与 11 绝不可用
    const int flashPins[] = {11, 12, 13, 14, 15, 16, 17};
    for (int p : flashPins) {
      CHECK(pinAllowedLegacy(p) == false, "legacy 放行 GPIO%d —— 会导致 flash 访问冲突", p);
      CHECK(pinAllowed(p) == false, "修复版仍放行 GPIO%d", p);
    }
    // 已占用
    const int usedPins[] = {1, 4, 5, 20, 21};
    for (int p : usedPins) {
      CHECK(pinAllowedLegacy(p) == false, "legacy 放行已占用 GPIO%d", p);
      CHECK(pinAllowed(p) == false, "修复版放行已占用 GPIO%d", p);
    }
    // 合法
    const int okPins[] = {0, 2, 3, 6, 7, 8, 9, 10, 18, 19};
    for (int p : okPins) {
      CHECK(pinAllowed(p) == true, "修复版误拒合法 GPIO%d", p);
    }
    // 越界
    const int badPins[] = {-1, 22, 100, 255};
    for (int p : badPins) {
      CHECK(pinAllowed(p) == false, "越界值 %d 被放行", p);
    }
  }

  // ------------------------------------------------------------------ T2 RX/TX 同脚
  title("T2 RX 与 TX 不可同脚");
  {
    CHECK(pinsCompatibleLegacy(3, 3) == true, "legacy 居然拦住了 rx==tx（预期放行）");
    CHECK(pinsCompatible(3, 3) == false, "修复版仍允许 rx==tx=3");
    CHECK(pinsCompatible(0, 3) == true, "修复版误拒合法组合 0/3");
    CHECK(pinsCompatible(0, TX_NONE) == true, "修复版误拒「只收不发」");
    CHECK(pinsCompatible(0, 12) == false, "修复版放行 flash 引脚作 TX");
    // 用户手滑把 TX 设成和 RX 一样，且 RX 已是 0
    CHECK(pinsCompatible(0, 0) == false, "修复版仍允许 rx==tx=0");
  }

  // ------------------------------------------------------------------ T3 波特率
  title("T3 波特率白名单");
  {
    CHECK(baudAllowed(115200) == true, "115200 应允许");
    CHECK(baudAllowed(9600) == true, "9600 应允许");
    CHECK(baudAllowed(0) == false, "0 应拒绝（NVS 脏值）");
    CHECK(baudAllowed(12345) == false, "12345 应拒绝");
    CHECK(baudAllowed(4294967295u) == false, "0xFFFFFFFF 应拒绝");
  }

  // ------------------------------------------------------------------ T4 双色温映射
  title("T4 双色温映射");
  {
    int c = -1, w = -1;
    duty(2700, 255, true, &c, &w);
    CHECK(c == 0 && w == PWM_MAX, "2700K 全亮应为纯暖：cold=%d warm=%d", c, w);

    duty(6500, 255, true, &c, &w);
    CHECK(c == PWM_MAX && w == 0, "6500K 全亮应为纯冷：cold=%d warm=%d", c, w);

    duty(4600, 255, true, &c, &w);
    CHECK(std::abs(c - 511) <= 2 && std::abs(w - 512) <= 2, "中点应各半：cold=%d warm=%d", c, w);

    duty(4000, 255, false, &c, &w);
    CHECK(c == 0 && w == 0, "关灯应双 0：cold=%d warm=%d", c, w);

    duty(4000, 0, true, &c, &w);
    CHECK(c == 0 && w == 0, "亮度 0 应双 0");

    // NVS 脏值 / 越界输入不能崩
    duty(-9999, 255, true, &c, &w);
    CHECK(c == 0 && w == PWM_MAX, "低于下限应 clamp 到 2700K：cold=%d warm=%d", c, w);
    duty(99999, 255, true, &c, &w);
    CHECK(c == PWM_MAX && w == 0, "高于上限应 clamp 到 6500K：cold=%d warm=%d", c, w);
    duty(4000, 9999, true, &c, &w);
    CHECK(c <= PWM_MAX && w <= PWM_MAX, "亮度越界应被夹住：cold=%d warm=%d", c, w);

    // 全色温扫一遍，任一路都不得越界，且总和不超过满量程
    bool allOk = true;
    for (int k = CCT_MIN; k <= CCT_MAX; k += 100) {
      for (int b = 0; b <= 255; b += 15) {
        duty(k, b, true, &c, &w);
        if (c < 0 || w < 0 || c > PWM_MAX || w > PWM_MAX) allOk = false;
        if (c + w > PWM_MAX + 4) allOk = false;   // +4 容差（两路各自四舍五入）
      }
    }
    CHECK(allOk, "色温/亮度全扫存在越界或总占空比超标");
  }

  // ------------------------------------------------------------------ T5 市电判定
  title("T5 市电判定");
  {
    uint16_t buf[N];

    // (a) 完全断电：全 0
    memset(buf, 0, sizeof(buf));
    Mains m = evalMains(buf, N, DT, false, 40, 20);
    CHECK(m.present == false, "全 0 缓冲误报有市电");
    CHECK(m.hz == 0.0f, "全 0 缓冲算出 hz=%.2f", m.hz);

    // (b) 正常 50Hz，600mV 幅度
    genSine(buf, N, DT, 50.0f, 1200, 600);
    m = evalMains(buf, N, DT, false, 40, 20);
    CHECK(m.ripple > 1000, "正弦峰峰值异常：%d mV", m.ripple);
    CHECK(std::fabs(m.hz - 50.0f) < 2.0f, "50Hz 测出 %.2f Hz", m.hz);
    CHECK(m.freqValid == true, "50Hz 被判为频率无效");
    CHECK(m.present == true, "市电在却被判为无市电");

    // (c) 正弦持续存在，已处于 ON 状态 → 保持 ON
    m = evalMains(buf, N, DT, true, 40, 20);
    CHECK(m.present == true, "市电持续存在却掉线");

    // (d) 市电刚消失（ripple 掉到噪声 6mV），应能切 OFF
    for (int i = 0; i < N; i++) buf[i] = 1200 + (i % 3);
    m = evalMains(buf, N, DT, true, 40, 20);
    CHECK(m.present == false, "市电已消失仍报 ON（ripple=%d）", m.ripple);

    // (e) 有市电但幅度极小（分压接触不良，25mV）→ 不应误报
    genSine(buf, N, DT, 50.0f, 1200, 12);
    m = evalMains(buf, N, DT, false, 40, 20);
    CHECK(m.present == false, "25mV 纹波被误判为有市电");

    // (f) 削顶方波（ADC 饱和）仍应能测出频率
    for (int i = 0; i < N; i++) {
      double t = (double)i * DT * 1e-6;
      double ph = fmod((double)50.0 * t, 1.0);
      buf[i] = (ph < 0.5) ? 3100 : 0;
    }
    m = evalMains(buf, N, DT, false, 40, 20);
    CHECK(m.present == true, "削顶方波未被识别（hz=%.2f）", m.hz);
    CHECK(std::fabs(m.hz - 50.0f) < 3.0f, "削顶方波测出 %.2f Hz", m.hz);

    // (g) 60Hz（海外/发电机）应仍算有效
    genSine(buf, N, DT, 60.0f, 1200, 600);
    m = evalMains(buf, N, DT, false, 40, 20);
    CHECK(m.freqValid == false, "60Hz 落在开区间 (40,60) 之外，应判无效（当前边界）");

    // (h) 退化输入不得越界读
    CHECK(evalMains(nullptr, N, DT, false, 40, 20).present == false, "nullptr 未防护");
    CHECK(evalMains(buf, 0, DT, false, 40, 20).present == false, "n=0 未防护");
    CHECK(evalMains(buf, 4, DT, false, 40, 20).present == false, "n=4 未防护");
    CHECK(evalMains(buf, N, 0.0f, false, 40, 20).hz == 0.0f, "dt=0 未防护（除零）");
  }

  // ------------------------------------------------------------------ T6 雷达行读取
  title("T6 雷达行解析（含脏数据）");
  {
    LineReader lr;
    char line[128];

    // (a) 正常行 + \r\n
    const char *ok = "VERSION:EDQ15K_VA_0x54C2\r\n";
    int got = 0;
    for (const char *p = ok; *p; p++) if (lr.feed(*p, line, sizeof(line))) got++;
    CHECK(got == 1, "正常行应产出 1 行，实际 %d", got);
    CHECK(strcmp(line, "VERSION:EDQ15K_VA_0x54C2") == 0, "行内容异常：'%s'", line);

    // (b) 只有 \r\n 的空行不应产出
    lr.reset();
    got = 0;
    for (const char *p = "\r\n"; *p; p++) if (lr.feed(*p, line, sizeof(line))) got++;
    CHECK(got == 0, "空行被当成有效行输出");

    // (c) 二进制垃圾：不可打印字节应替换为 '.'
    lr.reset();
    got = 0;
    const uint8_t junk[] = {0x02, 0x41, 0xFF, 0x00, '\n'};
    for (unsigned char b : junk) if (lr.feed(b, line, sizeof(line))) got++;
    CHECK(got == 1, "含二进制的行未产出");
    CHECK(strcmp(line, ".A..") == 0, "二进制替换异常：'%s'", line);

    // (d) 无换行的长流：不得溢出，且（1.0.0 的问题）永不产出
    lr.reset();
    got = 0;
    for (int i = 0; i < 500; i++) if (lr.feed('A', line, sizeof(line))) got++;
    CHECK(got == 0, "无换行流不应产出完整行");
    CHECK(lr.len == LineReader::CAP - 1, "缓冲应停在 %d，实际 %d", LineReader::CAP - 1, lr.len);

    // (e) 超长行（>95 字节）后跟换行：应截断输出而不是崩溃
    lr.reset();
    got = 0;
    for (int i = 0; i < 300; i++) lr.feed('B', line, sizeof(line));
    if (lr.feed('\n', line, sizeof(line))) got++;
    CHECK(got == 1, "超长行未产出");
    CHECK(strlen(line) == LineReader::CAP - 1, "超长行长度应为 %d，实际 %zu",
          LineReader::CAP - 1, strlen(line));

    // (f) 缓冲区被灌满后正常行会错位（1.0.0 无超时复位）
    lr.reset();
    for (int i = 0; i < 95; i++) lr.feed('X', line, sizeof(line));
    // 此时再来一行合法数据，前 95 字节被吞掉
    const char *second = "MOV:1\r\n";
    got = 0;
    for (const char *p = second; *p; p++) if (lr.feed(*p, line, sizeof(line))) got++;
    CHECK(got == 1, "污染后仍应产出（截断）行");
    printf("        → 污染后得到：'%s'（长度 %zu，真实数据已被吞）\n", line, strlen(line));
  }

  // ------------------------------------------------------------------ T7 MQTT light/set 解析
  title("T7 MQTT light/set 解析");
  {
    LightCmd c = parseLightLegacy("{\"state\":\"ON\",\"brightness\":180,\"color_temp_kelvin\":4000}");
    CHECK(c.hasState && c.on, "标准 ON 未解析");
    CHECK(c.hasBri && c.bri == 180, "亮度未解析");
    CHECK(c.hasKelvin && c.kelvin == 4000, "色温未解析");

    c = parseLightLegacy("{\"state\":\"OFF\"}");
    CHECK(c.hasState && !c.on, "OFF 未解析");

    // HA 实际可能发出的完整 payload（含 color_mode），超出 80 字节缓冲
    const char *full =
        "{\"state\":\"ON\",\"brightness\":255,\"color_mode\":\"color_temp\",\"color_temp_kelvin\":4000}";
    printf("        完整 payload 长度 = %zu（固件缓冲需 ≥ 此值 + 1）\n", strlen(full));
    CHECK(strlen(full) < 192, "修复后缓冲 192 仍装不下该 payload");

    char trunc[80];
    size_t n = strlen(full) < sizeof(trunc) - 1 ? strlen(full) : sizeof(trunc) - 1;
    memcpy(trunc, full, n);
    trunc[n] = 0;
    c = parseLightLegacy(trunc);
    CHECK(c.hasKelvin, "79 字节截断后色温丢失（payload=%zu 字节）", strlen(full));

    // 修复版：完整 payload 必须全字段解析
    c = parseLight(full);
    CHECK(c.hasState && c.on, "修复版未解析出 ON");
    CHECK(c.hasBri && c.bri == 255, "修复版未解析出亮度 255");
    CHECK(c.hasKelvin && c.kelvin == 4000, "修复版未解析出色温 4000");

    // 越界值应被拒
    c = parseLightLegacy("{\"brightness\":999}");
    CHECK(!c.hasBri, "亮度 999 未被拒绝");
    c = parseLightLegacy("{\"color_temp_kelvin\":99999}");
    CHECK(!c.hasKelvin, "色温 99999 未被拒绝");
    c = parseLight("{\"brightness\":999}");
    CHECK(!c.hasBri, "修复版未拒绝亮度 999");
    c = parseLight("{\"brightness\":12abc}");
    CHECK(!c.hasBri, "修复版未拒绝 12abc");

    // 子串误判：state 值为 ONOFF 时 legacy 判成 OFF
    c = parseLightLegacy("{\"state\":\"ONOFF\"}");
    CHECK(c.hasState && c.on, "ONOFF 被误判为 OFFs（legacy 子串匹配缺陷）");
    c = parseLight("{\"state\":\"ONOFF\"}");
    CHECK(!c.hasState, "修复版把非法 state 值 ONOFF 当成了有效命令");

    // 空 / 畸形输入不得崩
    CHECK(parseLightLegacy("").hasState == false, "空串未防护");
    CHECK(parseLightLegacy("{}").hasState == false, "空对象未防护");
    CHECK(parseLightLegacy(nullptr).hasState == false, "nullptr 未防护");
    CHECK(parseLight(nullptr).hasState == false, "修复版 nullptr 未防护");
  }

  // ------------------------------------------------------------------ T8 字符串截断
  title("T8 配置字符串截断");
  {
    char dst[8];
    memset(dst, 'Z', sizeof(dst));          // 模拟上一次的残留内容
    safeCopy(dst, sizeof(dst), "abcdefghijklmnop");
    CHECK(strlen(dst) == sizeof(dst) - 1, "长度应为 %zu，实际 %zu", sizeof(dst) - 1, strlen(dst));
    CHECK(dst[sizeof(dst) - 1] == 0, "末字节未终止");

    // legacy 写法：strncpy(dst, src, n-1) 不补终止
    char legacy[8];
    memset(legacy, 'Z', sizeof(legacy));
    strncpy(legacy, "abcdefghijklmnop", sizeof(legacy) - 1);
    CHECK(memchr(legacy, 0, sizeof(legacy)) != nullptr,
          "legacy 截断后无 NUL 终止符（后接 String 拼接会读越界）");
  }

  // ------------------------------------------------------------------ T10 非阻塞采样 + 时间戳频率
  title("T10 非阻塞采样（间隔不均匀）与时间戳回绕");
  {
    uint16_t v[N];
    uint32_t t[N];

    // 模拟：大部分 850us 一点，每 20 点被 loop 其他工作拉长到 2500us
    uint32_t now = 1000000;
    for (int i = 0; i < N; i++) {
      if (i) now += (i % 20 == 19) ? 2500 : 850;
      t[i] = now;
      double sec = (double)(now - 1000000) * 1e-6;
      double x = 1200 + 600 * sin(2.0 * M_PI * 50.0 * sec);
      v[i] = (uint16_t)(x + 0.5);
    }

    Mains mt = evalMainsT(v, t, N, false, 40, 20);
    CHECK(std::fabs(mt.hz - 50.0f) < 2.0f, "时间戳算法测出 %.2f Hz（间隔不均）", mt.hz);
    CHECK(mt.present == true, "时间戳算法判为无市电");

    Mains mf = evalMains(v, N, 850.0f, false, 40, 20);
    printf("        同样数据：固定 dt=850 得 %.2f Hz，时间戳法得 %.2f Hz\n", mf.hz, mt.hz);
    CHECK(std::fabs(mf.hz - 50.0f) > 2.0f,
          "固定 dt 在这种数据上居然也准（%.2f），说明用例没造出差异", mf.hz);

    // micros() 回绕：时间戳跨越 2^32
    uint32_t base = 0xFFFFF000u;
    for (int i = 0; i < N; i++) {
      t[i] = base + (uint32_t)(i * 850);
      double sec = (double)(i * 850) * 1e-6;
      double x = 1200 + 600 * sin(2.0 * M_PI * 50.0 * sec);
      v[i] = (uint16_t)(x + 0.5);
    }
    mt = evalMainsT(v, t, N, false, 40, 20);
    CHECK(std::fabs(mt.hz - 50.0f) < 2.0f, "时间戳回绕后测出 %.2f Hz", mt.hz);
    CHECK(mt.present == true, "时间戳回绕后被判为无市电");
  }

  // ------------------------------------------------------------------ 变砖链条推演
  title("T9 变砖链条：把雷达 RX 设成 GPIO12");
  {
    int pin = 12;
    bool legacyAccept = pinAllowedLegacy(pin);
    printf("        legacy 是否接受 GPIO%d 作雷达 RX：%s\n", pin, legacyAccept ? "接受" : "拒绝");
    if (legacyAccept) {
      printf("        → 写入 NVS(r_rx=%d) → 重启 → radarBegin() 把内部 flash 脚配成 UART\n", pin);
      printf("        → flash 访问冲突 / 立即复位 → 重启后 NVS 仍为 %d → 无限重启\n", pin);
      printf("        → WiFi 起不来，/config 与 OTA 均不可达 → 只能重新接线烧录\n");
    }
    CHECK(legacyAccept == false, "变砖链条成立：legacy 未拦住 GPIO12");
  }

  // ------------------------------------------------------------------ 汇总
  printf("\n================ 结果 ================\n");
  printf("通过 %d / 失败 %d（共 %d）\n", gPass, gFail, gPass + gFail);
  if (gFail) {
    printf("失败项：\n");
    for (auto &s : gFailNames) printf("  - %s\n", s.c_str());
  }
  return gFail ? 1 : 0;
}
