// Kiem thu AUTO BOOT cua src/robot/sorter.cpp tren PC (chay: python3 tools/sorter/test_autoboot.py).
#include <cassert>
#include <map>
#include <string>
#include "sorter.h"
HostSerial Serial;
std::map<std::string, bool> g_nvs;
bool g_nvs_fail = false;
static uint32_t g_ms = 0;
uint32_t millis() { return g_ms; }
static int g_sorts = 0, g_home = 0;
static colormath::Label g_label = colormath::NO_CAP;
void Arm::goHome() { g_home++; }
const char* binName(Bin) { return "BIN"; }
bool Arm::busy() const { return false; }
void Arm::sortTo(Bin) { g_sorts++; }
namespace color_console {
colormath::Result classifyAndPrint() { colormath::Result r{}; r.label = g_label; return r; }
}
static void run(Sorter& s, uint32_t until) { for (; g_ms <= until; g_ms += 10) s.update(); }
int main() {
  ColorClassifier c; Arm a;
  { Sorter s(c, a); g_ms = 0; s.begin(); run(s, 20000); assert(!s.isAuto() && !s.autoBoot()); }  // NVS trong: tat
  { Sorter s(c, a); assert(s.setAutoBoot(true)); assert(g_nvs["sorter/autoboot"]); }
  { Sorter s(c, a); g_ms = 1000; s.begin(); assert(s.autoBoot());
    run(s, 5990); assert(!s.isAuto());                       // chua toi 5 s
    run(s, 6100); assert(s.isAuto() && g_home == 1);         // tu bat sau 5 s, ve Home
    g_label = colormath::RED; run(s, 7000); assert(g_sorts >= 1); g_label = colormath::NO_CAP; }
  { Sorter s(c, a); g_ms = 0; s.begin(); g_ms = 3000; s.cancelAutoStart(); run(s, 20000); assert(!s.isAuto()); }  // huy qua Serial
  { Sorter s(c, a); c.ok = false; g_ms = 0; s.begin(); run(s, 6000); assert(!s.isAuto()); c.ok = true; }  // khong co cam bien: tu choi
  { Sorter s(c, a); g_ms = 0xFFFFF000u; s.begin(); for (int i = 0; i < 700; i++, g_ms += 10) s.update(); assert(s.isAuto()); }  // tran millis
  { Sorter s(c, a); assert(s.setAutoBoot(false)); g_ms = 0; s.begin(); run(s, 20000); assert(!s.isAuto()); }
  { Sorter s(c, a); g_nvs_fail = true; assert(!s.setAutoBoot(true)); g_nvs_fail = false; }
  std::puts("TEST AUTO BOOT: DAT");
}
