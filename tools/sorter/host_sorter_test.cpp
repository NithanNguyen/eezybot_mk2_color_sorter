// Kiem thu AUTO BOOT va kiem tra on dinh cua src/robot/sorter.cpp tren PC (chay: python3 tools/sorter/test_autoboot.py).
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
static Bin g_bin = Bin::REJECT;
static colormath::Label g_label = colormath::NO_CAP;
static float g_c = 246.0f;
void Arm::goHome() { g_home++; }
const char* binName(Bin) { return "BIN"; }
bool Arm::busy() const { return false; }
void Arm::sortTo(Bin b) { g_sorts++; g_bin = b; }
namespace color_console {
colormath::Result classifyAndPrint() { colormath::Result r{}; r.label = g_label; r.c = g_c; return r; }
}
static void run(Sorter& s, uint32_t until) { for (; g_ms <= until; g_ms += 10) s.update(); }

// Moi phep do lay tu chuoi (nhan, C); goi update() du lau de het chuoi.
struct Seq { colormath::Label l; float c; };
static int feed(Sorter& s, std::initializer_list<Seq> seq) {
  int before = g_sorts;
  for (const Seq& x : seq) { g_label = x.l; g_c = x.c; g_ms += 600; s.update(); }
  g_label = colormath::NO_CAP; g_c = 246.0f;
  g_ms += 600; s.update();          // ket thuc chuoi bang tram trong
  return g_sorts - before;
}

int main() {
  ColorClassifier c; Arm a;
  using namespace colormath;
  { Sorter s(c, a); g_ms = 0; s.begin(); run(s, 20000); assert(!s.isAuto() && !s.autoBoot()); }  // NVS trong: tat
  { Sorter s(c, a); assert(s.setAutoBoot(true)); assert(g_nvs["sorter/autoboot"]); }
  { Sorter s(c, a); g_ms = 1000; s.begin(); assert(s.autoBoot());
    run(s, 5990); assert(!s.isAuto());                       // chua toi 5 s
    run(s, 6100); assert(s.isAuto() && g_home == 1);         // tu bat sau 5 s, ve Home
    g_label = RED; g_c = 424; run(s, 7000); assert(g_sorts >= 1); g_label = NO_CAP; g_c = 246; }
  { Sorter s(c, a); g_ms = 0; s.begin(); g_ms = 3000; s.cancelAutoStart(); run(s, 20000); assert(!s.isAuto()); }  // huy qua Serial
  { Sorter s(c, a); c.ok = false; g_ms = 0; s.begin(); run(s, 6000); assert(!s.isAuto()); c.ok = true; }  // khong co cam bien: tu choi
  { Sorter s(c, a); g_ms = 0xFFFFF000u; s.begin(); for (int i = 0; i < 700; i++, g_ms += 10) s.update(); assert(s.isAuto()); }  // tran millis
  { Sorter s(c, a); assert(s.setAutoBoot(false)); g_ms = 0; s.begin(); run(s, 20000); assert(!s.isAuto()); }
  { Sorter s(c, a); g_nvs_fail = true; assert(!s.setAutoBoot(true)); g_nvs_fail = false; }
  std::puts("TEST AUTO BOOT: DAT");

  // --- kiem tra on dinh (B) ---
  Sorter s(c, a); s.setAuto(true);
  // log thuc te 30/11: nap do nam yen 3 lan -> phan loai DO
  assert(feed(s, {{RED, 423}, {RED, 424}, {RED, 424}}) == 1 && g_bin == Bin::RED);
  // doc trung luc nhac nap: UNKNOWN C=356 roi tram trong -> KHONG gap vao vut bo
  assert(feed(s, {{UNKNOWN, 356}, {NO_CAP, 247}}) == 0);
  // dang dat xuong: C tang dan 300 -> 380 -> 424 -> chua on dinh; them 2 lan on dinh -> DO
  assert(feed(s, {{UNKNOWN, 300}, {UNKNOWN, 380}, {RED, 424}, {RED, 423}}) == 0);
  assert(feed(s, {{RED, 424}, {RED, 424}, {RED, 425}}) == 1 && g_bin == Bin::RED);
  // nhan doi giua chung -> dem lai
  assert(feed(s, {{GREEN, 397}, {GREEN, 398}, {UNKNOWN, 398}}) == 0);
  // vat la nam yen -> van bi vut bo (chuc nang loai bo giu nguyen)
  assert(feed(s, {{UNKNOWN, 390}, {UNKNOWN, 391}, {UNKNOWN, 390}}) == 1 && g_bin == Bin::REJECT);
  // NO_CAP xen giua -> dem lai tu dau
  assert(feed(s, {{WHITE, 1600}, {WHITE, 1601}, {NO_CAP, 246}, {WHITE, 1600}}) == 0);
  assert(feed(s, {{WHITE, 1600}, {WHITE, 1602}, {WHITE, 1599}}) == 1 && g_bin == Bin::WHITE);
  // C lech > 3 % -> dem lai
  assert(feed(s, {{WHITE, 1600}, {WHITE, 1500}, {WHITE, 1600}}) == 0);
  // tat AUTO giua chuoi -> xoa chuoi
  feed(s, {{GREEN, 397}, {GREEN, 397}}); s.setAuto(false); s.setAuto(true);
  assert(feed(s, {{GREEN, 397}}) == 0);
  std::puts("TEST ON DINH: DAT");
}
