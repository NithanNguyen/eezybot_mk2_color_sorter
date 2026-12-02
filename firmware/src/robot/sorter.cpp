#include "sorter.h"
#include "color_console.h"
#include <Preferences.h>
#include <math.h>

namespace {
const char* NVS_NS = "sorter";
const char* NVS_KEY_AUTOBOOT = "autoboot";
}

void Sorter::begin() {
  Preferences p;
  if (p.begin(NVS_NS, true)) {
    _autoBoot = p.getBool(NVS_KEY_AUTOBOOT, false);
    p.end();
  }
  if (_autoBoot) {
    _startPending = true;
    _startAt = millis() + AUTOSTART_DELAY_MS;
    Serial.printf("# AUTO BOOT 1: tu bat AUTO sau %lu ms. Gui lenh bat ky (vd. AUTO 0) de huy.\n",
                  (unsigned long)AUTOSTART_DELAY_MS);
  }
}

bool Sorter::setAutoBoot(bool on) {
  Preferences p;
  bool ok = p.begin(NVS_NS, false);
  if (ok) {
    ok = p.putBool(NVS_KEY_AUTOBOOT, on) > 0;
    p.end();
  }
  if (!ok) {
    Serial.println("ERR AUTO_BOOT_NVS");
    return false;
  }
  _autoBoot = on;
  Serial.printf("OK AUTO BOOT %d\n", on ? 1 : 0);
  return true;
}

void Sorter::cancelAutoStart() {
  if (!_startPending) return;
  _startPending = false;
  Serial.println("# AUTO BOOT: da huy tu bat AUTO vi co lenh Serial");
}

void Sorter::setAuto(bool on) {
  if (on && (!_color.sensorOk() || !_color.hasModel())) {
    // Khong co cam bien/model thi khong biet co nap hay khong -> khong cho tay may chay.
    Serial.printf("ERR AUTO_REFUSED sensor=%d model=%d\n", _color.sensorOk() ? 1 : 0,
                  _color.hasModel() ? 1 : 0);
    _auto = false;
    return;
  }
  _auto = on;
  _stableN = 0;
  Serial.printf("OK AUTO %d\n", on ? 1 : 0);
  if (on) _arm.goHome();
}

void Sorter::update() {
  if (_startPending && (int32_t)(millis() - _startAt) >= 0) {
    _startPending = false;
    Serial.println("# AUTO BOOT: tu bat AUTO");
    setAuto(true);   // tu choi neu khong co cam bien/model (in ERR AUTO_REFUSED)
  }
  if (!_auto || _arm.busy()) return;
  // Dang xac nhan nap -> do lien tiep; tram trong -> moi POLL_MS do mot lan.
  if (_stableN == 0 && millis() - _lastMs < POLL_MS) return;
  _lastMs = millis();

  // In dong CLS; neu UNKNOWN thi in them "# ERR UNKNOWN_COLOR ..." (bao loi qua Serial).
  colormath::Result r = color_console::classifyAndPrint();
  if (r.label == colormath::NO_CAP) {          // khong co nap (hoac nap da bi nhac ra): tiep tuc cho
    _stableN = 0;
    return;
  }
  bool same = _stableN > 0 && r.label == _candLabel && _candC > 0.0f &&
              fabsf(r.c - _candC) <= STABLE_C_TOL * _candC;
  _stableN = same ? (uint8_t)(_stableN + 1) : 1;
  _candLabel = r.label;
  _candC = r.c;
  if (_stableN < STABLE_N) {
    Serial.printf("# CHO ON DINH %u/%u (%s, C=%.0f)\n", _stableN, STABLE_N, colormath::labelName(r.label), r.c);
    return;
  }
  _stableN = 0;
  Bin bin;
  switch (r.label) {
    case colormath::NO_CAP:  return;                     // khong co nap: tiep tuc cho
    case colormath::GREEN:   bin = Bin::GREEN;  break;
    case colormath::RED:     bin = Bin::RED;    break;
    case colormath::WHITE:   bin = Bin::WHITE;  break;
    default:                 bin = Bin::REJECT; break;   // UNKNOWN -> khu vuc vut bo
  }
  _count[(int)bin]++;
  Serial.printf("# SORT %s (lan %lu)\n", binName(bin), (unsigned long)_count[(int)bin]);
  _arm.sortTo(bin);
}
