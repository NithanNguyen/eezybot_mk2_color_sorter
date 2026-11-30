// sorter.h - chu trinh phan loai mau (de cuong, muc "Chu trinh phan loai mau"):
//   NO_CAP  -> khong co nap, tiep tuc cho
//   UNKNOWN -> gap vao khu vuc "vut bo" + bao loi qua Serial
//   GREEN / RED / WHITE -> gap vao hop tuong ung
// Bat/tat bang lenh Serial "AUTO 1" / "AUTO 0" (mac dinh tat de hieu chuan khong bi chen ngang).
// Tu chay khi bat nguon (chay khong can USB): "AUTO BOOT 1" luu vao NVS; lan khoi dong sau, AUTO tu bat sau
// AUTOSTART_DELAY_MS ke tu begin(), tru khi trong khoang do co bat ky lenh Serial nao (cancelAutoStart()).
// "AUTO BOOT 0" tat lai. Mac dinh (NVS trong) = tat.
#pragma once
#include "ColorClassifier.h"
#include "arm.h"

class Sorter {
 public:
  Sorter(ColorClassifier& color, Arm& arm) : _color(color), _arm(arm) {}
  void begin();                    // doc AUTO BOOT tu NVS, hen gio tu bat AUTO; goi sau arm.begin()
  void setAuto(bool on);
  bool setAutoBoot(bool on);       // luu vao NVS
  bool autoBoot() const { return _autoBoot; }
  void cancelAutoStart();          // co lenh Serial trong luc cho -> khong tu bat AUTO
  bool isAuto() const { return _auto; }
  void update();   // goi trong loop()
  uint32_t count(Bin b) const { return _count[(int)b]; }

 private:
  ColorClassifier& _color;
  Arm& _arm;
  bool _auto = false;
  bool _autoBoot = false;          // gia tri trong NVS
  bool _startPending = false;      // dang dem nguoc toi luc tu bat AUTO
  uint32_t _startAt = 0;
  uint32_t _lastMs = 0;
  uint32_t _count[4] = {0, 0, 0, 0};
  static const uint32_t POLL_MS = 500;   // chu ky kiem tra tram khi khong co nap
  static const uint32_t AUTOSTART_DELAY_MS = 5000;   // cho servo on dinh o Home va de kip huy qua USB
};
