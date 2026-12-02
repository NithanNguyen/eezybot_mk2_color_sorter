// sorter.h - chu trinh phan loai mau (de cuong, muc "Chu trinh phan loai mau"):
//   NO_CAP  -> khong co nap, tiep tuc cho
//   UNKNOWN -> gap vao khu vuc "vut bo" + bao loi qua Serial
//   GREEN / RED / WHITE -> gap vao hop tuong ung
// Bat/tat bang lenh Serial "AUTO 1" / "AUTO 0" (mac dinh tat de hieu chuan khong bi chen ngang).
// Tu chay khi bat nguon (chay khong can USB): "AUTO BOOT 1" luu vao NVS; lan khoi dong sau, AUTO tu bat sau
// AUTOSTART_DELAY_MS ke tu begin(), tru khi trong khoang do co bat ky lenh Serial nao (cancelAutoStart()).
// "AUTO BOOT 0" tat lai. Mac dinh (NVS trong) = tat.
// Chong doc trung luc nap dang dat xuong / nhac ra: chi phan loai khi STABLE_N phep do lien tiep co nap,
// cung nhan va kenh C lech nhau khong qua STABLE_C_TOL; phep do NO_CAP xoa chuoi.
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
  uint8_t _stableN = 0;            // so phep do on dinh lien tiep da co
  colormath::Label _candLabel = colormath::NO_CAP;
  float _candC = 0.0f;             // C cua phep do truoc trong chuoi
  static const uint32_t POLL_MS = 500;   // chu ky kiem tra tram khi khong co nap
  static const uint8_t STABLE_N = 3;          // ~3 x 0,78 s voi model navg=5, cho 300 ms
  static constexpr float STABLE_C_TOL = 0.03f; // |C - C_truoc| <= 3 % C_truoc
  static const uint32_t AUTOSTART_DELAY_MS = 5000;   // cho servo on dinh o Home va de kip huy qua USB
};
