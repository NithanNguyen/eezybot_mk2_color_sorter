#pragma once
#include <map>
#include <string>
extern std::map<std::string, bool> g_nvs;
extern bool g_nvs_fail;
class Preferences {
  std::string ns_;
 public:
  bool begin(const char* ns, bool) { ns_ = ns; return !g_nvs_fail; }
  void end() {}
  bool getBool(const char* k, bool d) { auto it = g_nvs.find(ns_ + "/" + k); return it == g_nvs.end() ? d : it->second; }
  size_t putBool(const char* k, bool v) { g_nvs[ns_ + "/" + k] = v; return 1; }
};
