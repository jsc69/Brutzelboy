#pragma once

#include <stdint.h>
#include <stddef.h>
#include <FS.h>

#define WIFI_CONFIG_PATH "/retro-go/config/wifi.json"
#define WIFI_CONNECT_TIMEOUT_MS 15000
#define WIFI_CREDENTIAL_MAX 64

class WifiManager {
public:
  bool connect(const char* ssid, const char* password);
  bool connectFromConfig(fs::FS& fs, const char* path);

  bool isConnected() const { return connected; }

private:
  bool connected = false;
};
