#include <WiFi.h>
#include <esp_log.h>

#include "wifi_manager.h"

static const char* TAG = "WIFI";

static bool extractValue(const char* line, const char* key, char* out, size_t outLen) {
  char keyPattern[80];
  snprintf(keyPattern, sizeof(keyPattern), "\"%s\"", key);

  const char* keyPos = strstr(line, keyPattern);
  if (!keyPos) {
    return false;
  }

  const char* valueStart = strchr(keyPos + strlen(keyPattern), '\"');
  if (!valueStart) {
    return false;
  }
  valueStart++;

  const char* valueEnd = strchr(valueStart, '\"');
  if (!valueEnd) {
    return false;
  }

  size_t len = valueEnd - valueStart;
  if (len >= outLen) {
    len = outLen - 1;
  }
  memcpy(out, valueStart, len);
  out[len] = '\0';
  return true;
}

static void readConfigLines(fs::FS& fs, const char* path, char* ssid, char* pwd) {
  File file = fs.open(path);
  if (!file) {
    ESP_LOGW(TAG, "wifi config %s does not exist", path);
    return;
  }

  char line[256];
  size_t pos = 0;
  while (file.available()) {
    int c = file.read();
    if (c < 0) {
      break;
    }
    if (c == '\n') {
      line[pos] = '\0';
      pos = 0;
      extractValue(line, "ssid0", ssid, WIFI_CREDENTIAL_MAX);
      extractValue(line, "password0", pwd, WIFI_CREDENTIAL_MAX);
      if (ssid[0] != '\0' && pwd[0] != '\0') {
        break;
      }
      continue;
    }
    if (pos < sizeof(line) - 1) {
      line[pos++] = (char)c;
    }
  }
  file.close();
}

bool WifiManager::connect(const char* ssid, const char* password) {
  if (!ssid || !password || ssid[0] == '\0' || password[0] == '\0') {
    ESP_LOGE(TAG, "no wifi credentials given");
    connected = false;
    return false;
  }

  ESP_LOGI(TAG, "connecting to '%s'", ssid);
  WiFi.begin(ssid, password);

  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - start > WIFI_CONNECT_TIMEOUT_MS) {
      ESP_LOGE(TAG, "wifi connection failed (timeout)");
      connected = false;
      return false;
    }
    delay(500);
    ESP_LOGI(TAG, ".");
  }

  ESP_LOGI(TAG, "wifi connected, ip: %s", WiFi.localIP().toString().c_str());
  connected = true;
  return true;
}

bool WifiManager::connectFromConfig(fs::FS& fs, const char* path) {
  char ssid[WIFI_CREDENTIAL_MAX] = "";
  char pwd[WIFI_CREDENTIAL_MAX] = "";
  readConfigLines(fs, path, ssid, pwd);
  return connect(ssid, pwd);
}
