#include <Arduino.h>
#include <esp_log.h>
#include <esp_heap_caps.h>
#include <FS.h>
#include <SPI.h>
#include <SD.h>
#include <SPIFFS.h>

extern "C"
{
#include "ugui/ugui.h"
}

#include "Brutzelboy.h"

static const char* TAG = "BRUTZELBOY";

Brutzelboy* Brutzelboy::current_instance = nullptr;

SPIClass spi = SPIClass();

// Static callback wrapper for display
void Brutzelboy::gui_pixel_callback(int16_t x, int16_t y, uint16_t color) {
  if (current_instance && current_instance->framebuffer && x >= 0
      && x < SCREEN_WIDTH && y >= 0 && y < SCREEN_HEIGHT) {
    uint16_t swap_color = (color >> 8) | (color << 8);
    current_instance->framebuffer[y * SCREEN_WIDTH + x] = swap_color;
  }
}

Brutzelboy::Brutzelboy(uint8_t hardware)
  : framebuffer(nullptr) {
  current_instance = this;
  hardwareSupport = hardware;
  ssid[0] = '\0';
  pwd[0] = '\0';
  memset(&cartridgeCfg, 0, sizeof(cartridgeCfg));
}

Brutzelboy::Brutzelboy() : Brutzelboy(255) {}

Brutzelboy::~Brutzelboy() {
  if (framebuffer) {
    free(framebuffer);
  }
  if (current_instance == this) {
    current_instance = nullptr;
  }
}


void Brutzelboy::begin(const char* ssid, const char* pwd) {
  strncpy(this->ssid, ssid, WIFI_CREDENTIAL_MAX - 1);
  this->ssid[WIFI_CREDENTIAL_MAX - 1] = '\0';
  strncpy(this->pwd, pwd, WIFI_CREDENTIAL_MAX - 1);
  this->pwd[WIFI_CREDENTIAL_MAX - 1] = '\0';
  begin();
}

void Brutzelboy::begin() {
  ESP_LOGI(TAG, "Free heap: %d", ESP.getFreeHeap());
  ESP_LOGI(TAG, "Free PSRAM: %d", ESP.getFreePsram());

  if (hardwareSupport & INIT_BUTTONS) {
    input_init();
  }
  pinMode(RG_GPIO_LED, OUTPUT);
  pinMode(RG_GPIO_LCD_BCKL, OUTPUT);

  if (hardwareSupport & INIT_SPIFFS) {
    initSPIFFS();
  }

  if (hardwareSupport & INIT_SD_CARD) {
    initSDCard();
  }

  if (hardwareSupport & INIT_LCD) {
    initDisplay();
  } else {
    digitalWrite(RG_GPIO_LCD_BCKL, LOW);
  }
  if (hardwareSupport & INIT_AUDIO) {
    if (!audio.begin()) {
      hardwareSupport &= ~INIT_AUDIO;
    }
  }  if (hardwareSupport & INIT_WIFI) {
    initWiFi();
  }
  if (hardwareSupport & INIT_CARTRIDGE) {
    i2c_config_t i2c_conf = {
      .mode             = I2C_MODE_MASTER,
      .sda_io_num       = RG_I2C_SDA,
      .scl_io_num       = RG_I2C_CLK,
      .sda_pullup_en    = GPIO_PULLUP_ENABLE,
      .scl_pullup_en    = GPIO_PULLUP_ENABLE,
    };
    i2c_conf.master.clk_speed = 400000;
    i2c_param_config(I2C_NUM_0, &i2c_conf);
    esp_err_t i2c_err = i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0);
    if (i2c_err == ESP_OK || i2c_err == ESP_ERR_INVALID_STATE) {
      initCartridge();
    } else {
      ESP_LOGE(TAG, "I2C init failed: %s", esp_err_to_name(i2c_err));
      hardwareSupport &= ~INIT_CARTRIDGE;
    }
  }
  if (hardwareSupport & INIT_INFRARED) {
    initInfrared();
  }

  Serial.println("Der Brutzelboy meldet sich zum Dienst. Folgendes wird unterstuetzt:");
  if (hardwareSupport & INIT_LCD) Serial.println("\t* Display");
  if (hardwareSupport & INIT_BUTTONS) Serial.println("\t* Buttons");
  if (hardwareSupport & INIT_SPIFFS) Serial.println("\t* SPIFFS (nicht getestet)");
  if (hardwareSupport & INIT_SD_CARD) Serial.println("\t* SD Card");
  if (hardwareSupport & INIT_WIFI) Serial.println("\t* Wifi");
  if (hardwareSupport & INIT_AUDIO) Serial.println("\t* Audio");
  if (hardwareSupport & INIT_CARTRIDGE) Serial.println("\t* Cartridge");
  if (hardwareSupport & INIT_INFRARED) Serial.println("\t* IR Leds (nicht implementiert)");
  Serial.println();
}

void Brutzelboy::initDisplay() {
  ESP_LOGI(TAG, "initDisplay");
  size_t buffer_size = SCREEN_WIDTH * SCREEN_HEIGHT * sizeof(uint16_t);
  framebuffer = (uint16_t*)heap_caps_malloc(buffer_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

  if (!framebuffer) {
    ESP_LOGE(TAG, "ERROR: Failed to allocate framebuffer!");
    hardwareSupport &= ~INIT_LCD;
    return;
  }
  ESP_LOGI(TAG, "Framebuffer allocated at: %p", framebuffer);

  ili9341_init();
  UG_Init(&gui, gui_pixel_callback, SCREEN_WIDTH, SCREEN_HEIGHT);

  memset(framebuffer, 0, buffer_size);
  updateDisplay();
  ESP_LOGI(TAG, "LCD initialized successfully");
}

void Brutzelboy::initWiFi() {
  ESP_LOGI(TAG, "initWiFi");

  bool ok = false;
  if (ssid[0] != '\0' && pwd[0] != '\0') {
    ok = wifi.connect(ssid, pwd);
  } else if (hardwareSupport & INIT_SD_CARD) {
    ok = wifi.connectFromConfig(SD, WIFI_CONFIG_PATH);
  } else {
    ESP_LOGE(TAG, "No wifi credentials. Set them via begin(ssid, pwd) or provide %s on the SD card", WIFI_CONFIG_PATH);
  }

  if (!ok) {
    Serial.println("ERROR: WIFI konnte nicht verbunden werden!");
    Serial.println("Pruefe die Datei \"" WIFI_CONFIG_PATH "\" auf der SDCard oder stelle SSID und PWD im INO ein!");
    hardwareSupport &= ~INIT_WIFI;
  }
}

void Brutzelboy::initSPIFFS() {
  ESP_LOGI(TAG, "initSPIFFS");

  if (!SPIFFS.begin(false)) {
    ESP_LOGW(TAG, "SPIFFS not formatted, formatting now...");

    if (!SPIFFS.begin(true)) {
      ESP_LOGE(TAG, "ERROR: SPIFFS format failed");
      hardwareSupport &= ~INIT_SPIFFS;
      return;
    }
    ESP_LOGI(TAG, "SPIFFS formatted successfully");
  }

  ESP_LOGI(TAG, "SPIFFS mounted successfully");
}

void Brutzelboy::initSDCard() {
  ESP_LOGI(TAG, "initSDCard");
  spi.begin(RG_GPIO_SDSPI_CLK, RG_GPIO_SDSPI_MISO, RG_GPIO_SDSPI_MOSI, RG_GPIO_SDSPI_CS);
  while (!SD.begin(RG_GPIO_SDSPI_CS, spi, 80000000)) {
    ESP_LOGE(TAG, "ERROR: SD CARD FAILED, OR NOT PRESENT!");
    hardwareSupport &= ~INIT_SD_CARD;
    delay(2000);
  }
  ESP_LOGI(TAG, "SD-Card mounted successfully");
}

void Brutzelboy::initCartridge() {
  ESP_LOGI(TAG, "initCartridge");

  if (!cartridgeConfigured) {
    cartridge_config_t def = CARTRIDGE_DEFAULT_CONFIG(I2C_NUM_0);
    cartridgeCfg = def;
  }

  int ret = cartridge_init(&cartridgeCfg);
  if (ret != CARTRIDGE_OK) {
    ESP_LOGE(TAG, "Cartridge init failed: %d", ret);
    hardwareSupport &= ~INIT_CARTRIDGE;
    return;
  }

  if (cartridge_is_present()) {
    ESP_LOGI(TAG, "Cartridge detected");
  } else {
    ESP_LOGW(TAG, "No cartridge detected (identifier bit low)");
  }

  ESP_LOGI(TAG, "Cartridge ready");
}

void Brutzelboy::initInfrared() {
  ESP_LOGI(TAG, "Infrared leds are not supported by now");
  hardwareSupport &= ~INIT_INFRARED;
}


/************************************************************************
 * SOUND FUNCTION
 ************************************************************************/
bool Brutzelboy::audioSupports(SoundType type) const {
  if (!(hardwareSupport & INIT_AUDIO)) {
    return false;
  }
  if (type == SOUND_TTS || type == SOUND_URL) {
    return hardwareSupport & INIT_WIFI;
  }
  if (type == SOUND_FILE) {
    return hardwareSupport & INIT_SD_CARD;
  }
  return true;
}

bool Brutzelboy::playTts(const char* text, const char* language) {
  if (!audioSupports(SOUND_TTS)) {
    ESP_LOGE(TAG, "playTts needs INIT_AUDIO and INIT_WIFI");
    return false;
  }
  return audio.playTts(text, language);
}

bool Brutzelboy::playUrl(const char* url) {
  if (!audioSupports(SOUND_URL)) {
    ESP_LOGE(TAG, "playUrl needs INIT_AUDIO and INIT_WIFI");
    return false;
  }
  return audio.playUrl(url);
}

bool Brutzelboy::playFile(const char* path) {
  if (!audioSupports(SOUND_FILE)) {
    ESP_LOGE(TAG, "playFile needs INIT_AUDIO and INIT_SD_CARD");
    return false;
  }
  return audio.playFile(path);
}

bool Brutzelboy::addTtsSoundToQueue(const char* source, const char* language) {
  if (!audioSupports(SOUND_TTS)) {
    ESP_LOGE(TAG, "addTtsSoundToQueue needs INIT_AUDIO and INIT_WIFI");
    return false;
  }
  return audio.queueTts(source, language);
}

bool Brutzelboy::addFileSoundToQueue(const char* source) {
  if (!audioSupports(SOUND_FILE)) {
    ESP_LOGE(TAG, "addFileSoundToQueue needs INIT_AUDIO and INIT_SD_CARD");
    return false;
  }
  return audio.queueFile(source);
}

bool Brutzelboy::addUrlSoundToQueue(const char* source) {
  if (!audioSupports(SOUND_URL)) {
    ESP_LOGE(TAG, "addUrlSoundToQueue needs INIT_AUDIO and INIT_WIFI");
    return false;
  }
  return audio.queueUrl(source);
}

void Brutzelboy::playQueuedSound() {
  audio.playQueued();
}

void Brutzelboy::setVolume(uint8_t volume) {
  if (!(hardwareSupport & INIT_AUDIO)) {
    ESP_LOGE(TAG, "setVolume needs INIT_AUDIO");
    return;
  }
  audio.setVolume(volume);
}

/************************************************************************
 * DISPLAY FUNCTION
 ************************************************************************/
void Brutzelboy::setLcd(const bool on) {
  if (hardwareSupport & INIT_LCD) {
    ili9341_set_backlight(on ? 255 : 0);
  } else {
    digitalWrite(RG_GPIO_LCD_BCKL, on ? HIGH : LOW);
  }
}

void Brutzelboy::setBrightness(uint8_t bightness) {
  if (hardwareSupport & INIT_LCD) {
    ili9341_set_backlight(bightness);
  } else {
    digitalWrite(RG_GPIO_LCD_BCKL, bightness > 0 ? HIGH : LOW);
  }
}

void Brutzelboy::updateDisplay() {
  if (framebuffer) {
    ili9341_write_frame(framebuffer);
  }
}

void Brutzelboy::fillScreen(uint16_t color) {
  UG_FillScreen(color);
}

void Brutzelboy::drawPixel(int16_t x, int16_t y, uint16_t color) {
  gui_pixel_callback(x, y, color);
}

void Brutzelboy::drawLine(int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color) {
  UG_DrawLine(x1, y1, x2, y2, color);
}

void Brutzelboy::drawFrame(int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color) {
  UG_DrawFrame(x1, y1, x2, y2, color);
}

void Brutzelboy::fillFrame(int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color) {
  UG_FillFrame(x1, y1, x2, y2, color);
}

void Brutzelboy::drawRoundFrame(int16_t x1, int16_t y1, int16_t x2, int16_t y2, int16_t r, uint16_t color) {
  UG_DrawRoundFrame(x1, y1, x2, y2, r, color);
}

void Brutzelboy::fillRoundFrame(int16_t x1, int16_t y1, int16_t x2, int16_t y2, int16_t r, uint16_t color) {
  UG_FillRoundFrame(x1, y1, x2, y2, r, color);
}

void Brutzelboy::drawTriangle(int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint8_t h, uint16_t color) {
  UG_DrawTriangle(x1, y1, x2, y2, h, color);
}

void Brutzelboy::fillTriangle(int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint8_t h, uint16_t color) {
  UG_FillTriangle(x1, y1, x2, y2, h, color);
}

void Brutzelboy::drawCircle(int16_t x, int16_t y, int16_t radius, uint16_t color) {
  UG_DrawCircle(x, y, radius, color);
}

void Brutzelboy::fillCircle(int16_t x, int16_t y, int16_t radius, uint16_t color) {
  UG_FillCircle(x, y, radius, color);
}

void Brutzelboy::drawArc(int16_t x0, int16_t y0, int16_t radius, uint8_t sector, uint16_t color) {
  UG_DrawArc(x0, y0, radius, sector, color);
}

void Brutzelboy::drawMesh(int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color) {
  UG_DrawMesh(x1, y1, x2, y2, color);
}

void Brutzelboy::setTextcolor(uint16_t color) {
  UG_SetForecolor(color);
}

void Brutzelboy::setBackcolor(uint16_t color) {
  UG_SetBackcolor(color);
}

void Brutzelboy::setFont(const UG_FONT* font) {
  UG_FontSelect((UG_FONT*)font);
}

void Brutzelboy::drawString(int16_t x, int16_t y, const char* str) {
  UG_PutString(x, y, str);
}


void Brutzelboy::drawBitmap16(int16_t x, int16_t y, uint16_t w, uint16_t h, uint8_t* data) {
  if (!framebuffer || !(hardwareSupport & INIT_LCD)) {
    return;
  }

  int16_t xStart = x;
  int16_t yStart = y;
  int16_t xEnd = x + w;
  int16_t yEnd = y + h;

  if (xStart < 0) xStart = 0;
  if (yStart < 0) yStart = 0;
  if (xEnd > SCREEN_WIDTH)  xEnd = SCREEN_WIDTH;
  if (yEnd > SCREEN_HEIGHT) yEnd = SCREEN_HEIGHT;

  if (xStart >= xEnd || yStart >= yEnd) {
    return;
  }

  uint16_t drawWidth  = xEnd - xStart;
  uint16_t drawHeight = yEnd - yStart;
  uint16_t srcOffsetX = xStart - x;
  uint16_t srcOffsetY = yStart - y;

  uint16_t* src = (uint16_t*)data;
  for (int16_t row = 0; row < drawHeight; row++) {
    uint16_t* dst = &framebuffer[(yStart + row) * SCREEN_WIDTH + xStart];
    uint16_t* lineSrc = &src[(srcOffsetY + row) * w + srcOffsetX];
    memcpy(dst, lineSrc, drawWidth * 2);
  }
}

/************************************************************************
 * KEY FUNCTIONS
 ************************************************************************/
int Brutzelboy::waitForInput(int ticks)
{
  return input_wait_for_button_press(ticks);
}

uint32_t Brutzelboy::getInputState(void)
{
  return input_get_state();
}


/************************************************************************
 * LED
 ************************************************************************/
void Brutzelboy::setLed(const bool on) {
  if (on) {
    digitalWrite(RG_GPIO_LED, HIGH);
  } else {
    digitalWrite(RG_GPIO_LED, LOW);
  }
}


/************************************************************************
 * LOOP
 ************************************************************************/
void Brutzelboy::loop() {
}
