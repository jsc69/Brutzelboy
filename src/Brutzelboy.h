#pragma once

#include <cstdint>
#include <driver/i2c.h>
#include "pins.h"
#include "display.h"
#include "input.h"
#include "audio_manager.h"
#include "wifi_manager.h"
#include "cartridge.h"

// Include µGUI with C linkage
extern "C"
{
#include "ugui/ugui.h"
}

class Brutzelboy {
private:
  void initDisplay();
  void initSPIFFS();
  void initSDCard();
  void initWiFi();
  void initCartridge();
  void initInfrared();

  UG_GUI gui;
  uint16_t* framebuffer;

  // for the callback function
  static Brutzelboy* current_instance;

  // static callback for µGUI pixel rendering
  static void gui_pixel_callback(int16_t x, int16_t y, uint16_t color);

  uint8_t hardwareSupport = 0;
  bool isHardwareSupported(const uint8_t hardware) {
    return hardwareSupport & hardware;
  }

  AudioManager audio;
  WifiManager wifi;
  char ssid[WIFI_CREDENTIAL_MAX];
  char pwd[WIFI_CREDENTIAL_MAX];

  // Cartridge-Konfiguration (wird in begin() verwendet)
  cartridge_config_t cartridgeCfg;
  bool cartridgeConfigured = false;

  bool audioSupports(SoundType type) const;

public:
  /**
   * @brief Constuctor for a Brutzelboy instance with chosen hardware support.
   * @param uint8_t Flgs of hardware that should be supported. See Hardware Flags (#define INIT_xxx)
   */
  Brutzelboy(uint8_t hardware);

  /**
   * @brief Constuctor for a Brutzelboy instance with complete hardware supprt.
   */
  Brutzelboy();

  ~Brutzelboy();

  /**
   * @brief Init the Brutzelboy with wifi credentials from SDCard. Should be called in setup()
   */
  void begin();
  /**
   * @brief Init the Brutzelboy with given wifi credentials. Should be called in setup()
   */
  void begin(const char* ssid, const char* pwd);
  /**
   * @brief Loop for the Brutzelboy.Should call frequently to allow the Brutzelboy doing its thing. Call it in loop()
   */
  void loop();

  /**
   * @brief Set the green led on the left side of the display
   * @param bool
   */
  void setLed(const bool on);

  //--------------------------- DISPLAY -----------------------------
  /**
   * @brief Set the background light of the display
   * @param bool
   */
  void setLcd(const bool on);

  /**
   * @brief Get pointer for the framebuffer
   * @return uint16_t[292,240]
   */
  uint16_t* getFramebuffer() const {
    return framebuffer;
  }

  /**
   * @brief Get pointer for UG_GUI
   * @return UG_GUI*
   */
  UG_GUI* getGUI() {
    return &gui;
  }

  /**
   * @brief Set brightness of display
   * @param new brightness (0-255)
   */
  void setBrightness(uint8_t bightness);

  // Frame update
  void updateDisplay();

  /**
   * @brief Print text on the given position
   * @param uint16_t x position
   * @param uint16_t y position
   * @param char* text
   */
  void drawString(int16_t x, int16_t y, const char* str);

  /**
   * @brief Set the drawing color in RGB565. Default: write
   * @param uint16_t color rgb565
   */
  void setTextcolor(uint16_t color);

  /**
   * @brief Set the background color in RGB565. Default: black
   * @param uint16_t color rgb565
   */
  void setBackcolor(uint16_t color);

  /**
   * @brief Set the font for text
   * @param uint16_t color rgb565
   */
  void setFont(const UG_FONT* font);

  /**
   * @brief Clear the display in the background color
   * @param uint16_t color rgb565
   */
  void fillScreen(uint16_t color);

  void drawPixel(int16_t x, int16_t y, uint16_t color);
  void drawLine(int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color);
  void drawFrame(int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color);
  void fillFrame(int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color);
  void drawRoundFrame(int16_t x1, int16_t y1, int16_t x2, int16_t y2, int16_t r, uint16_t color);
  void fillRoundFrame(int16_t x1, int16_t y1, int16_t x2, int16_t y2, int16_t r, uint16_t color);
  void drawTriangle(int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint8_t h, uint16_t color);
  void fillTriangle(int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint8_t h, uint16_t color);
  void drawCircle(int16_t x, int16_t y, int16_t radius, uint16_t color);
  void fillCircle(int16_t x, int16_t y, int16_t radius, uint16_t color);
  void drawArc(int16_t x0, int16_t y0, int16_t r, uint8_t s, uint16_t c);
  void drawMesh(int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color);
  void drawBitmap16(int16_t x, int16_t y, uint16_t w, uint16_t h, uint8_t* data);

  //--------------------------- SOUND -----------------------------
  /**
   * @brief Add a text in queue to be play via TTS
   * @param char* text to be play
   * @param char* language to use in TTS
   * @return true if added to queue
   */
  bool addTtsSoundToQueue(const char* source, const char* language);

  /**
   * @brief Add a sound file from SDCard in queue to be played
   * @param char* filename incl. absolute path
   * @return true if added to queue
   */
  bool addFileSoundToQueue(const char* source);

  /**
   * @brief Add a sound file from web in queue to be played
   * @param char* url of sound file
   * @return true if added to queue
   */
  bool addUrlSoundToQueue(const char* source);

  /**
   * @brief Play text directly via TTS
   * @param char* text to play
   * @param char* language to use in TTS
   * @return true if playback started
   */
  bool playTts(const char* text, const char* language);

  /**
   * @brief Play sound file from web directly
   * @param char* url of sound file
   * @return true if playback started
   */
  bool playUrl(const char* url);

  /**
   * @brief Play sound file from SDCard directly
   * @param char* filename incl. absolute path
   * @return true if playback started
   */
  bool playFile(const char* path);

  /**
   * @brief Set the volume (0-21)
   * @param uint8_t new volume
   */
  void setVolume(uint8_t volume);

  /**
   * @brief Start playing next sound from queue if no sound is playing
   */
  void playQueuedSound();

  //------------------------- CARTRIDGE ---------------------------
  /**
   * @brief Configure the cartridge interface before calling begin().
   *        Optional — if not called, default config (BrutzelBoy V1.3) is used.
   *        Handshake is disabled by default; enable by setting wr_pin and rd_pin.
   * @param cfg  cartridge_config_t — use CARTRIDGE_DEFAULT_CONFIG(i2c_port) as base
   */
  void setCartridgeConfig(const cartridge_config_t& cfg) {
    cartridgeCfg = cfg;
    cartridgeConfigured = true;
  }

  /**
   * @brief Check if the cartridge subsystem was initialized successfully.
   *        Use the low-level cartridge API (cartridge_read(), cartridge_write(),
   *        cartridge_read_reg() etc.) directly afterwards.
   * @return true if cartridge was initialized successfully
   */
  bool isCartridgeReady() const {
    return hardwareSupport & INIT_CARTRIDGE;
  }


  //------------------------------------------------------
  // Input functions
  //------------------------------------------------------
  int waitForInput(int ticks);
  uint32_t getInputState(void);
};
