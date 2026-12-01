# Brutzelboy Library

Arduino-Bibliothek für den **Brutzelboy** — ein ESP32-GBC-Retrofit-Handheld auf Basis von
[theBrutzler/ESP32_GBC_RETROFIT](https://github.com/theBrutzler/ESP32_GBC_RETROFIT).

Die Bibliothek kapselt die Hardware des Geräts hinter einer Klasse (`Brutzelboy`) und ist
intern in unabhängige Module gegliedert, damit jedes Subsystem einzeln genutzt und
weiterentwickelt werden kann.

## Architektur

```
Sketch (.ino)
    │
    ▼
Brutzelboy (Fassade, src/Brutzelboy.h/.cpp)   ← eine Klasse, eine API
    │
    ├── display.c/h        ILI9341-Treiber über SPI, Backlight (LEDC), Framebuffer in PSRAM
    ├── input.c/h          Buttons (GPIO) + D-Pad (ADC), Debounce im Hintergrund-Task
    ├── audio_manager      ESP32-audioI2S: TTS / Datei / URL, Sound-Queue + Task
    ├── wifi_manager       WiFi-Verbindung, Credentials aus SD (/retro-go/config/wifi.json)
    ├── cartridge.c/h      GBC-Cartridge-Bus über 2× AW9523B I²C-Portexpander
    ├── pins.h             Pin-Mapping und Hardware-Flags (INIT_*)
    └── ugui/              µGUI (vendored) für Grafik-/Textfunktionen
```

Jedes Modul ist eigenständig nutzbar (C-Schnittstellen: `display.h`, `input.h`,
`cartridge.h`; C++-Klassen: `AudioManager`, `WifiManager`). Die Fassade
verdrahtet nur Initialisierung und Hardware-Flags — sie enthält keine
Geschäftslogik mehr.

## Quickstart

```cpp
#include <Brutzelboy.h>

Brutzelboy boy(INIT_LCD | INIT_BUTTONS | INIT_SD_CARD | INIT_WIFI | INIT_AUDIO);

void setup() {
  Serial.begin(115200);
  boy.begin();          // WiFi-Credentials kommen von der SD-Karte
  boy.fillScreen(C_BLACK);
  boy.setFont(&FONT_8X12);
  boy.drawString(5, 5, "Hallo Brutzelboy!");
  boy.updateDisplay();
}

void loop() {
  uint32_t state = boy.getInputState();
  if (state & (1 << INPUT_A)) {
    boy.playTts("Hallo Welt", "de");
  }
}
```

### Hardware-Flags

| Flag             | Subsystem                              |
|------------------|----------------------------------------|
| `INIT_LCD`       | Display + Backlight                    |
| `INIT_BUTTONS`   | Buttons + D-Pad                        |
| `INIT_SD_CARD`   | SD-Karte (SPI)                         |
| `INIT_SPIFFS`    | Interner Flash                         |
| `INIT_WIFI`      | WiFi (Credentials via SD oder `begin()`) |
| `INIT_AUDIO`     | I2S-DAC, TTS/Datei/URL-Wiedergabe      |
| `INIT_CARTRIDGE` | GBC-Cartridge-Schnittstelle            |
| `INIT_INFRARED`  | IR-LEDs (noch nicht implementiert)     |

Nicht vorhandene oder fehlgeschlagene Subsysteme werden in `begin()` automatisch
aus `hardwareSupport` entfernt; `isCartridgeReady()` bzw. die Flags lassen sich
danach prüfen.

## Sound

`playTts/playUrl/playFile` starten die Wiedergabe direkt (Rückgabe `false`,
wenn gerade etwas läuft). Die Varianten `addTtsSoundToQueue/addFileSoundToQueue/
addUrlSoundToQueue` stellen in eine Queue (16 Einträge), die von einem eigenen
Task abgearbeitet wird. Lautstärke: `setVolume(0–21)`.

## Cartridge

Die Cartridge-Schnittstelle liest/schreibt über zwei AW9523B-Portexpander auf den
GBC-Cartridge-Bus (`cartridge.h` dokumentiert das Bus-Layout). Standard-Konfiguration
gilt für BrutzelBoy V1.3; abweichende Setups vor `begin()` mit
`boy.setCartridgeConfig(CARTRIDGE_DEFAULT_CONFIG(I2C_NUM_0))` setzen.

## Beispiele

| Beispiel      | Beschreibung                                        |
|---------------|-----------------------------------------------------|
| `ButtonTest`  | Button- und ADC-Rohwerte                            |
| `KeyState`    | Entprellter Tastenzustand                           |
| `GraphicDemo` | Geometrie-/Farbdemo                                 |
| `PlasmaDemo`  | Plasma-Effekt mit FPS-Anzeige                       |
| `ChatBoy`     | Twitch-Chat-Client mit TTS und Thumbnails           |

## Build-Umgebung

* Board: **ESP32S3 Dev Module** (esp32 by Espressif Systems, getestet mit 3.1.1 / idf-release_v5.3)
* Flash Size: 8MB, Partition Scheme: **8M with SPIFFS**
* PSRAM: **OPI PSRAM**

Externe Bibliotheken (via Arduino Library Manager):

* [ESP32-audioI2S](https://github.com/schreibfaul1/ESP32-audioI2S)
* Beispiele zusätzlich: `JPEGDecoder`, `ArduinoIRC`

## Offene Punkte

* IR-LEDs (`INIT_INFRARED`) implementieren
* Batterie-Auswertung (`RG_BATTERY_*` in `pins.h`) anbinden
* Double-Buffering für das LCD
* Deutsche Umlaute in der Textausgabe

## Credits

* Hardware: [theBrutzler/ESP32_GBC_RETROFIT](https://github.com/theBrutzler/ESP32_GBC_RETROFIT)
* GUI: [µGUI](https://github.com/achimdoebler/UGUI) (siehe `src/ugui/LICENCE.md`)
