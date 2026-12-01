#pragma once

#include <stdint.h>
#include "Audio.h"

enum SoundType : uint8_t {
  SOUND_TTS,
  SOUND_FILE,
  SOUND_URL
};

struct SoundItem {
  SoundType type;
  char source[161];
  char language[6];
};

#define SOUND_QUEUE_LENGTH 16
#define SOUND_SOURCE_MAX 160

class AudioManager {
public:
  bool begin();
  void taskLoop();

  bool playTts(const char* text, const char* language);
  bool playUrl(const char* url);
  bool playFile(const char* path);

  bool queueTts(const char* text, const char* language);
  bool queueFile(const char* path);
  bool queueUrl(const char* url);

  void playQueued();
  void setVolume(uint8_t volume);

  bool isPlaying() const { return soundIsPlaying; }

private:
  bool queuePush(SoundType type, const char* source, const char* language);
  bool startItem(const SoundItem& item);

  static void taskTrampoline(void* arg);
  static void onAudioEvent(Audio::msg_t m);

  Audio audio;
  SoundItem soundQueue[SOUND_QUEUE_LENGTH];
  volatile uint8_t queueHead = 0;
  volatile uint8_t queueCount = 0;
  volatile bool soundIsPlaying = false;
  uint8_t currentVolume = 16;
};
