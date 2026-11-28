#include <Arduino.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <SD.h>

#include "audio_manager.h"
#include "pins.h"

static const char* TAG = "AUDIO";

static AudioManager* activeManager = nullptr;

bool AudioManager::begin() {
  ESP_LOGI(TAG, "initAudio");

  activeManager = this;
  Audio::audio_info_callback = &AudioManager::onAudioEvent;
  audio.setPinout(RG_GPIO_SND_I2S_BCK, RG_GPIO_SND_I2S_WS, RG_GPIO_SND_I2S_DATA);
  audio.setVolume(currentVolume);

  BaseType_t ok = xTaskCreatePinnedToCore(
    taskTrampoline,
    "TaskSound",
    16384,
    this,
    1,
    nullptr,
    0);

  if (ok != pdPASS) {
    ESP_LOGE(TAG, "Failed to create sound task");
    return false;
  }

  ESP_LOGI(TAG, "Audio initialized successfully");
  return true;
}

void AudioManager::taskTrampoline(void* arg) {
  AudioManager* manager = (AudioManager*)arg;
  for (;;) {
    manager->taskLoop();
  }
}

void AudioManager::onAudioEvent(Audio::msg_t m) {
  bool done = false;
  switch (m.e) {
    case Audio::evt_eof:
      ESP_LOGI(TAG, "Sound done");
      done = true;
      break;
    case Audio::evt_info:
      if (String(m.msg).startsWith("End of")) {
        ESP_LOGI(TAG, "Sound done");
        done = true;
      }
      break;
    default:
      break;
  }
  if (done && activeManager) {
    activeManager->soundIsPlaying = false;
  }
}

void AudioManager::taskLoop() {
  audio.loop();

  if (!soundIsPlaying && queueCount > 0) {
    playQueued();
  }

  vTaskDelay(1 / portTICK_PERIOD_MS);
}

bool AudioManager::startItem(const SoundItem& item) {
  soundIsPlaying = true;

  switch (item.type) {
    case SOUND_TTS:
      ESP_LOGI(TAG, "play tts: '%s'", item.source);
      audio.connecttospeech(item.source, item.language);
      break;
    case SOUND_FILE:
      ESP_LOGI(TAG, "play file: '%s'", item.source);
      audio.connecttoFS(SD, item.source);
      break;
    case SOUND_URL:
      ESP_LOGI(TAG, "play url: '%s'", item.source);
      audio.connecttohost(item.source);
      break;
    default:
      soundIsPlaying = false;
      return false;
  }
  return true;
}

bool AudioManager::playTts(const char* text, const char* language) {
  if (soundIsPlaying) {
    return false;
  }
  SoundItem item;
  item.type = SOUND_TTS;
  strncpy(item.source, text, SOUND_SOURCE_MAX);
  item.source[SOUND_SOURCE_MAX] = '\0';
  strncpy(item.language, language, sizeof(item.language) - 1);
  item.language[sizeof(item.language) - 1] = '\0';
  return startItem(item);
}

bool AudioManager::playUrl(const char* url) {
  if (soundIsPlaying) {
    return false;
  }
  SoundItem item;
  item.type = SOUND_URL;
  strncpy(item.source, url, SOUND_SOURCE_MAX);
  item.source[SOUND_SOURCE_MAX] = '\0';
  item.language[0] = '\0';
  return startItem(item);
}

bool AudioManager::playFile(const char* path) {
  if (soundIsPlaying) {
    return false;
  }
  SoundItem item;
  item.type = SOUND_FILE;
  strncpy(item.source, path, SOUND_SOURCE_MAX);
  item.source[SOUND_SOURCE_MAX] = '\0';
  item.language[0] = '\0';
  return startItem(item);
}

bool AudioManager::queuePush(SoundType type, const char* source, const char* language) {
  uint8_t nextSlot = (queueHead + queueCount) % SOUND_QUEUE_LENGTH;

  if (queueCount >= SOUND_QUEUE_LENGTH) {
    ESP_LOGW(TAG, "Queue full, skip: '%s'", source);
    return false;
  }

  SoundItem item;
  item.type = type;
  strncpy(item.source, source, SOUND_SOURCE_MAX);
  item.source[SOUND_SOURCE_MAX] = '\0';
  if (language != nullptr) {
    strncpy(item.language, language, sizeof(item.language) - 1);
    item.language[sizeof(item.language) - 1] = '\0';
  } else {
    item.language[0] = '\0';
  }

  soundQueue[nextSlot] = item;
  queueCount++;
  ESP_LOGI(TAG, "queued (%d/%d): '%s'", queueCount, SOUND_QUEUE_LENGTH, source);
  return true;
}

bool AudioManager::queueTts(const char* text, const char* language) {
  return queuePush(SOUND_TTS, text, language);
}

bool AudioManager::queueFile(const char* path) {
  return queuePush(SOUND_FILE, path, nullptr);
}

bool AudioManager::queueUrl(const char* url) {
  return queuePush(SOUND_URL, url, nullptr);
}

void AudioManager::playQueued() {
  if (soundIsPlaying || queueCount == 0) {
    return;
  }

  SoundItem item = soundQueue[queueHead];
  queueHead = (queueHead + 1) % SOUND_QUEUE_LENGTH;
  queueCount--;

  startItem(item);
}

void AudioManager::setVolume(uint8_t volume) {
  if (volume > 21) {
    volume = 21;
  }
  currentVolume = volume;
  audio.setVolume(volume);
}
