#pragma once

#include <stdint.h>
#include <driver/gpio.h>
#include <driver/adc.h>

// Battery
#define RG_BATTERY_DRIVER 1
#define RG_BATTERY_ADC_CHANNEL ADC1_CHANNEL_3
#define RG_BATTERY_CALC_PERCENT(raw) (((raw)*2.f - 3500.f) / (4200.f - 3500.f) * 100.f)
#define RG_BATTERY_CALC_VOLTAGE(raw) ((raw)*2.f * 0.001f)

// Status LED
#define RG_GPIO_LED GPIO_NUM_38

// Display backlight
#define RG_GPIO_LCD_BCKL GPIO_NUM_39

// SPI (SD card)
#define RG_GPIO_SDSPI_MISO GPIO_NUM_9
#define RG_GPIO_SDSPI_MOSI GPIO_NUM_11
#define RG_GPIO_SDSPI_CLK GPIO_NUM_13
#define RG_GPIO_SDSPI_CS GPIO_NUM_10

// External I2S DAC
#define RG_GPIO_SND_I2S_BCK GPIO_NUM_41
#define RG_GPIO_SND_I2S_WS GPIO_NUM_42
#define RG_GPIO_SND_I2S_DATA GPIO_NUM_40

// I2C
#define RG_I2C_SDA GPIO_NUM_2
#define RG_I2C_CLK GPIO_NUM_1

// Serial IO
#define RG_TXD GPIO_NUM_43
#define RG_RXD GPIO_NUM_44
#define RG_USB_DP GPIO_NUM_20
#define RG_USB_DM GPIO_NUM_19

// Hardware Flags
#define INIT_LCD 1
#define INIT_BUTTONS 2
#define INIT_SD_CARD 4
#define INIT_SPIFFS 8
#define INIT_WIFI 16
#define INIT_AUDIO 32
#define INIT_CARTRIDGE 64
#define INIT_INFRARED 128
