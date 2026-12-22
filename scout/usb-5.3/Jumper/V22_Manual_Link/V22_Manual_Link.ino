// Jumping Scout V22, USB bench and Jetson Wi-Fi control.
#if !CONFIG_IDF_TARGET_ESP32S3 || !ARDUINO_USB_MODE || !ARDUINO_USB_CDC_ON_BOOT
#error Use S3 with native HW USB serial on boot
#endif
#include "App.h"

void setup(){App::begin();}
void loop(){App::tick();}
