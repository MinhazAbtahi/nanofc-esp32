// NanoFC-ESP32 entry point. All bring-up happens in fc::startTasks() (see tasks.cpp)
// so every module instance exists exactly once, owned by the app layer.
#include <Arduino.h>
#include "config.h"
#include "tasks.h"
#include "../storage/params.h"

using namespace fc;

void setup() {
    Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
    // USB serial: never wait for a PC that isn't reading. Prints (including
    // a few from the flight task) must drop rather than stall the loop.
    Serial.setTxTimeoutMs(0);
#endif
    delay(200);
    Serial.printf("\n%s %s (ESP32-C3)\n", config::FIRMWARE_NAME, config::FIRMWARE_VERSION);

    Params::instance().init(nvsParamBackend());

    startTasks();
}

void loop() {
    delay(1000);  // real work happens in flight/comms tasks
}
