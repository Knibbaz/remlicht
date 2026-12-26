// Radio message from the CBU to the lamps (ESP-NOW).
// TWO IDENTICAL COPIES: ./LampProtocol.h and lamp/remlicht_lamp/LampProtocol.h
// (Arduino cannot include across sketch folders). `make -C test` compares them.
#pragma once
#include <stdint.h>

#define LAMP_CHANNEL    1            // CBU and lamps must be on the same channel
#define LAMP_MAGIC      0x524C4D31u  // "RLM1": ignore other ESP-NOW traffic
#define LAMP_REPEAT_MS  50           // CBU repeats at least this often
#define LAMP_TIMEOUT_MS 500          // lamp declares the link lost after this

struct __attribute__((packed)) LampMsg {
  uint32_t magic;
  uint8_t  level;  // 0 = not braking, 255 = hardest braking
  uint8_t  demo;   // 1 = CBU has no IMU, level is NOT a measurement
};
