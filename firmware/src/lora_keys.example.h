/**
 * @file lora_keys.example.h
 * @brief Placeholder LoRaWAN OTAA keys. NOT the real keys.
 *
 * To build the keys into the firmware: copy this file to src/lora_keys.h (gitignored,
 * see firmware/.gitignore) and put in the three values from your network server
 * (The Things Network, ChirpStack ...). Hex, no spaces, most significant byte first.
 *
 * Or leave this alone and store them in flash once, over USB serial:
 *   LORA_KEYS:<DevEUI>:<JoinEUI>:<AppKey>
 * Keys in flash win over keys built in. All zeros (as here) = the radio stays off.
 */
#pragma once

#define ARC_LORA_DEVEUI "0000000000000000"                  // 8 bytes, printed on the RAK3172 label
#define ARC_LORA_APPEUI "0000000000000000"                  // 8 bytes, JoinEUI / AppEUI
#define ARC_LORA_APPKEY "00000000000000000000000000000000"  // 16 bytes, secret
