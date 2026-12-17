#pragma once

// Hereda definiciones base de RAK4631 (SX1262, QSPI, USB, batería, I2C1, UART1)
#include "../rak4631/variant.h"

// Reasignación obligatoria Bloque D1 (hardware/rev-a/especificacion-d1.md):
// RAK12501 en SENSOR_D ocupa IO5 (P0.09) con 1PPS, colisionando con el default de BUTTON_PIN.
// Movemos el botón Mayday a J11.AIN1 (P0.31) y liberamos IO1 (P0.17) para el selector D37.
#undef PIN_BUTTON1
#define PIN_BUTTON1 31 // J11.AIN1 (P0.31) -> architecture.h asigna BUTTON_PIN = 31

#undef PIN_GPS_PPS
#define PIN_GPS_PPS (9) // IO5 (P0.09) en SENSOR_D

// En rak4631/variant.h PIN_BUZZER estaba en 21 (IO3), usado por INT1 de RAK1904 en SENSOR_C.
// Rev A usa driver háptico DRV2605L por I2C1, no buzzer PWM.
#undef PIN_BUZZER

// D100: Rev A no usa Ethernet RAK13800 W5100S; podar dependencia y pila Ethernet.
#undef HAS_ETHERNET
#define HAS_ETHERNET 0

// D100: Rev A tampoco lleva NCP5623 RGB ni RTC RV3028 (RAK12002); evita dependencias externas sin uso.
#undef HAS_NCP5623
#undef RV3028_RTC

// Constantes de hardware LoRa Beacon Rev A (Bloque D1)
#define LB_PIN_MAYDAY 31       // J11.AIN1 (P0.31), INPUT_PULLUP, NA a GND
#define LB_PIN_SELECTOR 17     // J11.IO1  (P0.17), INPUT_PULLUP, SPDT a GND (D37)
#define LB_DRV2605_ADDR 0x5A   // I2C1 (J12)
#define LB_SHTC3_ADDR 0x70     // I2C1 (RAK1901 en SENSOR_B)
#define LB_PORTNUM 300         // Puerto privado Meshtastic (D60)
#define LB_MAX_TX_POWER_DBM 22 // Tope regulatorio SX1262 (SIS-REG-01, D72)
