/*
  Arduino Nano + LM393 flame sensor -> Modbus RTU slave over RS485.

  Wiring:
    LM393 VCC -> 5V
    LM393 GND -> GND
    LM393 DO  -> D2
    LM393 AO  -> A0 (optional)

    RS485 TTL converter TX -> D10 (Arduino RX)
    RS485 TTL converter RX -> D11 (Arduino TX)
    RS485 TTL converter VCC -> 5V
    RS485 TTL converter GND -> GND
    RS485 A/B -> existing Modbus bus A/B

  Modbus:
    9600 8N1
    slave address: 21
    FC03 / FC04 supported

  Register map:
    0 = flame detected (0/1)
    1 = raw digital level from D2 (0/1)
    2 = analog raw from A0 (0..1023)
    3 = uptime in seconds, low 16 bits
*/

#include <Arduino.h>
#include <SoftwareSerial.h>

static const uint8_t SLAVE_ADDR = 21;
static const bool DEBUG_USB = true;

static const uint8_t RS485_RX_PIN = 10;  // converter TX -> Arduino RX
static const uint8_t RS485_TX_PIN = 11;  // converter RX -> Arduino TX

static const uint8_t FLAME_DO_PIN = 2;
static const uint8_t FLAME_AO_PIN = A0;
static const uint8_t LED_PIN = 13;
static const bool RS485_BURST_DIAG = false;
static const uint32_t RS485_BURST_WINDOW_MS = 15000u;
static const uint32_t RS485_BURST_PERIOD_MS = 1000u;
static const uint8_t RS485_BURST_LEN = 32u;

static const bool FLAME_ACTIVE_LOW = true;
static const uint16_t SENSOR_DEBOUNCE_MS = 60;
static const uint16_t FLAME_HOLD_MS = 1800;
static const uint16_t FRAME_GAP_MS = 6;   // > 3.5 char at 9600

static SoftwareSerial rs485(RS485_RX_PIN, RS485_TX_PIN);

static uint8_t rxBuf[64];
static uint8_t rxLen = 0;
static uint32_t lastByteMs = 0;

static uint8_t rawDoState = HIGH;
static uint8_t stableDoState = HIGH;
static uint32_t rawDoChangedMs = 0;
static uint32_t lastFlameSeenMs = 0;
static uint32_t lastHeartbeatMs = 0;
static bool ledState = false;

static uint32_t rxFrameCount = 0;
static uint32_t txFrameCount = 0;
static uint32_t crcErrorCount = 0;
static uint32_t shortFrameCount = 0;
static uint32_t bootMs = 0;
static uint32_t lastBurstMs = 0;

static uint16_t regValue(uint16_t reg);
static void processFrame(const uint8_t *buf, uint8_t len);
static void sendException(uint8_t addr, uint8_t fc, uint8_t exCode);
static void sendReadRegsResponse(uint8_t addr, uint8_t fc, uint16_t startReg, uint16_t qty);
static uint16_t modbusCrc16(const uint8_t *data, uint8_t len);
static void dbgPrintHex(const uint8_t *buf, uint8_t len);
static void sendDiagnosticBurst();
static bool digitalLevelMeansFlame(uint8_t level);

void setup() {
  pinMode(FLAME_DO_PIN, INPUT);
  pinMode(FLAME_AO_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  rawDoState = (uint8_t)digitalRead(FLAME_DO_PIN);
  stableDoState = rawDoState;
  rawDoChangedMs = millis();
  bootMs = millis();
  lastBurstMs = bootMs;
  if (digitalLevelMeansFlame(stableDoState)) {
    lastFlameSeenMs = (bootMs != 0u) ? bootMs : 1u;
  }

  if (DEBUG_USB) {
    Serial.begin(115200);
    delay(40);
    Serial.println(F("BOOT flame_modbus_nano"));
    Serial.println(F("ADDR=21 UART=9600 8N1 RS485 pins RX=D10 TX=D11"));
  }

  rs485.begin(9600);
  rs485.listen();
}

void loop() {
  const uint32_t now = millis();

  if (!rs485.isListening()) {
    rs485.listen();
    if (DEBUG_USB) {
      Serial.println(F("RS485_LISTEN"));
    }
  }

  if (RS485_BURST_DIAG &&
      (uint32_t)(now - bootMs) <= RS485_BURST_WINDOW_MS &&
      (uint32_t)(now - lastBurstMs) >= RS485_BURST_PERIOD_MS) {
    sendDiagnosticBurst();
    lastBurstMs = now;
  }

  if ((uint32_t)(now - lastHeartbeatMs) >= 1000u) {
    lastHeartbeatMs = now;
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState ? HIGH : LOW);
  }

  // Debounce the digital output from the sensor.
  const uint8_t rawNow = (uint8_t)digitalRead(FLAME_DO_PIN);
  if (rawNow != rawDoState) {
    rawDoState = rawNow;
    rawDoChangedMs = now;
  }
  if (digitalLevelMeansFlame(rawNow)) {
    lastFlameSeenMs = (now != 0u) ? now : 1u;
  }
  if ((uint32_t)(now - rawDoChangedMs) >= SENSOR_DEBOUNCE_MS) {
    stableDoState = rawDoState;
  }

  while (rs485.available() > 0) {
    const int b = rs485.read();
    if (b < 0) {
      break;
    }
    if (rxLen < sizeof(rxBuf)) {
      rxBuf[rxLen++] = (uint8_t)b;
    } else {
      rxLen = 0;
    }
    lastByteMs = now;
  }

  if (rxLen > 0 && (uint32_t)(now - lastByteMs) >= FRAME_GAP_MS) {
    processFrame(rxBuf, rxLen);
    rxLen = 0;
  }
}

static bool flameDetected() {
  if (digitalLevelMeansFlame(stableDoState)) {
    return true;
  }
  if (lastFlameSeenMs == 0u) {
    return false;
  }
  return (uint32_t)(millis() - lastFlameSeenMs) <= (uint32_t)FLAME_HOLD_MS;
}

static bool digitalLevelMeansFlame(uint8_t level) {
  return FLAME_ACTIVE_LOW ? (level == LOW) : (level == HIGH);
}

static uint16_t regValue(uint16_t reg) {
  switch (reg) {
    case 0: return flameDetected() ? 1u : 0u;
    case 1: return ((uint16_t)stableDoState == HIGH) ? 1u : 0u;
    case 2: return (uint16_t)analogRead(FLAME_AO_PIN);
    case 3: return (uint16_t)(millis() / 1000u);
    default: return 0u;
  }
}

static void processFrame(const uint8_t *buf, uint8_t len) {
  if (len < 8) {
    shortFrameCount++;
    if (DEBUG_USB) {
      Serial.print(F("SHORT len="));
      Serial.println(len);
    }
    return;
  }

  rxFrameCount++;
  const uint8_t addr = buf[0];
  const uint8_t fc = buf[1];

  if (DEBUG_USB) {
    Serial.print(F("RX len="));
    Serial.print(len);
    Serial.print(F(" addr="));
    Serial.print(addr);
    Serial.print(F(" fc="));
    Serial.print(fc);
    Serial.print(F(" data="));
    dbgPrintHex(buf, len);
  }

  if (addr != SLAVE_ADDR) {
    return;
  }

  const uint16_t crcRx = (uint16_t)buf[len - 2] | ((uint16_t)buf[len - 1] << 8);
  const uint16_t crcCalc = modbusCrc16(buf, (uint8_t)(len - 2));
  if (crcRx != crcCalc) {
    crcErrorCount++;
    if (DEBUG_USB) {
      Serial.print(F("CRC_BAD rx="));
      Serial.print(crcRx, HEX);
      Serial.print(F(" calc="));
      Serial.println(crcCalc, HEX);
    }
    return;
  }

  if (fc == 3 || fc == 4) {
    const uint16_t startReg = ((uint16_t)buf[2] << 8) | buf[3];
    const uint16_t qty = ((uint16_t)buf[4] << 8) | buf[5];

    if (qty == 0 || qty > 8) {
      sendException(addr, fc, 3);  // illegal data value
      return;
    }
    if ((uint32_t)startReg + (uint32_t)qty > 4u) {
      sendException(addr, fc, 2);  // illegal data address
      return;
    }

    sendReadRegsResponse(addr, fc, startReg, qty);
    return;
  }

  sendException(addr, fc, 1);  // illegal function
}

static void sendException(uint8_t addr, uint8_t fc, uint8_t exCode) {
  uint8_t tx[5];
  tx[0] = addr;
  tx[1] = (uint8_t)(fc | 0x80u);
  tx[2] = exCode;
  const uint16_t crc = modbusCrc16(tx, 3);
  tx[3] = (uint8_t)(crc & 0xFFu);
  tx[4] = (uint8_t)(crc >> 8);
  rs485.write(tx, sizeof(tx));
  rs485.flush();
  txFrameCount++;
  if (DEBUG_USB) {
    Serial.print(F("TX EX fc="));
    Serial.print(fc);
    Serial.print(F(" ex="));
    Serial.println(exCode);
  }
}

static void sendReadRegsResponse(uint8_t addr, uint8_t fc, uint16_t startReg, uint16_t qty) {
  uint8_t tx[3 + 16 + 2];
  tx[0] = addr;
  tx[1] = fc;
  tx[2] = (uint8_t)(qty * 2u);

  for (uint16_t i = 0; i < qty; ++i) {
    const uint16_t value = regValue((uint16_t)(startReg + i));
    tx[3 + i * 2] = (uint8_t)(value >> 8);
    tx[4 + i * 2] = (uint8_t)(value & 0xFFu);
  }

  const uint8_t bodyLen = (uint8_t)(3 + qty * 2u);
  const uint16_t crc = modbusCrc16(tx, bodyLen);
  tx[bodyLen] = (uint8_t)(crc & 0xFFu);
  tx[bodyLen + 1] = (uint8_t)(crc >> 8);
  rs485.write(tx, (size_t)(bodyLen + 2u));
  rs485.flush();
  txFrameCount++;
  if (DEBUG_USB) {
    Serial.print(F("TX OK reg="));
    Serial.print(startReg);
    Serial.print(F(" qty="));
    Serial.println(qty);
  }
}

static uint16_t modbusCrc16(const uint8_t *data, uint8_t len) {
  uint16_t crc = 0xFFFFu;
  for (uint8_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)data[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      if (crc & 0x0001u) {
        crc = (uint16_t)((crc >> 1) ^ 0xA001u);
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

static void dbgPrintHex(const uint8_t *buf, uint8_t len) {
  for (uint8_t i = 0; i < len; ++i) {
    if (buf[i] < 16u) {
      Serial.write('0');
    }
    Serial.print(buf[i], HEX);
    if (i + 1u < len) {
      Serial.write(' ');
    }
  }
  Serial.println();
}

static void sendDiagnosticBurst() {
  uint8_t buf[RS485_BURST_LEN];
  for (uint8_t i = 0; i < RS485_BURST_LEN; ++i) {
    buf[i] = (i & 1u) ? 0xAAu : 0x55u;
  }
  rs485.write(buf, sizeof(buf));
  rs485.flush();
  if (DEBUG_USB) {
    Serial.println(F("BURST_TX"));
  }
}
