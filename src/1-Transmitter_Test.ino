/*
 * SolEater full-bus CAN simulator (Arduino + MCP2515 / ESP32 CAN)
 * 1-SECOND SYNCHRONIZED BATCH VERSION
 */

#include <Arduino.h>
#include <CAN.h>

const uint8_t TX_GPIO_NUM = 5;
const uint8_t RX_GPIO_NUM = 4;

// Set to 250E3 on vehicle bus, 500E3 for typical MCP2515 bench wiring.
const uint32_t CAN_BITRATE = 500E3;

// --- NEW MASTER DELAY ---
const uint16_t BATCH_DELAY_MS = 1000; // 1 second between batches

// Set false to hide Serial logs (CAN bus still transmits).
const bool PRINT_TX_VALUES = true;

// ---------- Serial log helpers (timestamp + decoded values only) ----------

static void printSentTime(unsigned long sentMs) {
  Serial.print(F("["));
  Serial.print(sentMs / 1000.0, 3);
  Serial.print(F(" s] "));
}

static void writeI16BE(uint8_t *buf, int idx, int16_t raw) {
  buf[idx] = (uint8_t)((raw >> 8) & 0xFF);
  buf[idx + 1] = (uint8_t)(raw & 0xFF);
}

static void writeU16LE(uint8_t *buf, int idx, uint16_t v) {
  buf[idx] = (uint8_t)(v & 0xFF);
  buf[idx + 1] = (uint8_t)((v >> 8) & 0xFF);
}

static int16_t floatToScaled(float value, float factor) {
  return (int16_t)(value / factor);
}

static float drift(float cur, float minV, float maxV, float step) {
  long delta = random((long)(-step * 100), (long)(step * 100) + 1);
  float n = cur + delta / 100.0f;
  if (n < minV) n = minV;
  if (n > maxV) n = maxV;
  return n;
}

static unsigned long sendFrame(uint32_t id, const uint8_t data[8], uint8_t dlc = 8) {
  CAN.beginPacket(id);
  for (uint8_t i = 0; i < dlc; ++i)
    CAN.write(data[i]);
  CAN.endPacket();
  return millis();
}

// ---------- simulated vehicle state (slow random walk) ----------

struct SimState {
  // BMS pack
  float packCurrent;  // A  (+ discharge)
  float packVoltage;  // V
  float packSoc;      // %
  float packPower;    // kW

  uint8_t avgTemp;
  uint8_t internalTemp;
  uint8_t highTemp;
  uint8_t highTempId;

  // MCU
  uint16_t rpm;
  float mcuCurrent;
  float mcuVoltage;
  uint8_t mcuFaultLo;
  uint8_t mcuFaultHi;

  uint8_t throttle;
  uint8_t mcuTemp;
  uint8_t motorTemp;
  uint8_t ctrlStatus;
  uint8_t swStatus;

  // MPPT (per channel)
  float mpptInV[4];
  float mpptInI[4];
  float mpptOutV[4];
  float mpptOutI[4];
  uint8_t mpptMode[4];
  uint8_t mpptFault[4];
  bool mpptEnabled[4];
  int8_t mpptAmbTemp[4];
  int8_t mpptHsTemp[4];
};

static SimState sim;

static const uint32_t MPPT_POWER_IDS[4] = {0x200, 0x210, 0x220, 0x230};
static const uint32_t MPPT_STATUS_IDS[4] = {0x201, 0x211, 0x221, 0x231};

// Master timer
static unsigned long lastBatchMs = 0;

static void initSim() {
  randomSeed(analogRead(0) ^ millis());

  sim.packVoltage = random(850, 1150) / 10.0f;  // 85-115 V
  sim.packCurrent = random(-150, 350) / 10.0f;
  sim.packSoc = random(350, 950) / 10.0f;
  sim.packPower = (sim.packVoltage * sim.packCurrent) / 1000.0f;

  sim.avgTemp = random(28, 42);
  sim.internalTemp = sim.avgTemp + random(0, 8);
  sim.highTemp = sim.internalTemp + random(0, 5);
  sim.highTempId = random(1, 24);

  sim.rpm = random(800, 3200);
  sim.mcuCurrent = random(50, 900) / 10.0f;
  sim.mcuVoltage = random(900, 1200) / 10.0f;
  sim.mcuFaultLo = 0;
  sim.mcuFaultHi = 0;

  sim.throttle = random(40, 180);
  sim.mcuTemp = random(50, 85);
  sim.motorTemp = random(55, 95);
  sim.ctrlStatus = 0x05;  
  sim.swStatus = 0x20;    

  for (int i = 0; i < 4; ++i) {
    sim.mpptInV[i] = random(450, 1100) / 10.0f;
    sim.mpptOutV[i] = random(900, 1280) / 10.0f;
    sim.mpptInI[i] = random(0, 120) / 10.0f;
    sim.mpptOutI[i] = random(0, 90) / 10.0f;
    sim.mpptMode[i] = random(3, 5);  
    sim.mpptFault[i] = 0;
    sim.mpptEnabled[i] = true;
    sim.mpptAmbTemp[i] = random(15, 45);
    sim.mpptHsTemp[i] = sim.mpptAmbTemp[i] + random(5, 25);
  }
}

static void tickSim() {
  sim.packVoltage = drift(sim.packVoltage, 80.0f, 130.0f, 0.8f);
  sim.packCurrent = drift(sim.packCurrent, -30.0f, 80.0f, 2.0f);
  sim.packSoc = drift(sim.packSoc, 15.0f, 100.0f, 0.3f);
  sim.packPower = (sim.packVoltage * sim.packCurrent) / 1000.0f;

  sim.avgTemp = (uint8_t)drift(sim.avgTemp, 25.0f, 55.0f, 0.4f);
  sim.internalTemp = (uint8_t)drift(sim.internalTemp, sim.avgTemp, sim.avgTemp + 12.0f, 0.3f);
  sim.highTemp = (uint8_t)drift(sim.highTemp, sim.internalTemp, sim.internalTemp + 8.0f, 0.3f);
  if (random(0, 100) < 3)
    sim.highTempId = random(1, 24);

  sim.rpm = (uint16_t)drift(sim.rpm, 0.0f, 4500.0f, 80.0f);
  sim.mcuCurrent = drift(sim.mcuCurrent, 0.0f, 120.0f, 3.0f);
  sim.mcuVoltage = drift(sim.mcuVoltage, 48.0f, 130.0f, 1.0f);

  if (random(0, 200) == 0) {
    sim.mcuFaultLo = 0x92;
    sim.mcuFaultHi = 0x02;
  } else if (random(0, 50) == 0) {
    sim.mcuFaultLo = 0;
    sim.mcuFaultHi = 0;
  }

  sim.throttle = (uint8_t)drift(sim.throttle, 0.0f, 255.0f, 4.0f);
  sim.mcuTemp = (uint8_t)drift(sim.mcuTemp, 45.0f, 95.0f, 0.5f);
  sim.motorTemp = (uint8_t)drift(sim.motorTemp, 50.0f, 110.0f, 0.5f);
  if (random(0, 100) < 5)
    sim.swStatus = (uint8_t)random(0, 256);

  for (int i = 0; i < 4; ++i) {
    sim.mpptInV[i] = drift(sim.mpptInV[i], 30.0f, 140.0f, 1.2f);
    sim.mpptOutV[i] = drift(sim.mpptOutV[i], 80.0f, 135.0f, 0.6f);
    sim.mpptInI[i] = drift(sim.mpptInI[i], 0.0f, 18.0f, 0.5f);
    sim.mpptOutI[i] = drift(sim.mpptOutI[i], 0.0f, 15.0f, 0.4f);
    sim.mpptAmbTemp[i] = (int8_t)drift(sim.mpptAmbTemp[i], 10.0f, 55.0f, 0.5f);
    sim.mpptHsTemp[i] = (int8_t)drift(sim.mpptHsTemp[i], sim.mpptAmbTemp[i], sim.mpptAmbTemp[i] + 35.0f, 0.5f);
    sim.mpptFault[i] = (random(0, 500) == 0) ? (uint8_t)random(1, 7) : 0;
  }
}

// ---------- frame builders ----------

static void sendBmsPack() {
  uint8_t d[8] = {0};
  writeI16BE(d, 0, floatToScaled(sim.packCurrent, 0.1f));
  writeI16BE(d, 2, floatToScaled(sim.packVoltage, 0.1f));
  writeI16BE(d, 4, floatToScaled(sim.packSoc, 0.1f));
  writeI16BE(d, 6, floatToScaled(sim.packPower, 0.1f));
  const unsigned long sentMs = sendFrame(0x300, d);
  if (PRINT_TX_VALUES) {
    printSentTime(sentMs);
    Serial.print(F("BMS_Pack_Voltage="));
    Serial.print(sim.packVoltage, 1);
    Serial.println(F(" V"));
  }
}

static void sendBmsTemp() {
  uint8_t d[8] = {0};
  d[0] = sim.avgTemp;
  d[2] = sim.internalTemp;
  d[4] = sim.highTemp;
  d[6] = sim.highTempId;
  sendFrame(0x301, d);
}

static void sendBmsFaults() {
  uint8_t d[8] = {0x00, 0x00, 0x00, 0x00, 0x80, 0x08, 0x80, 0x63};
  if (random(0, 100) < 8) {
    d[1] = 0x09; d[3] = 0x41;
  }
  sendFrame(0x302, d);
}

static void sendMcuMotor() {
  uint8_t d[8] = {0};
  writeU16LE(d, 0, sim.rpm);
  writeU16LE(d, 2, (uint16_t)(sim.mcuCurrent * 10.0f));
  writeU16LE(d, 4, (uint16_t)(sim.mcuVoltage * 10.0f));
  d[6] = sim.mcuFaultLo;
  d[7] = sim.mcuFaultHi;
  const unsigned long sentMs = sendFrame(0x400, d);
  if (PRINT_TX_VALUES) {
    printSentTime(sentMs);
    Serial.print(F("MCU_Motor_RPM="));
    Serial.print(sim.rpm);
    Serial.println(F(" RPM"));
  }
}

static void sendMcuThrottle() {
  uint8_t d[8] = {0};
  d[0] = sim.throttle;
  d[1] = (uint8_t)(sim.mcuTemp + 40);
  d[2] = (uint8_t)(sim.motorTemp + 30);
  d[4] = sim.ctrlStatus;
  d[5] = sim.swStatus;
  sendFrame(0x401, d);
}

static void sendMpptPower(uint32_t id, int index) {
  uint8_t d[8] = {0};
  writeI16BE(d, 0, floatToScaled(sim.mpptInV[index], 0.01f));
  writeI16BE(d, 2, floatToScaled(sim.mpptInI[index], 0.0005f));
  writeI16BE(d, 4, floatToScaled(sim.mpptOutV[index], 0.01f));
  writeI16BE(d, 6, floatToScaled(sim.mpptOutI[index], 0.0005f));
  sendFrame(id, d);
}

static void sendMpptStatus(uint32_t id, int index) {
  uint8_t d[8] = {0};
  d[0] = sim.mpptMode[index];
  d[1] = sim.mpptFault[index];
  d[2] = sim.mpptEnabled[index] ? 1 : 0;
  d[3] = (uint8_t)sim.mpptAmbTemp[index];
  d[4] = (uint8_t)sim.mpptHsTemp[index];
  sendFrame(id, d, 8);
}

void setup() {
  Serial.begin(115200);
  while (!Serial);
  delay(1000);

  Serial.println(F("SolEater full CAN sim — 1Hz SYNCHRONIZED BATCH"));
  Serial.print(F("Bitrate: "));
  Serial.println(CAN_BITRATE);

  CAN.setPins(RX_GPIO_NUM, TX_GPIO_NUM);
  if (!CAN.begin(CAN_BITRATE)) {
    Serial.println(F("CAN init failed"));
    while (1);
  }

  initSim();
  lastBatchMs = millis();
}

void loop() {
  unsigned long now = millis();
  
  if (now - lastBatchMs >= BATCH_DELAY_MS) {
    lastBatchMs = now;

    // Run the physics/number simulation 20 times to simulate a full second 
    // of value drift (since old ticks were every 50ms)
    for(int i = 0; i < 20; i++) {
      tickSim();
    }

    if (PRINT_TX_VALUES) {
      Serial.println(F("--- SENDING 1Hz BATCH ---"));
    }

    // Fire everything back-to-back
    sendBmsPack();
    sendBmsTemp();
    sendBmsFaults();
    sendMcuMotor();
    sendMcuThrottle();

    for (int i = 0; i < 4; ++i) {
      sendMpptPower(MPPT_POWER_IDS[i], i);
      sendMpptStatus(MPPT_STATUS_IDS[i], i);
    }
    
    if (PRINT_TX_VALUES) {
      Serial.println(F("-------------------------"));
    }
  }
}