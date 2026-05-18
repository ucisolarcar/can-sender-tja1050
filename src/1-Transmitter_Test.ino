#include <Arduino.h>
#include <CAN.h>                //from Sandeep Mistry (ver 0.3.1) see readme file for changes needed to CAN.h in Arduino Lib folderlib!!!

//---define GPIO pins for CAN CAN-H/CAN-L connects to CAN-H/CAN-L on each node.
const uint8_t TX_GPIO_NUM = 5;  
const uint8_t RX_GPIO_NUM = 4;

#define DELAY 4

void setup() 
{
  Serial.begin (115200);
  while (!Serial);
  delay (1000);

  Serial.println ("CAN Sender");

  // Set the pins
  CAN.setPins (RX_GPIO_NUM, TX_GPIO_NUM);

  // start the CAN bus at 500 kbps
  if (!CAN.begin(500E3))          //500E3 = 500 * 10^3 or 500*1000 = 500,000
  {
    Serial.println("CANBUS failed to start....");
    while (1);
  }
}

void loop() {

  // BMS
  CAN.beginPacket(0x300);
  CAN.write(0x01);
  CAN.write(0xFC);
  CAN.write(0x03);
  CAN.write(0x8A);
  CAN.write(0x02);
  CAN.write(0x2B);
  CAN.write(0x01);
  CAN.write(0x34);
  CAN.endPacket();

  Serial.println("done1");

  delay(DELAY);

  // MCU
  CAN.beginPacket(0x400);
  CAN.write(0xb8);
  CAN.write(0x0b);
  CAN.write(0xa6);
  CAN.write(0x0e);
  CAN.write(0xc0);
  CAN.write(0x03);
  CAN.write(0x92);
  CAN.write(0x02);
  CAN.endPacket();

  Serial.println("done2");

  delay(DELAY);

  CAN.beginPacket(0x400);

  CAN.write(0xb8);
  CAN.write(0x0b);
  CAN.write(0xa6);
  CAN.write(0x0e);
  CAN.write(0xc0);
  CAN.write(0x03);
  CAN.write(0x0b);
  CAN.write(0x02);
  CAN.endPacket();

  Serial.println("done3");

  delay(DELAY);
}