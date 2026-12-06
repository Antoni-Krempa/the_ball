#include "BluetoothSerial.h"

BluetoothSerial SerialBT;
uint8_t hc05[6] = {0x98, 0xD3, 0xB1, 0xFE, 0xE1, 0x7C};

QueueHandle_t myQueue;
const char PACKET_END = '\n';   // one sample = one line

// LSM6DS33 default scales (enableDefault): +-2 g and +-245 dps
const float ACC_G_PER_LSB = 0.061f / 1000.0f;
const float GYR_DPS_PER_LSB = 8.75f / 1000.0f;

// Task 1: reads bytes from HC-05 and puts them into the queue
void receiveTask(void *param) {
  for (;;) {
    while (SerialBT.available()) {
      uint8_t data = SerialBT.read();
      xQueueSend(myQueue, &data, 0);
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// Called for every complete line: time_ms,ax,ay,az,gx,gy,gz (raw sensor values)
// Prints: t_s,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps
void handlePacket(char *packet) {
  unsigned long t;
  int ax, ay, az, gx, gy, gz;
  if (sscanf(packet, "%lu,%d,%d,%d,%d,%d,%d", &t, &ax, &ay, &az, &gx, &gy, &gz) != 7) {
    return;   // incomplete line, skip it
  }
  Serial.printf("%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n",
                (double)t / 1000.0,
                ax * ACC_G_PER_LSB, ay * ACC_G_PER_LSB, az * ACC_G_PER_LSB,
                gx * GYR_DPS_PER_LSB, gy * GYR_DPS_PER_LSB, gz * GYR_DPS_PER_LSB);
}

// Task 2: builds lines from the byte stream and processes them
void parseTask(void *param) {
  uint8_t data;
  char packet[160];
  size_t len = 0;
  for (;;) {
    if (xQueueReceive(myQueue, &data, portMAX_DELAY) == pdTRUE) {
      if (data == PACKET_END) {
        packet[len] = '\0';
        if (len > 0) handlePacket(packet);
        len = 0;
      } else if (data != '\r') {
        if (len < sizeof(packet) - 1) packet[len++] = data;
        else len = 0;   // line too long, drop it
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  SerialBT.begin("ESP32_master", true);
  SerialBT.setPin("1234", 4);

  Serial.println("# t_s,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps");

  // The queue must be created BEFORE the tasks that use it
  myQueue = xQueueCreate(512, sizeof(uint8_t));

  xTaskCreate(receiveTask, "receive", 4096, NULL, 2, NULL);
  xTaskCreate(parseTask, "parse", 8192, NULL, 1, NULL);
}

void loop() {
  // Connect, and reconnect whenever the link is lost
  if (!SerialBT.connected(1000)) {
    Serial.println("# Connecting to HC-05...");
    SerialBT.disconnect();   // clear the old connection state
    if (SerialBT.connect(hc05)) {
      Serial.println("# Connected");
    } else {
      vTaskDelay(pdMS_TO_TICKS(1000));
    }
  }
  vTaskDelay(pdMS_TO_TICKS(100));
}