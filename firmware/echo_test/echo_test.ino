/* 最小回显测试：UART0 收到字节原样回传，验证串口逐字节收发是否正常 */
#include <Arduino.h>

void setup() {
    Serial.begin(115200);
    delay(150);
    Serial.println("echo ready");
}

void loop() {
    while (Serial.available() > 0) {
        uint8_t b = (uint8_t)Serial.read();
        Serial.write(b);
    }
}
