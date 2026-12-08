#include <Arduino.h>
#include <HWCDC.h>
#include <SPI.h>

// PE43702 serial interface. GPIO 4, 5 and 6 remain reserved for the phase shifter.
constexpr int CLK_PIN = 0;
constexpr int DATA_PIN = 1;
constexpr int LE_PIN = 2;
HWCDC usbSerial;

void setAttenuation(uint8_t word) {
    digitalWrite(LE_PIN, LOW);
    SPI.beginTransaction(SPISettings(1000000, LSBFIRST, SPI_MODE0));
    SPI.transfer(word);  // attenuation word (D0 first)
    SPI.transfer(0x00);  // address word: the module answers to address 000
    SPI.endTransaction();
    delayMicroseconds(2);
    digitalWrite(LE_PIN, HIGH);
    delayMicroseconds(2);
    digitalWrite(LE_PIN, LOW);
}

void setup() {
    usbSerial.begin(115200);
    pinMode(CLK_PIN, OUTPUT);
    pinMode(DATA_PIN, OUTPUT);
    pinMode(LE_PIN, OUTPUT);
    digitalWrite(CLK_PIN, LOW);
    digitalWrite(DATA_PIN, LOW);
    digitalWrite(LE_PIN, LOW);
    SPI.begin(CLK_PIN, -1, DATA_PIN, -1);
}

void loop() {
    static String command;
    static bool commandReceived = false;
    static unsigned long lastWelcome = 0;
    if (!commandReceived && millis() - lastWelcome >= 2000) {
        lastWelcome = millis();
        usbSerial.println("PE43702 attenuator controller ready");
        usbSerial.println("Commands: ID, or 0-127 (0.25 dB steps)");
    }
    while (usbSerial.available()) {
        char c = usbSerial.read();
        if (c == '\n') {
            command.trim();
            if (command.length() > 0) commandReceived = true;
            if (command == "ID") {
                usbSerial.println("PE43702-CTRL 1");
            } else {
                bool valid = command.length() > 0 && command.length() <= 3;
                for (unsigned int i = 0; i < command.length(); ++i) {
                    if (!isDigit(command[i])) valid = false;
                }
                int word = command.toInt();
                if (valid && word <= 127) {
                    setAttenuation(static_cast<uint8_t>(word));
                    usbSerial.print("OK ");
                    usbSerial.println(word);
                } else {
                    usbSerial.println("ERROR");
                }
            }
            command = "";
        } else if (command.length() < 16) {
            command += c;
        }
    }
}
