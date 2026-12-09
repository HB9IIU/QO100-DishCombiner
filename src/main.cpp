#include <Arduino.h>
#include <HWCDC.h>

HWCDC usbSerial;
constexpr int CLK_PIN = 4;
constexpr int SI_PIN = 5;
constexpr int LE_PIN = 6;
constexpr const char *IDENTITY = "PE44820-CTRL 1";

void setPhase(uint8_t phase) {
    digitalWrite(LE_PIN, LOW);
    for (int bit = 0; bit < 13; ++bit) {
        bool value = bit < 8 ? ((phase >> bit) & 1) :
                     bit == 8 ? ((phase >> 6) & 1) : false;
        digitalWrite(SI_PIN, value ? HIGH : LOW);
        delayMicroseconds(2);
        digitalWrite(CLK_PIN, HIGH);
        delayMicroseconds(2);
        digitalWrite(CLK_PIN, LOW);
    }
    delayMicroseconds(2);
    digitalWrite(LE_PIN, HIGH);
    delayMicroseconds(2);
    digitalWrite(LE_PIN, LOW);
}

void setup() {
    usbSerial.begin(115200);
    pinMode(CLK_PIN, OUTPUT);
    pinMode(SI_PIN, OUTPUT);
    pinMode(LE_PIN, OUTPUT);
    digitalWrite(CLK_PIN, LOW);
    digitalWrite(SI_PIN, LOW);
    digitalWrite(LE_PIN, LOW);
}

void loop() {
    static String command;
    static bool commandReceived = false;
    static unsigned long lastWelcome = 0;
    // Until the first command arrives, announce the controller so a serial monitor shows it is alive.
    if (!commandReceived && millis() - lastWelcome >= 2000) {
        lastWelcome = millis();
        usbSerial.println("PE44820 phase shifter controller ready");
        usbSerial.println("Commands: ID, or 0-255 (1.40625 degree steps)");
    }
    while (usbSerial.available()) {
        char c = usbSerial.read();
        if (c == '\n') {
            command.trim();
            if (command.length() > 0) commandReceived = true;
            if (command == "ID") {
                // Lets the PC app recognise this controller among other serial devices.
                usbSerial.println(IDENTITY);
                command = "";
                continue;
            }
            bool valid = command.length() > 0 && command.length() <= 3;
            for (unsigned int i = 0; i < command.length(); ++i) {
                if (!isDigit(command[i])) valid = false;
            }
            int word = command.toInt();
            if (valid && word <= 255) {
                setPhase(static_cast<uint8_t>(word));
                usbSerial.print("OK ");
                usbSerial.println(word);
            } else {
                usbSerial.println("ERROR");
            }
            command = "";
        } else if (command.length() < 16) {
            command += c;
        }
    }
}
