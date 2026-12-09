// QO-100 dish combiner, USB version: controls the PE43702 attenuator (path 1) and the PE44820 phase
// shifter (path 2) from serial commands. No Wi-Fi: the PC (combiner.py) does all the thinking.
//
//   ID        -> DISHCOMBINER-CTRL 1
//   A<0-127>  -> OK A<n>   attenuator word (0.25 dB per step, nominal)
//   P<0-255>  -> OK P<n>   phase shifter word (1.40625 degrees per step, nominal)
//   other     -> ERROR
#include <Arduino.h>
#include <HWCDC.h>
#include <SPI.h>

// PE43702 attenuator
constexpr int ATT_CLK_PIN = 0;
constexpr int ATT_DATA_PIN = 1;
constexpr int ATT_LE_PIN = 2;
// PE44820 phase shifter
constexpr int PHASE_CLK_PIN = 4;
constexpr int PHASE_SI_PIN = 5;
constexpr int PHASE_LE_PIN = 6;

constexpr const char *IDENTITY = "DISHCOMBINER-CTRL 1";

HWCDC usbSerial;

void writeAttenuator(uint8_t word) {
    digitalWrite(ATT_LE_PIN, LOW);
    SPI.beginTransaction(SPISettings(1000000, LSBFIRST, SPI_MODE0));
    SPI.transfer(word);  // attenuation word
    SPI.transfer(0x00);  // address word (this module needs 16 bits)
    SPI.endTransaction();
    delayMicroseconds(2);
    digitalWrite(ATT_LE_PIN, HIGH);
    delayMicroseconds(2);
    digitalWrite(ATT_LE_PIN, LOW);
}

void writePhaseShifter(uint8_t word) {
    digitalWrite(PHASE_LE_PIN, LOW);
    for (int bit = 0; bit < 13; ++bit) {
        bool value = bit < 8 ? ((word >> bit) & 1) : bit == 8 ? ((word >> 6) & 1) : false;  // OPT follows D6
        digitalWrite(PHASE_SI_PIN, value ? HIGH : LOW);
        delayMicroseconds(2);
        digitalWrite(PHASE_CLK_PIN, HIGH);
        delayMicroseconds(2);
        digitalWrite(PHASE_CLK_PIN, LOW);
    }
    delayMicroseconds(2);
    digitalWrite(PHASE_LE_PIN, HIGH);
    delayMicroseconds(2);
    digitalWrite(PHASE_LE_PIN, LOW);
}

void setup() {
    usbSerial.begin(115200);
    for (int pin : {ATT_CLK_PIN, ATT_DATA_PIN, ATT_LE_PIN, PHASE_CLK_PIN, PHASE_SI_PIN, PHASE_LE_PIN}) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    SPI.begin(ATT_CLK_PIN, -1, ATT_DATA_PIN, -1);
    writeAttenuator(0);
    writePhaseShifter(0);
}

// Handles one command line, such as "A40" or "P64".
void handle(const String &command) {
    if (command == "ID") {
        usbSerial.println(IDENTITY);
        return;
    }
    const char kind = command.length() > 1 ? command[0] : 0;
    bool valid = (kind == 'A' || kind == 'P') && command.length() <= 4;
    for (unsigned int i = 1; i < command.length(); ++i) {
        if (!isDigit(command[i])) valid = false;
    }
    const int word = valid ? command.substring(1).toInt() : 0;
    if (valid && kind == 'A' && word <= 127) writeAttenuator(word);
    else if (valid && kind == 'P' && word <= 255) writePhaseShifter(word);
    else {
        usbSerial.println("ERROR");
        return;
    }
    usbSerial.printf("OK %c%d\n", kind, word);
}

void loop() {
    static String command;
    static bool commandReceived = false;
    static unsigned long lastWelcome = 0;
    // Until the first command arrives, announce the controller so a serial monitor shows it is alive.
    if (!commandReceived && millis() - lastWelcome >= 2000) {
        lastWelcome = millis();
        usbSerial.println("Dish combiner controller ready");
        usbSerial.println("Commands: ID, A0-A127 (attenuator), P0-P255 (phase shifter)");
    }
    while (usbSerial.available()) {
        const char c = usbSerial.read();
        if (c == '\n') {
            command.trim();
            if (command.length() > 0) {
                commandReceived = true;
                handle(command);
            }
            command = "";
        } else if (command.length() < 16) {
            command += c;
        }
    }
}
