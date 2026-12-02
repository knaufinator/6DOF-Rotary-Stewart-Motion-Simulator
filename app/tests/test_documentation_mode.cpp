#include "automation.h"
#include "serial_port.h"
#include "udp_transport.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

int main() {
    int failures = 0;
    auto check = [&](bool ok, const char* name) {
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", name);
        if (!ok) ++failures;
    };
    // CTest sets this before the process starts. Abort rather than testing I/O
    // if the immutable guard was not enabled by the launcher.
    if (!IsDocumentationMode()) {
        std::fprintf(stderr, "Documentation mode required; no transport tests attempted\n");
        return 2;
    }
    _putenv_s("STEWART_DOCUMENTATION_MODE", "0");
    check(IsDocumentationMode(), "documentation policy cannot be disabled at runtime");
    check(SerialPort::enumerate().empty(), "no hardware port enumeration");
    SerialPort serial;
    check(!serial.open("COM_DOCS_TEST_ONLY", 115200), "serial open rejected before device access");
    check(!serial.isOpen(), "serial remains closed");
    UdpTransport network("invalid.docs.test", 4210);
    check(!network.isOpen(), "network transport remains closed without DNS/socket creation");
    check(!network.sendCommand("VERSION?"), "network command cannot send");
    check(network.txBytes() == 0 && serial.txBytes() == 0, "no transmitted bytes");

    // APP_PERFORMANCE_PLAN stage 1 (the serial reader now blocks on an overlapped read): the reader's framing, fed in
    // arbitrary chunks with no port (testFeed). ASCII lines split across reads, CR/LF, TEL parsed (not queued).
    {
        SerialPort s;
        s.setEnqueueAll(true);
        const char* a = "TEL,1,2,3,4,5,6\r\nVERSION:3.1\r";
        s.testFeed(reinterpret_cast<const uint8_t*>(a), 9);
        s.testFeed(reinterpret_cast<const uint8_t*>(a) + 9, (int)std::strlen(a) - 9);
        const char* b = "\nCONFIG:x=1\n";
        s.testFeed(reinterpret_cast<const uint8_t*>(b), (int)std::strlen(b));
        const std::vector<std::string> l = s.drainLines();
        check(l.size() == 2 && l[0] == "VERSION:3.1" && l[1] == "CONFIG:x=1", "ascii framing: lines split across reads");
        const ESP32Telemetry t = s.getLatestTelemetry();
        check(t.seq == 1 && t.angles[0] == 1.0f && t.angles[5] == 6.0f, "ascii framing: TEL parsed, not queued");
        // COBS mode: a RESP frame "OK" split across two reads; a short frame fails; delimiters counted.
        SerialPort c; c.setCobsMode(true);
        const uint8_t raw[3] = {COBS_CH_RESP, 'O', 'K'};
        uint8_t enc[16]; int n = cobs_encode(raw, 3, enc); enc[n++] = 0;
        c.testFeed(enc, 2); c.testFeed(enc + 2, n - 2);
        const uint8_t bad[] = {0x05, 'x', 0x00, 0x00};
        c.testFeed(bad, 4);
        const std::vector<std::string> r = c.drainLines();
        check(r.size() == 1 && r[0] == "OK" && c.cobsResp() == 1, "cobs framing: one RESP frame across reads");
        check(c.cobsDecodeFail() == 1 && c.cobsDelimiters() == 3, "cobs framing: a short frame fails, delimiters counted");
    }
    return failures ? 1 : 0;
}
