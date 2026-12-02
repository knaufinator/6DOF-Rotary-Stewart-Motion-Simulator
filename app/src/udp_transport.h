#pragma once
/*
 * UdpTransport — direct network HIL transport to the controller's own Ethernet.
 *
 *   UDP datagrams both ways, one COBS frame per datagram (the same frames the
 *   serial path writes). The app sends CMD and DATA18_SEQ motion; the ESP32
 *   answers with RESP/LOG/TEL frames to the address it last heard from. The
 *   app runs the normal FINGERPRINT handshake over this link.
 *
 * Implements the full ITransport superset so the existing HIL device-card UI
 * and pipeline code drive it unchanged. Serial-specific COBS decode counters
 * map to the received UDP frame counts.
 *
 * WSAStartup is owned by App() — this class does not init/teardown winsock.
 */

#include "transport.h"

#include <atomic>
#include <mutex>
#include <thread>
#include <string>
#include <vector>

class UdpTransport : public ITransport {
public:
    // host: the controller's address (IP or hostname). udp_port: its UDP port.
    UdpTransport(const char* host, int udp_port);
    ~UdpTransport() override;

    // ── ITransport ───────────────────────────────────────────────────
    bool isOpen() const override { return m_open.load(); }
    void close() override;

    bool write(const uint8_t* data, int len) override;   // raw UDP datagram
    bool sendCommand(const char* cmd) override;          // UDP COBS CH_CMD
    bool sendCobsData(const uint32_t raw[6], int bit_depth) override;  // DATA18_SEQ 0x08
    bool sendCobsDataRaw(const float raw[6]) override;                 // raw   0x07
    bool sendCobsCommand(const char* cmd) override;

    std::vector<std::string> drainLines() override;
    ESP32Telemetry getLatestTelemetry() const override;

    const char* portName() const override { return m_name; }
    int   rxBytes() const override { return m_rx_bytes.load(); }
    int   txBytes() const override { return m_tx_bytes.load(); }
    int   telemetrySeq() const override { return m_tel_seq.load(); }
    float telemetryRate() const override { return m_tel_rate.load(); }
    int   telemetryRejected() const override { return m_tel_rejected.load(); }

    void setCobsMode(bool v) override { m_cobs_mode = v; }
    bool isCobsMode() const  override { return m_cobs_mode; }
    int  cobsDelimiters() const override { return m_udp_rx_frames.load(); }
    int  cobsDecodeOk()   const override { return m_udp_rx_frames.load(); }
    int  cobsDecodeFail() const override { return m_cobs_fail.load(); }
    int  cobsTel()  const override { return m_cobs_tel.load(); }
    int  cobsResp() const override { return m_cobs_resp.load(); }
    int  cobsLog()  const override { return m_cobs_log.load(); }

    Kind kind() const override { return Kind::Network; }

    // ── Network-specific surface (used by the HIL device card) ──
    int  udpRxFrames() const { return m_udp_rx_frames.load(); }
    // MAC of the local adapter that routes to the host ("aa:bb:cc:dd:ee:ff"), empty if unknown.
    // Sent to the ESP32 as PEERMAC so it can answer without ARP (Wi-Fi hosts often never reply).
    const std::string& localMac() const { return m_local_mac; }

private:
    void udpReaderThread();                  // COBS frames back from the ESP32
    void handleFrame(const uint8_t* frame, int len);
    void ingestTelemetry(const uint8_t* bytes, int nb);

    // Receive side
    std::thread m_udp_reader;
    std::atomic<bool> m_udp_stop{false};
    std::atomic<int>  m_udp_rx_frames{0};
    std::atomic<int>  m_cobs_fail{0};
    uint16_t m_seq = 0;                      // DATA18_SEQ counter
    std::string m_local_mac;

    char m_name[64] = {};
    std::string m_host;
    int m_udp_port = 0;

    std::atomic<bool> m_open{false};
    bool m_cobs_mode = true;

    // UDP motion socket
    uintptr_t m_udp_sock = ~(uintptr_t)0;   // SOCKET; INVALID_SOCKET sentinel
    struct sockaddr_storage* m_udp_addr = nullptr;
    int m_udp_addr_len = 0;
    std::mutex m_udp_mutex;

    // Counters
    std::atomic<int> m_tx_bytes{0};
    std::atomic<int> m_rx_bytes{0};
    std::atomic<int> m_cobs_tel{0};
    std::atomic<int> m_cobs_resp{0};
    std::atomic<int> m_cobs_log{0};

    // Telemetry (CH_TEL frames from the ESP32)
    mutable std::mutex m_tel_mutex;
    ESP32Telemetry m_telemetry = {};
    std::atomic<int>   m_tel_seq{0};
    std::atomic<float> m_tel_rate{0.0f};
    std::atomic<int>   m_tel_rejected{0};
    double m_tel_times[16] = {};
    int    m_tel_time_idx = 0;

    // Line queue (resp/log text → app handleHilLine)
    std::mutex m_line_mutex;
    std::vector<std::string> m_line_queue;
};
