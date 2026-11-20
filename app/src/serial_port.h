#pragma once
/*
 * Win32 Serial Port — COM port communication for HIL entities
 *
 * Features:
 *   - COM port enumeration via SetupAPI
 *   - Async reader thread (parses ASCII lines from ESP32)
 *   - Binary motion packet writer (0xAA 0x55 framing)
 *   - Telemetry parsing (TEL,a1..a6,p1..p6 lines)
 */

#include <string>
#include <vector>
#include <functional>
#include <thread>
#include <mutex>
#include <atomic>
#include <condition_variable>

#include "dev_log.h"
#include "cobs.h"
#include "transport.h"   // ITransport + ESP32Telemetry

// A detected COM port
struct ComPortInfo {
    std::string port;    // e.g. "COM3"
    std::string desc;    // e.g. "USB Serial Device (COM3)"
    // USB identity, read from device metadata only (the port is never opened).
    // vid/pid are -1 and serial is empty when the port is not a USB device or the
    // value is unknown (for example a USB device that reports no serial number).
    int vid = -1;        // e.g. 0x303A
    int pid = -1;        // e.g. 0x1001
    std::string serial;  // USB serial number string as Windows reports it, e.g. "10:BD:A3:53:8C:0C"
    std::string instance_id;  // device instance id of the port node, e.g. "USB\\VID_303A&PID_1001&MI_00\\7&..."
};

// Parse a Windows device instance id ("USB\\VID_303A&PID_1001\\10:BD:A3:53:8C:0C").
// Returns true when it is a USB id with a VID and a PID. `serial` is filled only from
// a device node that carries a real serial number: it stays empty for an interface
// node of a composite device ("&MI_00", the serial is on the parent) and for a
// Windows-generated id ("7&24F2BE17&0&0000").
bool ParseUsbInstanceId(const char* instance_id, int& vid, int& pid, std::string& serial);
// Serial number reduced to upper-case letters and digits ("10:bd:a3:53:8c:0c" ->
// "10BDA3538C0C"), so a USB serial string and a board fingerprint can be compared.
std::string NormalizeUsbSerial(const std::string& serial);
// True when the port is the USB device vid/pid and, if `serial` is not empty, has
// that serial number (compared normalised). A port whose identity is unknown never
// matches; neither does a requested serial that normalises to nothing.
bool ComPortMatchesUsb(const ComPortInfo& info, int vid, int pid, const char* serial);

class SerialPort : public ITransport {
public:
    SerialPort();
    ~SerialPort();

    // Enumerate available COM ports on the system
    static std::vector<ComPortInfo> enumerate();

    // Open/close
    bool open(const char* port, int baud = 115200);
    void close() override;
    bool isOpen() const override { return m_open.load(); }

    // Write raw bytes
    bool write(const uint8_t* data, int len) override;

    // Send a text command.
    // COBS mode: sent on CH_CMD frame. Fallback mode: appends 'X' terminator.
    bool sendCommand(const char* cmd) override;

    // COBS-framed motion send — always uses CH_DATA18 (18-byte 6x uint24 LE).
    // Values are masked to 18 bits on the wire regardless of configured bit depth.
    bool sendCobsData(const uint32_t raw[6], int bit_depth) override;
    // RAW motion send — CH_DATA_RAW (24-byte 6x float32 LE, pre-cueing).
    bool sendCobsDataRaw(const float raw[6]) override;
    bool sendCobsCommand(const char* cmd) override;   // string command on CH_CMD

    // Send a text command on the caller's thread: framed like sendCommand, then
    // written with a blocking WriteFile before the call returns, so no unprioritised
    // writer thread sits in the path. Bytes queued earlier by write()/sendCommand()
    // are written first, so the order on the wire is the order of the calls. Whole
    // frames never interleave with the writer thread or with another caller.
    // Callable from any thread; can block for the port write timeout (50 ms) per
    // write in progress. Returns true only when the whole command was written.
    bool sendCommandNow(const char* cmd) override;

    // TEST ONLY: mark the port open with `sink` in place of the device. No device
    // is opened or touched (so it is allowed in documentation mode); there is no
    // reader thread. The sink receives every write on the thread that performs it
    // and returns the number of bytes it took (less than len = short write,
    // negative = write failure, which closes the port like a WriteFile error).
    using TestSink = std::function<int(const uint8_t* data, int len)>;
    bool openSinkForTest(TestSink sink, const char* name = "test-sink");
    // Enable COBS framing mode (binary protocol uses this)
    void setCobsMode(bool v) override { m_cobs_mode = v; }
    bool isCobsMode() const  override { return m_cobs_mode; }

    // Latest telemetry (thread-safe read)
    ESP32Telemetry getLatestTelemetry() const override;

    // Connection info
    const char* portName() const override { return m_port_name; }
    int rxBytes() const override { return m_rx_bytes.load(); }
    int txBytes() const override { return m_tx_bytes.load(); }
    int telemetrySeq() const override { return m_telemetry.seq; }
    float telemetryRate() const override { return m_tel_rate.load(); }
    int telemetryRejected() const override { return m_tel_rejected.load(); }

    // COBS decode counters (device card diagnostics)
    int cobsDelimiters() const override { return m_cobs_delimiters.load(); }
    int cobsDecodeOk()   const override { return m_cobs_decode_ok.load(); }
    int cobsDecodeFail() const override { return m_cobs_decode_fail.load(); }
    int cobsTel()  const override { return m_cobs_tel.load(); }
    int cobsResp() const override { return m_cobs_resp.load(); }
    int cobsLog()  const override { return m_cobs_log.load(); }

    Kind kind() const override { return Kind::Serial; }

    // Line callback (optional — for logging raw lines to console)
    using LineCallback = std::function<void(const char* line)>;
    void setLineCallback(LineCallback cb) { m_line_cb = cb; }

    // When true, ALL non-TEL lines are enqueued (no rate limiting).
    // Used by test harness serial which needs every JSON response.
    void setEnqueueAll(bool v) { m_enqueue_all.store(v); }

    // Thread-safe line queue: reader thread pushes, main thread drains.
    // This replaces direct callback invocation to avoid data races.
    std::vector<std::string> drainLines() override;

private:
    void readerThread();
    void writerThread();
    void parseLine(const char* line);
    bool rawWrite(const uint8_t* data, int len);  // actual blocking WriteFile; caller holds m_io_mutex

    void* m_handle;  // HANDLE on Windows (INVALID_HANDLE_VALUE = -1)
    char m_port_name[32] = {};
    std::atomic<bool> m_open{false};
    std::thread m_reader;
    std::thread m_writer;
    std::atomic<bool> m_reader_stop{false};
    std::atomic<bool> m_writer_stop{false};

    // Async write queue
    std::mutex m_write_mutex;
    std::condition_variable m_write_cv;
    std::vector<uint8_t> m_write_pending;  // main thread appends here
    // Held around every device write (writer thread and sendCommandNow) and around
    // closing the handle. Lock order: m_io_mutex, then m_write_mutex.
    std::mutex m_io_mutex;
    std::vector<uint8_t> m_now_buf;        // sendCommandNow scratch, under m_io_mutex
    bool m_tx_short = false;               // last write was short (under m_io_mutex)
    TestSink m_test_sink;                  // set only by openSinkForTest

    mutable std::mutex m_tel_mutex;
    ESP32Telemetry m_telemetry = {};

    std::atomic<int> m_rx_bytes{0};
    std::atomic<int> m_tx_bytes{0};
    std::atomic<float> m_tel_rate{0.0f};
    std::atomic<int> m_tel_rejected{0};

    // Telemetry rate tracking
    double m_tel_times[16] = {};
    int m_tel_time_idx = 0;

    LineCallback m_line_cb;
    double m_last_line_cb_time = 0.0;
    std::atomic<bool> m_enqueue_all{false};

    // Thread-safe line queue (reader pushes, main thread drains)
    std::mutex m_line_queue_mutex;
    std::vector<std::string> m_line_queue;

    // COBS mode
    bool m_cobs_mode = false;
    // COBS decode counters — private; exposed via cobs*() accessors (ITransport).
    std::atomic<int> m_cobs_delimiters{0};  // 0x00 bytes seen
    std::atomic<int> m_cobs_decode_ok{0};   // successful decodes
    std::atomic<int> m_cobs_decode_fail{0}; // failed decodes
    std::atomic<int> m_cobs_tel{0};         // TEL frames
    std::atomic<int> m_cobs_resp{0};        // RESP frames
    std::atomic<int> m_cobs_log{0};         // LOG frames
    uint8_t m_cobs_acc[512];  // COBS accumulation buffer
    int m_cobs_pos = 0;
    void processCobsFrame(const uint8_t *data, int len);
    void parseBinaryTelemetry(const uint8_t *payload, int len);
};
