#pragma once
enum esp_line_endings_t { ESP_LINE_ENDINGS_CRLF, ESP_LINE_ENDINGS_CR, ESP_LINE_ENDINGS_LF };
inline esp_line_endings_t simulated_usb_rx_mode = ESP_LINE_ENDINGS_CR;
inline esp_line_endings_t simulated_usb_tx_mode = ESP_LINE_ENDINGS_CRLF;
inline void usb_serial_jtag_vfs_use_driver() {}
inline void usb_serial_jtag_vfs_set_rx_line_endings(esp_line_endings_t mode) {
    simulated_usb_rx_mode = mode;
}
inline void usb_serial_jtag_vfs_set_tx_line_endings(esp_line_endings_t mode) {
    simulated_usb_tx_mode = mode;
}
