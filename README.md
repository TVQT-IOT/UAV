# UAV

Firmware Keil µVision cho hai STM32F103C8T6 Blue Pill giao tiếp qua nRF24L01. Một nút ở tay phát đổi giữa yêu cầu lên và hạ xuống. **Hiện chỉ thử chu trình với ESC ở mức dừng, chưa bay tự động.** BMP388 cung cấp độ cao tham khảo, không xác nhận chạm đất.

## Build

Mở [UAV.uvprojx](firmware/keil/UAV.uvprojx), chọn target rồi nhấn **F7**:

| Target | Bo đích | Vai trò |
|---|---|---|
| `NRF_RX` | Blue Pill trên drone | Nhận radio, mô phỏng cất/giữ/hạ, tính cân bằng nhưng không cho ARM |
| `NRF_TX` | Blue Pill ở tay bấm | Đọc nút, chống dội và phát radio |

Xem [sơ đồ đấu hai module, nút bấm và cách thử qua LED](docs/nrf24-guide.md). UART điều khiển, motor bench và sensor test không còn trong hai target. Các tệp chẩn đoán cũ được giữ làm tham khảo, không cần chúng để dùng firmware radio.

## Kiểm thử không cần phần cứng

Chạy `sh firmware/tests/run-host-tests.sh` trong Git Bash hoặc shell có GCC native. Các bài kiểm tra mô phỏng nút, gói trùng/cũ, mất liên kết, trạng thái hạ, giới hạn mixer và các giao dịch SPI của driver radio. Chúng không kiểm tra tín hiệu radio hoặc lực đẩy trên phần cứng.
