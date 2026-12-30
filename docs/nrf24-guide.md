# Tay bấm và drone qua nRF24L01

Dùng **hai STM32F103C8T6 Blue Pill** và **hai nRF24L01**. Một Blue Pill đọc nút ở tay bấm, bo còn lại nhận radio trên drone. Không cần Raspberry Pi, Hercules hay UART để điều khiển.

> **Bản hiện tại chỉ thử chu trình, không bay thật.** Với BMP388, firmware không xác nhận được lúc chạm đất. `NRF_RX` luôn giữ xung ESC ở mức dừng; không có lệnh hoặc tùy chọn bật ARM trong target này. Hãy tháo toàn bộ cánh và ngắt nguồn ESC khi đấu dây, nạp hoặc debug.

## Đấu dây

Đấu giống nhau cho hai module radio, mỗi module nối với Blue Pill của nó:

| nRF24L01 | Blue Pill | Ghi chú |
|---|---|---|
| `VCC` | Nguồn 3,3 V ổn định | Không nối 5 V vào VCC |
| `GND` | GND | Chung với bo cùng đầu thu/phát |
| `CE` | `PB8` | Kéo xuống GND qua 10 kΩ để giữ thấp lúc reset |
| `CSN` | `PB9` | Kéo lên 3,3 V qua 10 kΩ để bỏ chọn lúc reset |
| `SCK` | `PB13` | SPI2 SCK |
| `MISO` | `PB14` | SPI2 MISO |
| `MOSI` | `PB15` | SPI2 MOSI |
| `IRQ` | Không nối | Firmware thăm dò FIFO |

Đặt tụ 100 nF và khoảng 10–47 µF sát chân nguồn radio; dùng dây ngắn. Nếu là bản PA/LNA, kiểm tra dòng nguồn 3,3 V đủ theo tài liệu module. Kiểm tra thứ tự chân từ nhãn trên chính module.

- **Tay bấm:** nút nhấn thường hở nối **`PA0` ↔ GND**. Phần mềm bật pull-up nội, nhấn đọc mức thấp. **Không đấu nút vào PA0 trên drone**: chân đó vẫn là PWM motor 1.
- **Drone:** ICM-20602 và BMP388 giữ ở **SPI1** (`PA5/PA6/PA7`), CS lần lượt `PB12` và `PB0`, theo [sơ đồ cảm biến](circuit-diagram.md). `PA0–PA3` vẫn đi ESC. Bản này dùng cấu hình bus cảm biến trong [spi_bus_Cfg.h](../firmware/src/bsp/spi_bus_Cfg.h), không chạy menu SPI SCAN lúc boot. Kiểm tra PB8/PB9 còn trống; nếu BMP388 đang đi dây theo phương án SPI2 cũ thì chuyển về SPI1 theo sơ đồ mới trước khi thử.
- Kênh và địa chỉ radio nằm trong [nrf24_Cfg.h](../firmware/src/radio/nrf24_Cfg.h). Hai đầu phải build cùng cấu hình. Nếu có cặp khác ở gần, cấu hình địa chỉ riêng cho từng cặp. ACK/CRC không xác thực danh tính thiết bị.

## Build và thử

1. Mở [UAV.uvprojx](../firmware/keil/UAV.uvprojx). Build `NRF_TX` cho tay bấm, `NRF_RX` cho drone. **Đừng nạp nhầm target.** Các file build ở các thư mục con `Objects/NRF_TX` và `Objects/NRF_RX`.
2. Ngắt nguồn ESC, tháo cánh. Đặt drone nằm phẳng, giữ yên lúc khởi động để hiệu chuẩn gyro và lấy áp suất mốc. Bật tay bấm với nút đang nhả. LED tay bấm sáng liên tục khi nhận ACK phần cứng; nhấp nháy khi không có ACK. ACK không có nghĩa drone đã chấp nhận cất lên.
3. Đợi LED drone nháy **1 lần mỗi cụm**. Bấm và nhả nút; để thử dễ quan sát, giữ mỗi lần bấm khoảng 150 ms rồi nhả. LED **2 nháy** khi tăng độ cao đặt, **3 nháy** khi giữ mốc thử 0,8 m. Đây là trạng thái của **đường độ cao tham chiếu**, không phải drone đã lên cao 0,8 m.
4. Bấm lần nữa khi đang lên hoặc giữ; LED **4 nháy** khi giảm độ cao đặt. Khi độ cao đặt về 0, LED **5 nháy**: đang đợi xác nhận chạm đất. BMP388 báo 0 không làm trạng thái này kết thúc. Để lặp lại bài thử khi chưa có cảm biến chạm đất, nhả nút rồi reset **drone**.

LED drone tắt khi cảm biến đã sẵn sàng nhưng chưa có liên kết và đang chờ. Nháy nhanh liên tục báo lỗi radio/cảm biến hoặc chu trình đã bị hủy vì thiếu dữ liệu. Khi debug, có thể xem `flight_monitor` trong Keil để đọc trạng thái, độ cao đo/đặt và bốn xung **dự kiến**. Xung dự kiến không được xuất ra ESC.

Tay bấm lặp mức nút đã chống dội qua vài gói để giảm nguy cơ mất một lần nhấn ngắn, nhưng không lưu hàng đợi các lần bấm cũ. Gói lặp/cũ không kéo dài phiên đang mở. Giữ nút, bật nguồn khi đang giữ nút hoặc nối lại sóng không tự tạo lần bấm mới. Mất radio trong lúc lên/giữ chuyển chu trình **mô phỏng** sang xuống và nối lại sóng không đảo chiều đang hạ. Mất mẫu cảm biến hủy mô phỏng. Đừng xem các hành vi này là đã xác nhận hạ cánh tự động trên khung thật.

## Trước khi làm bay thật

Cần kiểm chứng lại chiều phản hồi, thứ tự motor, ga treo và vòng hồi tiếp độ cao/tốc độ đứng. Cần cách xác nhận tiếp đất đáng tin cậy, chẳng hạn kết hợp cảm biến khoảng cách nhìn xuống với trạng thái chuyển động sau khi hiệu chuẩn. Không hạ bằng cách giảm ga theo một bộ đếm thời gian rồi tắt motor. Chế độ tự giữ ngang cũng không tự bù trôi vị trí nếu thiếu cảm biến chuyển động ngang.
