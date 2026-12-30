# UAV

Firmware C cho hai bo **STM32F103C8T6 Blue Pill** giao tiếp qua **nRF24L01**. Một bo làm tay bấm, bo còn lại nhận tín hiệu và mô phỏng chu trình lên, giữ độ cao và hạ. Mục tiêu hiện tại là kiểm tra liên kết radio, logic chuyển trạng thái và kết quả tính toán của bộ điều khiển.

> **Chỉ thử trên bàn, không bay tự động.** `NRF_RX` không cho ARM và giữ tín hiệu ESC ở mức dừng. Firmware chưa xác nhận được chạm đất; các xung điều khiển tính thử không được gửi tới ESC.

## Kiến trúc

| Target Keil | Bo đích | Vai trò |
| --- | --- | --- |
| `NRF_TX` | Blue Pill ở tay bấm | Phát `SAFE` lúc khởi động, sau đó gửi mức nút đã chống dội định kỳ và khi mức đó thay đổi. |
| `NRF_RX` | Blue Pill trên mô hình | Kiểm tra gói radio, nhận biết lần bấm mới, theo dõi liên kết và cập nhật chu trình mô phỏng. |

Trên bo thu, firmware dùng gia tốc và vận tốc góc từ **ICM-20602** để ước lượng tư thế. Nó kết hợp gia tốc theo trục đứng với áp suất từ **BMP388** để ước lượng độ cao tương đối so với mốc lúc khởi động. Bộ PID tư thế và mixer Quad X tính thử giá trị cho bốn động cơ. Độ cao ước lượng và độ cao tham chiếu không điều khiển ga trong bản này.

## Bắt đầu

### Chuẩn bị phần cứng

- Hai Blue Pill STM32F103C8T6, hai module nRF24L01 và một nút nhấn thường hở cho bo phát. Cấp **3,3 V**, không cấp 5 V vào VCC của radio.
- Để thử đủ chu trình, bo thu cần cả ICM-20602 và BMP388. Hai cảm biến dùng **SPI1**; radio trên mỗi bo dùng **SPI2**. Nút bấm chỉ nối vào bo phát.
- Xem [hướng dẫn nRF24: đấu dây, nút bấm và LED](docs/nrf24-guide.md). **Tháo cánh và ngắt nguồn ESC** khi đấu dây, nạp, debug và thử trên bàn.

### Build trong Keil µVision

1. Chuẩn bị Keil MDK/µVision với **Arm Compiler 5**. Cấu hình hiện tại ghi ARMCC 5.06 update 6 (build 750), pack `Keil::STM32F1xx_DFP` 2.4.1 và `ARM::CMSIS` 5.6.0. Dùng các phiên bản này để khớp với cấu hình đã lưu.
2. Mở [UAV.uvprojx](firmware/keil/UAV.uvprojx), chọn `NRF_TX` hoặc `NRF_RX` rồi nhấn **F7**. Cả hai target chọn thiết bị `STM32F103C8`; không cần đổi `APP_MODE` để chuyển vai trò.
3. Build riêng từng target. Tính từ thư mục chứa project Keil, đầu ra tương ứng là `Objects/NRF_TX/Button_TX.axf` và `Objects/NRF_RX/UAV_RX.axf`. Cấu hình mặc định không tạo HEX.
4. Chọn đúng target và bo đang kết nối rồi dùng **Flash → Download** để nạp. Nếu dùng ST-LINK khác với bộ nạp đã lưu trong project, chọn lại trong **Options for Target → Debug → Settings**. Nạp `NRF_TX` cho tay bấm và `NRF_RX` cho bo thu.

### Thử trên bàn

Đặt bo thu nằm phẳng và giữ yên khi bật để firmware hiệu chuẩn gyro và lấy mốc áp suất. Bật tay bấm khi nút đang nhả. LED tay bấm sáng liên tục khi có ACK phần cứng, nhấp nháy khi không có ACK. **ACK chỉ xác nhận gói đã đến radio bên thu**, không có nghĩa ứng dụng đã chấp nhận yêu cầu lên.

Đợi LED bo thu nháy một lần mỗi cụm rồi bấm và nhả nút. Bo thu phải thấy nút đã nhả trước khi tính một lần bấm mới; giữ nút không lặp lệnh, kể cả khi kết nối lại. Nếu bo thu đang chờ và cảm biến đã sẵn sàng nhưng chưa có liên kết, LED tắt. Nháy nhanh báo lỗi hoặc dữ liệu chưa sẵn sàng. Xem [hướng dẫn thử qua LED](docs/nrf24-guide.md#build-và-thử) để biết trình tự đầy đủ.

## Chu trình mô phỏng ở bo thu

| Trạng thái | LED bo thu | Hành vi |
| --- | --- | --- |
| `IDLE` | 1 nháy mỗi cụm khi sẵn sàng | Chờ lần bấm hợp lệ. Để bắt đầu, bo cần gần nằm ngang, độ lớn gia tốc gần 1 g và dữ liệu IMU, độ cao còn mới. |
| `CLIMB` | 2 nháy | Tăng dần **độ cao tham chiếu** tới 0,8 m. |
| `HOLD` | 3 nháy | Giữ mốc tham chiếu 0,8 m. Trạng thái này không có nghĩa bo thu đã lên tới độ cao đó. |
| `DESCEND` | 4 nháy | Bấm lần nữa khi đang `CLIMB` hoặc `HOLD` để bắt đầu giảm độ cao tham chiếu. |
| `WAIT_GROUND` | 5 nháy | Khi **độ cao tham chiếu** về 0, chờ xác nhận chạm đất. Bản hiện tại không có xác nhận này nên không tự về `IDLE`. Nhả nút rồi reset bo thu để lặp bài thử. |

**Mất liên kết hoặc dữ liệu:** Nếu không có gói mới hợp lệ trong 300 ms khi đang `CLIMB` hoặc `HOLD`, bo thu yêu cầu chuyển sang `DESCEND` mô phỏng. Gói trùng hoặc cũ không kéo dài thời gian liên kết; có sóng trở lại không đảo chiều chu trình đang hạ. Nếu dữ liệu IMU hoặc độ cao quá hạn trong khi chạy, firmware hủy chu trình và vào `FAULT` thay vì tiếp tục với số đo cũ.

**Xem trong Keil:** Thêm biến [flight_monitor](firmware/src/app/flight.h) vào cửa sổ Watch để xem `phase`, `link_ok`, `imu_ok`, góc roll/pitch, độ cao ước lượng `height_m` và mốc đặt `height_reference_m`. Nếu `height_ok` bằng 0 thì `height_m` hiển thị 0 vì dữ liệu không hợp lệ, không phải vì đã chạm đất. `preview_us[4]` là các xung tính thử, **không phải** tín hiệu đang xuất ra ESC.

## Kiểm thử không cần phần cứng

Từ thư mục gốc repo, chạy trong Git Bash hoặc shell có `sh` và GCC native trong `PATH`:

```sh
sh firmware/tests/run-host-tests.sh
```

Git Bash không tự cung cấp GCC. Nếu dùng trình biên dịch khác tương thích, có thể chỉ định qua `CC`; không dùng compiler sinh mã ARM để chạy test trên máy tính. Nếu `sh` báo lỗi ở dòng `set -eu` trên Windows, kiểm tra script đang dùng đuôi dòng **LF** thay vì CRLF.

| Bộ kiểm thử | Phạm vi |
| --- | --- |
| [Logic radio và chu trình](firmware/tests/flight_test.c) | Chống dội nút, gói lỗi/trùng/cũ, hết hạn liên kết, chuyển trạng thái lên–giữ–hạ, lỗi cảm biến, chiều hiệu chỉnh tư thế và giới hạn mixer. |
| [Driver nRF24](firmware/tests/nrf24_test.c) | Khởi tạo, đọc/ghi payload, ACK, lỗi SPI và thời hạn gửi qua SPI giả lập. |

Host test không thay thế build bằng Keil hay kiểm tra đấu dây, liên kết RF thật, số đo cảm biến, PWM/ESC hoặc khả năng bay.

## Cấu trúc mã nguồn

| Thư mục | Nội dung |
| --- | --- |
| [firmware/keil/](firmware/keil/) | Project µVision, hai target và cấu hình startup/debug. |
| [firmware/src/app/](firmware/src/app/) | Điểm vào ứng dụng, vòng lặp bo thu và dữ liệu giám sát. Ngưỡng chu trình nằm trong [flight_Cfg.h](firmware/src/app/flight_Cfg.h). |
| [firmware/src/radio/](firmware/src/radio/) | Driver nRF24, vòng lặp tay bấm và logic phiên/gói tin. Hai đầu phải dùng cùng cấu hình kênh và địa chỉ trong [nrf24_Cfg.h](firmware/src/radio/nrf24_Cfg.h). |
| [firmware/src/control/](firmware/src/control/) | Ước lượng tư thế (AHRS), PID, mixer và logic mô phỏng độ cao. |
| [firmware/src/bsp/](firmware/src/bsp/) và [firmware/src/drivers/](firmware/src/drivers/) | Cấu hình bo và bus SPI; driver IMU, BMP388 và đầu ra ESC. |
| [firmware/tests/](firmware/tests/) | Mã kiểm thử và script chạy trên máy tính. |
| [docs/](docs/) | Hướng dẫn phần cứng và các tài liệu tham khảo. |

## Tài liệu phần cứng

- [Hướng dẫn nRF24](docs/nrf24-guide.md) là tài liệu chính cho `NRF_TX` và `NRF_RX`: dùng để đấu radio/nút bấm, build và đọc LED.
- [Sơ đồ mạch](docs/circuit-diagram.md) dùng để đối chiếu cảm biến, ESC và nguồn. Sơ đồ tham khảo chưa vẽ nRF24L01; phần Pi/UART không thuộc cấu hình điều khiển radio hiện tại.
- [Hướng dẫn phần cứng cũ](docs/hardware-guide.md) và các tệp chẩn đoán được giữ để tham khảo. Menu UART, motor bench và sensor test không được build trong hai target radio.
