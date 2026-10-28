# Tài liệu phần cứng UAV

## 1. Sơ đồ chân ESC 4-in-1

### 1.1. Đầu nối 8 pin

Nhìn trực diện vào đầu nối 8 pin, thứ tự chân từ trái sang phải:

| Vị trí | Tín hiệu | Mô tả |
|---:|---|---|
| 1 | GND | Mass |
| 2 | VCC | Nguồn |
| 3 | 1 | Tín hiệu điều khiển motor 1 |
| 4 | 2 | Tín hiệu điều khiển motor 2 |
| 5 | 3 | Tín hiệu điều khiển motor 3 |
| 6 | 4 | Tín hiệu điều khiển motor 4 |
| 7 | NC | Không kết nối |
| 8 | CURR | Tín hiệu đo dòng điện tiêu thụ của ESC |

### 1.2. Vị trí motor

| Motor | Vị trí |
|---|---|
| Motor 1 | Phía trên bên phải |
| Motor 2 | Phía trên bên trái |
| Motor 3 | Phía dưới bên phải |
| Motor 4 | Phía dưới bên trái |

Vị trí theo hình in trên ESC MAMBA F40 MK2, nhìn từ trên xuống với đầu nối tín hiệu 8 pin ở bên trái. Tham khảo hình [Cau_Hinh_Chan_ESC.png](./Cau_Hinh_Chan_ESC.png) và sơ đồ nhà sản xuất.

## 2. Linh kiện của UAV

| Linh kiện | Số lượng | Ghi chú |
|---|---:|---|
| STM32 | 1 | STM32F103C8T6 |
| Raspberry Pi | 1 | Raspberry Pi 4 |
| ICM-20602 | 1 | Cảm biến gia tốc và con quay hồi chuyển |
| BMP388 | 1 | Cảm biến áp suất, dùng để ước lượng độ cao |
| Động cơ | 4 | X-nova Smooth Line 2207, 1850 KV |
| ESC 4-in-1 | 1 | MAMBA F40 MK2, BLHeli_S CH40, DShot300/600, 3–6S LiPo, không có BEC |
| Pin LiPo 3S | 1 |  |
| Cánh quạt | 4 |  |
| Mạch nguồn 5 V | 1 |  |

## 3. Kết nối cảm biến với STM32F103C8T6

Các bảng dưới đây mô tả chức năng chân trên module cảm biến. Chúng không chỉ định chân GPIO cụ thể trên STM32; cần đối chiếu sơ đồ đấu dây của dự án trước khi kết nối.

### 3.1. ICM-20602
https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000176-icm-20602-v1.1.pdf#:~:text=3%20mm%20x%203%20mm%20x%200.75%20mm,I2C%20and%20high%20speed%20SPI%20at%2010%20MHz.

Các nhãn chân có thể khác đôi chút tùy module. Bảng dưới đây dùng các nhãn thường gặp trên breakout ICM-20602.

| Chân | Chức năng |
|---|---|
| VCC | Chân cấp nguồn cho module; dùng đúng mức điện áp được module hỗ trợ. |
| GND | Mass chung với STM32. |
| SCL/SPC | Xung clock I²C (SCL) hoặc xung clock SPI (SPC/SCK). |
| SDA/SDI | Dữ liệu I²C hai chiều (SDA) hoặc dữ liệu vào SPI (SDI). |
| SA0/SDO | Trong chế độ I²C, chọn bit địa chỉ thấp nhất: SA0 = 0 cho địa chỉ 7-bit `0x68`, SA0 = 1 cho `0x69`. Trong chế độ SPI, SDO là dữ liệu đầu ra từ cảm biến. |
| CS | Chọn giao tiếp SPI khi ở mức LOW. Khi dùng I²C, giữ CS ở mức HIGH theo yêu cầu của cảm biến/module. |
| INT | Ngõ ra ngắt; có thể báo sự kiện như dữ liệu đo mới để STM32 đọc đúng thời điểm. |
| FSYNC | Ngõ vào đồng bộ khung/tín hiệu ngoài; thường không cần dùng trong ứng dụng đọc gia tốc và vận tốc góc cơ bản. |

### 3.2. BMP388
https://cdn-learn.adafruit.com/downloads/pdf/adafruit-bmp388.pdf

Danh sách dưới đây theo các nhãn `VIN`, `3Vo`, `GND`, `SCK`, `SDO`, `SDI`, `CS` và `INT` trên module. Thứ tự vị trí vật lý có thể khác giữa các phiên bản breakout.

| Chân | Chức năng |
|---|---|
| VIN | Ngõ vào cấp nguồn cho module; sử dụng trong dải điện áp được nhà sản xuất module quy định. |
| 3Vo | Ngõ ra nguồn 3,3 V từ bộ ổn áp trên module. Đây là ngõ ra, không dùng thay cho VIN. |
| GND | Mass chung với STM32. |
| SCK | Xung clock SPI (SCK) hoặc xung clock I²C (SCL). |
| SDO | Dữ liệu đầu ra SPI. Khi dùng I²C, chân này chọn địa chỉ: nối LOW để dùng địa chỉ 7-bit `0x76`, hoặc HIGH để dùng `0x77`. |
| SDI | Dữ liệu vào SPI (SDI) hoặc dữ liệu I²C hai chiều (SDA). |
| CS | Chân chọn SPI, tác động ở mức LOW. Khi dùng I²C, giữ CS ở mức HIGH theo yêu cầu của cảm biến/module. |
| INT | Ngõ ra ngắt có thể cấu hình, ví dụ để báo dữ liệu mới hoặc sự kiện do cảm biến hỗ trợ. |

BMP388 hỗ trợ SPI và I²C. Khi đấu nối, chọn một giao tiếp và nối các chân tương ứng; không nhầm tên chân theo SPI với chức năng tương đương của chúng trong I²C.

## 4. Sơ đồ mạch tham khảo

Xem [circuit diagram.md](./circuit%20diagram.md) để tham khảo phương án nối cảm biến, ESC, nguồn và Raspberry Pi với STM32F103C8T6. Vị trí motor cần đọc theo hướng bo mạch trong hình ESC; pinout và cách đấu nối thực tế vẫn phải xác minh theo đúng phiên bản linh kiện.

## 5. Tham khảo kết nối SPI cho BMP388 và ICM-20602

Bảng dưới đây ghi lại kết nối của bài test cảm biến; driver `sensor_test.c` được dùng bởi target `2 - ICM BMP` ở mục 6.

| STM32F103C8T6 | Nối tới |
|---|---|
| PA5 (SPI1_SCK) | SCL/SPC của ICM-20602 |
| PA6 (SPI1_MISO) | SA0/SDO của ICM-20602 |
| PA7 (SPI1_MOSI) | SDA/SDI của ICM-20602 |
| PB12 | CS của ICM-20602 |
| PB13 (SPI2_SCK) | SCK của BMP388 |
| PB14 (SPI2_MISO) | SDO của BMP388 |
| PB15 (SPI2_MOSI) | SDI của BMP388 |
| PB0 | CS của BMP388 |
| PA9 (USART1_TX) | RX của bộ chuyển USB–UART 3,3 V |
| PA10 (USART1_RX) | TX của bộ chuyển USB–UART 3,3 V |
| GND | GND chung |

Trong bài test cảm biến, ICM dùng SPI1 và BMP388 dùng SPI2 độc lập; các dây SCK/MISO/MOSI của hai cảm biến không nối chung. Driver ICM trong `icm.c`/`icm.h` dùng SPI mode 0, tự khởi tạo chân PA5/PA6/PA7 và CS PB12, reset cảm biến rồi kiểm tra `WHO_AM_I`. Gọi `ICM_Init()` một lần khi khởi động, sau đó gọi `ICM_Read()` để lấy gia tốc theo g, gyro theo °/s và nhiệt độ theo °C; `ICM_ReadRaw()` trả về dữ liệu ADC thô. Kiểm tra giá trị trả về là `ICM_OK` trước khi sử dụng dữ liệu.

- BMP388 phải trả về chip ID `0x50`.
- ICM-20602 phải trả về `WHO_AM_I = 0x12`.
- Cấu hình ICM-20602 ở dải gia tốc ±2 g và con quay ±250 °/s; giá trị in ra là `Accel [g]`, `Gyro [dps]` và `Temperature [C]`.
- Khi để yên trên mặt phẳng, một trục gia tốc thường gần ±1 g tùy chiều đặt cảm biến; các trục gyro nên gần 0 °/s. Nghiêng hoặc xoay cảm biến để xác nhận số đo thay đổi.

Nếu ID không khớp, kiểm tra nguồn và GND chung, dây SPI, chân CS, mức logic 3,3 V và chế độ SPI. Xác nhận đúng model cảm biến/module trước khi kết luận thiết bị hỏng. Không nối chân VCC của bộ USB–UART nếu board đã có nguồn.

## 6. Ba bài test bằng Keil uVision

Mở `UAV.uvprojx`, chọn target cần kiểm tra rồi Build và nạp bằng ST-Link. Ba target dùng chung UART1 ở 115200 baud (PA9 TX, PA10 RX):

| Target | Chức năng |
|---|---|
| `1 - Motor don` | Bài test PWM 50 Hz cũ, chỉ phát mức tối thiểu tới PA0. |
| `2 - ICM BMP` | Đọc ICM-20602 và BMP388 trên hai bus SPI riêng. |
| `3 - Dong bo 4 motor` | Phát DShot300 đồng bộ tới bốn ESC qua PA0–PA3; điều khiển mức ga thử bằng UART. |

### Target 1: bài test PWM cũ

Target 1 giữ nguyên bài test PWM cũ: PA0 phát 50 Hz ở 1000 µs. Target này không dùng DShot; ưu tiên target 3 cho ESC MAMBA F40 MK2.

### Target 3: chạy thử DShot300 đồng bộ bốn motor

Target 3 liên tục gửi các khung DShot300 cùng một giá trị ga tới PA0–PA3 (Motor 1–4); giá trị 0 được gửi lặp khi dừng. Sau khi nạp firmware, mở UART1 ở 115200 baud, 8-N-1; firmware gửi lệnh dừng trong 3 giây. Khi có thông báo `Ready`, gửi:

| Lệnh | Tác dụng |
|---|---|
| `s` | Đặt cả bốn motor ở giá trị DShot 100 để bắt đầu thử. |
| `+` | Tăng 25 giá trị DShot đồng thời, tối đa 500. Từ mức 100 cần 16 lần nhấn để tới mức 500. |
| `-` | Giảm 25; khi xuống dưới 48 thì dừng motor. |
| `0` | Gửi lệnh dừng tới cả bốn motor. |

Nếu không nhận thêm lệnh trong 10 giây, firmware tự gửi lệnh dừng. Gửi lệnh qua USB–UART 3,3 V: TX adapter → PA10/RX STM32, RX adapter → PA9/TX STM32, GND chung. Mức ga cần để motor bắt đầu quay tùy motor, ESC và cấu hình BLHeli_S; nếu mức 100 chưa quay, tăng từng bước bằng `+`. Bài test không đo RPM và không phải firmware điều khiển bay.

### Target 2: cảm biến

Target này đọc ICM-20602 trên SPI1 (`PA5/PA6/PA7`, CS `PB12`) và BMP388 trên SPI2 (`PB13/PB14/PB15`, CS `PB0`). Kết quả được in mỗi 100 ms qua UART1. Giá trị áp suất và nhiệt độ BMP là số đếm ADC thô, chưa hiệu chuẩn sang đơn vị vật lý.

Với bài motor, nối chung GND giữa STM32 và ESC, kiểm tra đúng chân tín hiệu; không cấp nguồn motor từ GPIO. ESC MAMBA F40 MK2 không có BEC, nên cần nguồn 5 V riêng phù hợp cho STM32 và Raspberry Pi. ESC hỗ trợ pin 3–6S; nếu dùng pin 6S, lắp tụ 470 µF / 35 V đúng cực vào pad nguồn pin của ESC như khuyến nghị nhà sản xuất. **Tháo toàn bộ cánh quạt và cố định motor/khung trước khi cấp nguồn hoặc gửi lệnh chạy.** Target 3 giới hạn ga DShot ở 500 cho thử bench; xác nhận đúng firmware, cấu hình arm và thứ tự đầu ra ESC trước khi thử. Đây không phải firmware điều khiển bay.
