# Tài liệu phần cứng UAV

Firmware hiện tại dùng [hai Blue Pill và nRF24L01](nrf24-guide.md). Sơ đồ motor, nguồn và chân cảm biến bên dưới vẫn dùng để đối chiếu. Hướng dẫn Raspberry Pi/UART, chế độ chẩn đoán và lệnh trong mục 5–7 mô tả **firmware cũ**, không có trong hai target `NRF_RX`/`NRF_TX`.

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

Vị trí theo hình in trên ESC MAMBA F40 MK2, nhìn từ trên xuống với đầu nối tín hiệu 8 pin ở bên trái. Tham khảo hình [sơ đồ chân ESC](assets/esc-pinout.png) và sơ đồ nhà sản xuất.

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

Xem [sơ đồ mạch](circuit-diagram.md) để tham khảo phương án nối cảm biến, ESC, nguồn và Raspberry Pi với STM32F103C8T6. Vị trí motor cần đọc theo hướng bo mạch trong hình ESC; pinout và cách đấu nối thực tế vẫn phải xác minh theo đúng phiên bản linh kiện.

## 5. Firmware Keil và chạy thử cảm biến ICM-20602 + BMP388

### 5.1. Chọn chế độ firmware

Mở [project Keil](../firmware/keil/UAV.uvprojx), sửa một dòng `APP_MODE` trong [app_Cfg.h](../firmware/src/app/app_Cfg.h), rồi Build (F7) và nạp bằng ST-Link:

| `APP_MODE` | Chức năng |
|---|---|
| `APP_MODE_SENSOR_TEST` (mặc định) | Test toàn bộ chức năng ICM-20602 và BMP388, xuất ra Hercules. Motor luôn giữ 1000 µs. |
| `APP_MODE_MOTOR_BENCH` | Chương trình thử motor/ESC (mục 6). |
| `APP_MODE_FLIGHT` | Bộ điều khiển cân bằng: lọc Mahony + PID tầng (mục 7). |

### 5.2. Đấu dây (theo [sơ đồ mạch](assets/circuit-diagram.svg))

| STM32F103C8T6 | ICM-20602 | BMP388 |
|---|---|---|
| PA5 (SPI1_SCK) | SCL/SPC | SCK |
| PA6 (SPI1_MISO) | SA0/SDO | SDO |
| PA7 (SPI1_MOSI) | SDA/SDI | SDI |
| PB12 | CS | – |
| PB0 | – | CS |
| PB1 | INT | – |
| PB10 | – | INT |
| 3V3 | VCC | VIN |
| GND | GND | GND |

UART: PA9 (TX) → RX của USB–UART 3,3 V, PA10 (RX) → TX, GND chung. Hercules: 115200 baud, 8-N-1. Để gõ lệnh, nhập một ký tự rồi bấm Send.

### 5.3. Bài test tự động khi khởi động

Đặt board nằm yên trên mặt phẳng rồi reset. Trước các bài test, firmware chạy **SPI SCAN**: thử ICM ở SPI mode 3/0 (hai tốc độ) và thử BMP trên SPI1 (PA5/6/7) và SPI2 (PB13/14/15), rồi tự chọn tổ hợp trả lời đúng. `FLIGHT` cũng tự dò khi khởi động; chỉ sửa `spi_bus_Cfg.h` nếu cần đổi cấu hình mặc định. Bài test mất khoảng 15 giây; mỗi mục in chi tiết và kết quả `PASS`/`FAIL`, cuối cùng in tổng kết.

| Mục | ICM-20602 | Mục | BMP388 |
|---|---|---|---|
| ICM-01 | Khởi tạo, `WHO_AM_I` = 0x12, đọc lặp ổn định | BMP-01 | Khởi tạo, `CHIP_ID` = 0x50 (BMP390 = 0x60) |
| ICM-02 | Ghi/đọc lại thanh ghi (kiểm tra MOSI) | BMP-02 | Soft reset, thanh ghi `ERR`/`EVENT` |
| ICM-03 | Đọc accel/gyro, \|a\| ≈ 1 g, dữ liệu không bị treo | BMP-03 | In 14 hệ số hiệu chuẩn NVM |
| ICM-04 | Cảm biến nhiệt độ | BMP-04 | Ghi/đọc lại thanh ghi |
| ICM-05 | Cờ `DATA_RDY`, đo tốc độ lấy mẫu (500 Hz) | BMP-05 | Đo một lần ở chế độ FORCED |
| ICM-06 | Chân ngắt INT → PB1 | BMP-06 | Chế độ NORMAL, đo ODR (50 Hz) |
| ICM-07 | Self-test của nhà sản xuất (so với OTP) | BMP-07 | Ngắt data-ready → PB10 |
| ICM-08 | Hiệu chuẩn bias gyro, đo nhiễu | BMP-08 | Bộ đếm `SENSORTIME` |
| ICM-09 | FIFO (gói 14 byte) | BMP-09 | Nhiễu áp suất khi tắt IIR và khi IIR = 15 |
| ICM-10 | 4 dải đo: ±2/4/8/16 g, ±250…2000 dps | BMP-10 | FIFO (khung P+T) |
| | | BMP-11 | Phát hiện cấu hình OSR/ODR sai |

Khi một mục `FAIL`, firmware in gợi ý. Ví dụ: `WHO_AM_I = 0xFF` thường do đứt dây MISO/CS; nếu chân INT không có xung, kiểm tra dây PB1/PB10.

### 5.4. Menu sau khi test

| Lệnh | Tác dụng |
|---|---|
| `h` | Hiện menu |
| `t` / `1` / `2` | Chạy lại toàn bộ test / chỉ ICM / chỉ BMP |
| `i` | Stream accel [g], gyro [dps], nhiệt độ (theo trục chip) |
| `b` | Stream áp suất, nhiệt độ, độ cao tuyệt đối/tương đối |
| `f` | Stream góc Roll/Pitch/Yaw (lọc Mahony), góc từ accel, độ cao đã lọc |
| `a` / `x` | Stream tất cả / dừng stream |
| `g` | Hiệu chuẩn gyro (giữ yên) |
| `l` | Hiệu chuẩn accel khi đặt phẳng; in giá trị để chép vào `ICM_ACCEL_BIAS_*` trong `icm_Cfg.h` |
| `r` | Đổi dải đo ICM |
| `z` | Lấy vị trí hiện tại làm độ cao 0 m |
| `c` | Bật/tắt định dạng CSV để vẽ đồ thị |
| `+` / `-` | Đổi tốc độ stream (5–50 Hz) |

Kiểm tra chiều trục bằng lệnh `f`: ngóc mũi lên thì Pitch phải dương, nghiêng cạnh phải xuống thì Roll phải dương. Nếu sai, sửa `AHRS_BODY_*` trong `ahrs_Cfg.h`. Mặc định giả định chip nằm phẳng, mặt chip hướng lên, mũi tên X hướng về mũi máy bay.

## 6. Chạy thử motor bằng Keil uVision

Target `test` trong [project Keil](../firmware/keil/UAV.uvprojx) phát PWM 50 Hz từ TIM2 tới bốn ESC. Tín hiệu PWM có độ rộng xung 1000–2000 µs; cấu hình thử bench giới hạn tối đa `BENCH_SAFE_MAX_PULSE_US` = 2000 µs, bước `BENCH_SAFE_STEP_US` = 10 µs (trong [motor_bench.c](../firmware/src/diagnostics/motor_bench.c)). Chọn `APP_MODE_MOTOR_BENCH` trong [app_Cfg.h](../firmware/src/app/app_Cfg.h). Build và nạp bằng ST-Link. ESC phải được cấu hình nhận PWM.

| Motor | Chân tín hiệu STM32 |
|---|---|
| 1 | PA0 |
| 2 | PA1 |
| 3 | PA2 |
| 4 | PA3 |

Nối dây tín hiệu ESC 1/2/3/4 lần lượt tới PA0/PA1/PA2/PA3. Nối GND tín hiệu STM32–ESC chung. UART1 dùng 115200 baud, 8-N-1: TX adapter → PA10/RX STM32, RX adapter → PA9/TX STM32, GND chung.

**Quy tắc UART chung cho MOTOR_BENCH và FLIGHT:** Đợi `READY`, gửi ký tự heartbeat `.` định kỳ (ví dụ mỗi 250 ms), rồi gửi `A` riêng để ARM. Chỉ heartbeat hợp lệ ngoài dòng PID mới gia hạn kết nối. Nếu trong 1000 ms không nhận heartbeat hợp lệ, có lỗi nhận/tràn UART, hoặc có lệnh STOP, firmware về xung dừng và khóa motor. Để chạy lại, đợi ít nhất 100 ms sau STOP, gửi heartbeat mới và `A` mới. Lệnh cũ trong hàng đợi không được dùng để chạy lại. Timeout và thời gian giữ STOP nằm trong [motor_Cfg.h](../firmware/src/drivers/motor_Cfg.h).

Lỗi mất heartbeat được xử lý bằng SysTick, còn STOP ưu tiên và lỗi RX được xử lý trong ngắt UART. Xung 1000 µs lên chân theo kỳ cập nhật PWM, không phải cắt nguồn ESC. Cơ chế này cần CPU và ngắt còn hoạt động; không thay cho đường ngắt công suất độc lập. Thử các trường hợp mất heartbeat và STOP bằng cách đo xung với **ESC ngắt nguồn** trước.

Lệnh MOTOR_BENCH:

| Lệnh | Tác dụng |
|---|---|
| `a` / `s` | Chọn thử cả bốn / thử riêng. Đổi lựa chọn khi đang ARM sẽ dừng và khóa motor. |
| `1`–`4` | Chọn motor thử riêng. Đổi lựa chọn khi đang ARM sẽ dừng và khóa motor. |
| `.` | Heartbeat; không tự chạy motor. |
| `A` | ARM khi đã có heartbeat mới. Chưa tăng xung cho đến khi nhận lệnh `+`. |
| `+` hoặc `=` | Chỉ khi ARM: lần đầu áp dụng ngưỡng đã đo; các lần sau tăng 10 µs. Giới hạn xung lớn nhất là 2000 µs. |
| `-` hoặc `_` | Chỉ khi ARM: giảm xung 10 µs; chế độ riêng dừng tại 1000 µs, còn chế độ `a` dừng cả bốn khi đã về ngưỡng khởi động hoặc thấp hơn một bước. |
| `K` / `k` / `0` / phím cách | STOP ưu tiên, đưa cả bốn kênh về xung dừng và khóa đến khi ARM lại. |

Khi khởi động, firmware giữ xung tối thiểu 1000 µs trong 2 giây để ESC nhận mức dừng; sau đó UART báo `UAV UART READY`. Lần tăng ga đầu ở chế độ `ALL` dùng các ngưỡng đo M1=1165, M2=1150, M3=1165, M4=1343 µs; những lần tăng/giảm tiếp theo dùng ramp tối đa 5 µs mỗi 5 ms lên và 10 µs mỗi 5 ms xuống. Telemetry mỗi 250 ms hiển thị `ARM`/`OFF` và xung hiện tại/mục tiêu trong phần mềm, không phải xung đo ở chân hay RPM. Các ngưỡng riêng ở chế độ bench là số đo thực nghiệm, không bảo đảm cùng RPM/lực đẩy và **không dùng để bay**.

Cấu hình clock hiện tại trong `system_stm32f10x.c` giả định thạch anh HSE 8 MHz để chạy CPU ở 72 MHz. Xác nhận tần số thạch anh trên đúng board và bảo đảm `HSE_VALUE` khớp; `SystemCoreClockUpdate()` tính theo cấu hình, không đo tần số thạch anh thực tế. Tín hiệu ESC phải là ngõ vào tương thích mức logic 3,3 V; không để tín hiệu bị kéo lên 5 V hoặc bị ESC đẩy ngược vào GPIO. Điện trở nối tiếp 100–330 Ω có thể giúp hạn chế dòng xung, nhưng không thay thế mạch chuyển mức/bảo vệ nếu tín hiệu vượt mức cho phép. Đi dây GND tín hiệu chung và tránh cho dòng motor công suất chạy qua đường mass logic. **Tháo toàn bộ cánh quạt, cố định khung và sẵn sàng ngắt pin trước khi cấp nguồn hoặc gửi lệnh chạy.** ESC MAMBA F40 MK2 không có BEC; dùng nguồn phù hợp riêng cho STM32/Raspberry Pi.

## 7. Chế độ cân bằng (`APP_MODE_FLIGHT`)

**Tháo toàn bộ cánh quạt và ngắt nguồn ESC khi kiểm tra logic hoặc dùng ST-Link để debug.** Breakpoint có thể dừng CPU nhưng không dừng bộ định thời PWM; khi đó lệnh STOP qua UART không được xử lý.

- Firmware vẫn mặc định build `APP_MODE_SENSOR_TEST`. Khi chọn `APP_MODE_FLIGHT`, cấu hình ban đầu trong [flight_Cfg.h](../firmware/src/app/flight_Cfg.h) là `FLIGHT_ALLOW_MOTOR_ARM = 0` (chỉ thử DRY-RUN) và `FLIGHT_ALLOW_STEERING = 0` (roll, pitch và tốc độ yaw đặt đều bằng 0). Tắt lệnh điều hướng **không** tắt hiệu chỉnh roll/pitch/yaw của PID.
- ICM tạo mẫu ở 500 Hz. Firmware thăm dò cờ dữ liệu mới khoảng mỗi 1 ms và chỉ cập nhật Mahony, PID và mixer khi có mẫu mới. Xung PWM của ESC chạy ở 400 Hz; TIM2 chốt cả bốn xung của một bộ lệnh vào cùng khung. Mỗi motor dùng cùng một dải xung; mixer giảm phần hiệu chỉnh theo cùng tỷ lệ khi không còn đủ biên, thay vì cắt riêng từng motor.
- Ga chung tăng có giới hạn tốc độ; PID tăng dần quyền hiệu chỉnh từ idle thay vì bật đột ngột ở một mức ga. Telemetry `thr` báo ga yêu cầu/ga sau giới hạn tốc độ; `gap_max` báo khoảng cách lớn nhất giữa các mẫu IMU đã dùng kể từ dòng trước. STOP không qua giới hạn tốc độ.
- **Điều kiện ARM:** ngoài cấu hình cho phép ARM, cần hiệu chuẩn gyro thành công, có mẫu IMU mới và dữ liệu gia tốc gần 1 g, roll/pitch trong 20°, ga bằng 0 và heartbeat còn hiệu lực. Vòng điều khiển DISARM nếu không có mẫu mới 20 ms; SysTick cũng ngắt nếu không có bản cập nhật PWM trong 25 ms khi CPU vẫn phục vụ ngắt. Lỗi RX, mất heartbeat, nghiêng quá giới hạn đủ lâu hoặc ga bằng 0 quá 15 s cũng sẽ DISARM. DISARM là **đưa xung về mức dừng**, không phải hạ cánh tự động.
- **Thứ tự motor:** M1 trước-phải, M2 trước-trái, M3 sau-phải, M4 sau-trái (mục 1.2). Chiều quay khai báo trong [flight_Cfg.h](../firmware/src/app/flight_Cfg.h) (mặc định kiểu “props in”).

| Lệnh | Tác dụng |
|---|---|
| `.` | Heartbeat; gửi định kỳ sau `FLIGHT UART READY`. |
| `A` | Yêu cầu ARM; bị khóa trong cấu hình DRY-RUN mặc định. |
| `K` / `k` / `0` / phím cách | STOP và khóa motor. Trong dòng PID lúc DISARM, `0` và phím cách vẫn là ký tự nhập liệu. |
| `+` / `-` / `m` | Ga ±1% / ga = 0. Khi ARM, ga 0 vẫn có xung idle; `m` không thay cho STOP. |
| `w` `s` / `a` `d` / `q` `e` / `x` | Chỉ khi `FLIGHT_ALLOW_STEERING = 1`: đổi góc pitch / roll / tốc độ yaw đặt, hoặc đưa các giá trị đặt về 0. |
| `T` | DRY-RUN: tính và hiển thị xung dự kiến, không ra lệnh quay motor. |
| `c` / `l` / `z` | Hiệu chuẩn gyro khi giữ yên / hiệu chuẩn accel khi đặt phẳng / đặt lại mốc độ cao khi BMP có mẫu hợp lệ. |
| `#RP kp ki kd`, `#Y kp ki kd`, `#A kp`, `#?` | Chỉnh hoặc xem PID khi DISARM (nhấn Enter để gửi). Dấu chấm trong giá trị PID không phải heartbeat. Các giới hạn nhập không bảo đảm bộ hệ số ổn định trên khung thật. |

### Kiểm tra lần lượt, chưa cần bay

1. Trong `SENSOR_TEST`, kiểm tra dữ liệu IMU và chiều các trục. Đặt thân nằm ngang khi hiệu chuẩn accel; nếu gyro báo chưa hiệu chuẩn, đặt khung đứng yên rồi thử lại với `c` trong `FLIGHT`.
2. Chọn `APP_MODE_FLIGHT`, giữ khóa ARM, giữ nguồn ESC ngắt và bật `T`. Đợi `IMU=OK`. Nhấc mũi lên thì hai motor sau phải được yêu cầu tăng so với hai motor trước; hạ bên phải thì hai motor phải phải tăng so với hai motor trái. Nhấn `K` để kết thúc. Đây là kiểm tra **chiều phản hồi** từ dữ liệu và xung dự kiến, không phải kiểm tra lực đẩy.
3. Trước khi cân nhắc cho phép ARM, xác nhận đúng dây, thứ tự, chiều quay từng motor và dải xung của ESC trên khung thật, với cánh đã tháo. Đặc biệt kiểm tra sự chênh lệch ngưỡng bắt đầu quay của M4. Không lấy các xung đo ở `MOTOR_BENCH` làm bù lực đẩy. Xung bằng nhau cũng không chứng minh lực đẩy bằng nhau; nếu phản ứng còn lệch rõ, xử lý phần cứng/ESC trước khi thử với cánh. Không đổi gain chỉ dựa vào DRY-RUN.

`h` chỉ là độ cao tương đối để quan sát và hiện `NA` nếu thiếu mốc hoặc dữ liệu IMU/BMP không còn mới. Chế độ này **chưa tự giữ độ cao hay vị trí ngang**. Giai đoạn tiếp theo là đo độ cao/tốc độ đứng đủ tin cậy và kiểm tra ga treo trên khung đã ổn định. Muốn đứng yên không trôi ngang còn cần tham chiếu vị trí/vận tốc ngang, chẳng hạn optical flow kết hợp cảm biến khoảng cách khi bay thấp trong nhà, hoặc GNSS ngoài trời.
