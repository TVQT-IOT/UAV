# Sơ đồ mạch UAV

**Firmware nRF24L01:** dùng sơ đồ bên dưới cho ESC và cảm biến SPI1; bỏ phần Raspberry Pi/UART và đấu radio SPI2 theo [sơ đồ radio và nút bấm](nrf24-guide.md#đấu-dây).

Đây là sơ đồ nguyên lý tham khảo dạng SVG, bố trí các module gọn hơn để chân và đường nối dễ theo dõi. Mở/xem sơ đồ bên dưới; phóng to để đọc tên chân. Đây chưa phải tệp dự án Proteus.

![Sơ đồ mạch UAV dùng STM32F103C8T6](assets/circuit-diagram.svg)

## Cách đọc sơ đồ

- Các dây SPI, CS và INT hiện được vẽ trực tiếp giữa module cảm biến và chân STM32 tương ứng. Dấu chấm trên dây là điểm nối nhánh; đoạn dây uốn vòng qua dây khác là giao cắt, không nối tại điểm giao.
- Đỏ là nguồn dương, xanh là tín hiệu, nét đậm là GND; nét đứt vàng là kết nối tùy chọn hoặc cần xác minh.
- Firmware Keil đấu đúng như hình SVG: hai cảm biến dùng chung SPI1 (`PA5` = SCK, `PA6` = MISO, `PA7` = MOSI), mỗi cảm biến có chân CS riêng.
- Pin firmware: `PB12` = CS ICM-20602, `PB1` = INT ICM; `PB0` = CS BMP388, `PB10` = INT BMP388. Bảng đầy đủ ở mục 5 của [tài liệu phần cứng](hardware-guide.md).
- Nguồn `+3V3` trong sơ đồ lấy từ regulator trên board STM32; xác nhận regulator đủ dòng cho hai module cảm biến. Nguồn 5 V của STM32 chỉ nối qua ngõ vào được board hỗ trợ.
- Hai chân `CS` tác động mức thấp; giữ chúng ở mức cao khi STM32 khởi động (ví dụ điện trở kéo lên 3,3 V nếu breakout chưa có sẵn) để tránh chọn nhầm cảm biến.
- Đường VBAT và GND chung được vẽ thành rail; LiPo 3S cấp cho ESC và các bộ hạ áp. Dùng nguồn 5 V phù hợp cho Raspberry Pi và board STM32; các cảm biến dùng 3,3 V theo yêu cầu module.
- Raspberry Pi giao tiếp với STM32 qua UART mức logic 3,3 V: TX nối chéo RX, RX nối chéo TX và chung GND.

## Giải thích lựa chọn kết nối

1. **Dùng chung SPI1:** hai cảm biến chung SCK/MISO/MOSI, tách bằng CS riêng, tiết kiệm chân STM32. Firmware tự đổi tốc độ SPI (≤ 1 MHz khi ghi thanh ghi cấu hình ICM, 4,5 MHz khi đọc dữ liệu).
2. **Tách đường nguồn:** ESC và động cơ gây dòng lớn, còn Pi/STM32 cần nguồn ổn định. Bộ hạ áp riêng giúp hạn chế sụt áp và nhiễu làm reset hệ thống.
3. **Nối chung mass:** các tín hiệu SPI, UART và điều khiển ESC cần chung mốc điện áp GND, kể cả khi nguồn dương được tạo bởi các bộ hạ áp khác nhau.
4. **Để hở chân `3Vo` BMP388:** trên breakout thường đây là đầu ra 3,3 V của regulator, không phải ngõ vào nguồn. Cấp `VIN` theo đúng tài liệu của breakout cụ thể.
5. **Chưa nối chân `VCC` của giắc ESC:** ý nghĩa và điện áp chân này phụ thuộc phiên bản ESC; chỉ nối sau khi kiểm tra tài liệu hoặc đo xác nhận. MAMBA F40 MK2 không có BEC, vì vậy không dùng chân này làm nguồn 5 V cho STM32.
6. **Chân `CURR` là tùy chọn:** chỉ đưa vào ADC sau khi xác nhận đây là ngõ ra analog và điện áp không vượt giới hạn ADC STM32.
7. **Mỗi motor là tải ba pha:** sơ đồ thể hiện ba dây pha từ ESC tới từng motor. Các biểu tượng M1–M4 được xếp thành hàng để sơ đồ gọn, không biểu thị vị trí vật lý trên khung. Đối chiếu pinout ESC và firmware để xác nhận đúng kênh motor.

## Lưu ý trước khi đấu thật

- Sơ đồ là phương án tham khảo vì chưa có model cụ thể của board STM32, breakout cảm biến, ESC và bộ hạ áp. Pinout vật lý có thể khác giữa các phiên bản.
- Ánh xạ `PA0–PA3` tới ESC là đề xuất phần mềm; xác nhận chân TIM, giao thức và số thứ tự motor trong firmware trước khi sử dụng.
- Các bộ hạ áp trong hình là khối chức năng. Chọn linh kiện thật có dải đầu vào phù hợp LiPo 3S, đủ dòng tải và đấu đúng chân theo datasheet; sơ đồ không cung cấp mạch chi tiết bộ nguồn.
- Kiểm tra dòng định mức của bộ hạ áp 5 V cho Raspberry Pi 4; không nối song song hai đầu ra nguồn.
- MAMBA F40 MK2 hỗ trợ pin 3–6S; khi dùng pin 6S, lắp tụ 470 µF / 35 V vào pad nguồn pin của ESC đúng cực như khuyến nghị nhà sản xuất.
- Xác minh mức logic và giao thức tín hiệu ESC, pinout đầu nối 8 pin và thứ tự motor trên ESC.
- Khi thử lần đầu, tháo cánh quạt; kiểm tra cực tính, điện áp các rail và chiều quay motor trước khi bay.
