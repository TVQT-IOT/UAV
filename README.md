# UAV

Firmware STM32F103C8T6 dùng Keil µVision.

## Cấu trúc thư mục

```text
firmware/
├── keil/             # Project Keil, cấu hình debug và RTE
└── src/
    ├── app/          # Điểm vào, cấu hình chế độ và ứng dụng bay
    ├── bsp/          # Khởi tạo bo mạch, SPI và UART
    ├── control/      # AHRS và PID
    ├── diagnostics/  # Kiểm tra cảm biến và motor
    └── drivers/      # Driver ICM-20602, BMP388 và motor

docs/
├── hardware-guide.md # Hướng dẫn phần cứng và kiểm tra
├── circuit-diagram.md
└── assets/           # Hình sơ đồ mạch và sơ đồ chân ESC
```

## Build firmware

1. Mở [UAV.uvprojx](firmware/keil/UAV.uvprojx) trong Keil µVision và chọn target `test`.
2. Chọn chế độ bằng `APP_MODE` trong [app_Cfg.h](firmware/src/app/app_Cfg.h). Mặc định là `APP_MODE_SENSOR_TEST`.
3. Nhấn **F7** để build. Các tệp build nằm trong `firmware/keil/Objects/` và `firmware/keil/Listings/` và không được theo dõi bởi Git.

Xem [hướng dẫn phần cứng](docs/hardware-guide.md) và [sơ đồ mạch](docs/circuit-diagram.md) để biết thêm chi tiết.