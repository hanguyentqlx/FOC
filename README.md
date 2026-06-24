# EV Motor FOC Controller & Lab

Repo này chứa code điều khiển động cơ không chổi than (FOC) cho xe điện chạy trên chip STM32 và phần mềm GUI trên máy tính để theo dõi, tinh chỉnh thông số.

## 1. Dự án này làm gì?
- **STM32 Firmware:** Chạy thuật toán FOC (Field-Oriented Control) để lái động cơ BLDC/PMSM. Đọc góc encoder qua SPI, đo dòng qua Shunt + OPAMP nội bộ, băm xung SVPWM.
- **FOC Lab (Python):** Giao diện hiển thị các thông số dòng, áp, góc quay (giống oscilloscope) và gửi lệnh config xuống mạch qua UART.

## 2. Cách Build
**Phần Firmware (STM32G431):**
- Dùng STM32CubeIDE.
- Mở project ở thư mục `Stm32g431/`.
- Nếu cần đổi pinout hay clock thì mở file `Stm32g431.ioc`.
- Bấm Build để biên dịch ra file ELF/HEX.

**Phần UI (Python):**
- Yêu cầu cài Python 3.8 trở lên.
- Cài các thư viện phụ thuộc bằng lệnh:
  ```bash
  cd ev
  pip install PyQt5 numpy pyserial
  ```

## 3. Cách Chạy
- Dùng mạch nạp (ST-Link) đổ code xuống STM32. Nạp xong chip tự chạy.
- Cắm mạch USB-to-UART từ máy tính vào chân TX/RX của STM32. **Lưu ý:** Mạch UART phải kéo được baudrate cao (2.000.000 bps).
- Mở terminal trong thư mục `ev/`, chạy lệnh:
  ```bash
  python main.py
  ```
- Tool sẽ tự động quét cổng COM và vẽ đồ thị khi có data đổ về.

## 4. Cấu trúc code
- **Code Nhúng (C):** Đẩy hết vào ngắt Timer 1 (20kHz) để chạy vòng lặp FOC (lấy mẫu ADC đồng bộ, tính Clarke/Park, SVPWM). Telemetry đẩy liên tục qua UART bằng DMA Ring-buffer nên hầu như không cắn CPU.
- **Code Python:** Chia đa luồng. Luồng chính vẽ UI bằng PyQt5 (vẽ trực tiếp bằng QPainter/QPolygon cho nhẹ mượt). Data từ UART được bóc tách nhị phân nguyên cục bằng Numpy (Vectorized Parsing). Xử lý tính toán nặng (FFT, lệch pha) đẩy sang process phụ (worker) để không giật màn hình.

## 5. Thư mục quan trọng
- `Stm32g431/Core/Src/main.c`: Chứa mọi thứ cốt lõi của firmware (State machine, dò góc, chạy torque mode, tính toán FOC).
- `ev/main.py`: Đầu vào để chạy tool Dashboard.
- `ev/frontend/main_window.py`: Chứa class vẽ đồ thị oscilloscope khóa theo góc quay.
- `ev/backend/uart_reader.py`: Xử lý cục data 30-byte nhị phân bắn lên từ STM32, bóc tách bằng cấu trúc Numpy cực nhanh.
