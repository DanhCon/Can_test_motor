# 🤖 TÀI LIỆU BÀN GIAO & HƯỚNG DẪN KẾ THỪA DỰ ÁN (AGENT HANDOVER GUIDE)
> **Dành cho:** Kỹ sư phát triển / AI Agent tiếp quản dự án  
> **Repository:** [DanhCon/Can_test_motor](https://github.com/DanhCon/Can_test_motor.git)  
> **Phiên bản tài liệu:** 2.0 (Cập nhật ngày 05/09/2026)  
> **Mục đích:** Cung cấp toàn bộ ngữ cảnh kỹ thuật, kiến trúc phân tầng, các "hố sâu" (pitfalls) đã gặp và giải quyết, bài học xương máu và quy tắc vận hành để bất kỳ Agent nào đọc vào cũng có thể nắm bắt 100% hệ thống ngay lập tức mà không làm hỏng các tính năng đã ổn định.

---

## 🧭 1. TỔNG QUAN DỰ ÁN & MỤC TIÊU

Dự án xây dựng hệ thống điều khiển cầu nối thời gian thực (**Real-Time Gateway**) cho Robot tự hành AGV / AMR sử dụng mô hình động học vi sai (Differential Drive):
- **Cấp điều khiển cao (High-Level Controller):** Máy tính nhúng / PC chạy ROS 2 (Humble / Iron / Foxy / Jazzy).
- **Cầu nối trung gian (Hardware Gateway):** Vi điều khiển **STM32F103C8T6** kết hợp chip mạng Ethernet phần cứng **W5500** (giao tiếp SPI1 @ 4.5 Mbps).
- **Driver động cơ công nghiệp:** **ZLAC8015D** điều khiển đồng thời 2 động cơ Hub không chổi than (Dual-channel BLDC Hub Servo), giao tiếp qua bus **CANopen (CiA 301 / CiA 402)** với tốc độ 500 kbps.

### Sơ đồ luồng dữ liệu 2 chiều (Chu kỳ 50 Hz = 20ms):
```
[ROS 2 PC / Navigation / Teleop]
       │
       ▼ ▲  Gói UDP nhị phân (Down: 12 Bytes | Up Telemetry: 22 Bytes)
[W5500 SPI Ethernet Gateway (IP: 192.168.1.100, Port: 8888)]
       │
       ▼ ▲  SPI1 (CS: PA4, RST: PA3, SCK: PA5, MISO: PA6, MOSI: PA7)
[STM32F103C8T6 Microcontroller]
       │  ├─ Bộ lọc động học vi sai (Linear v, Angular omega ↔ RPM 2 bánh)
       │  ├─ Watchdog an toàn mạng 250ms (Tự phanh khi mất gói UDP)
       │  ├─ Watchdog CAN 1.5s (Báo lỗi 0xEE01 khi mất kết nối ZLAC)
       │  └─ Bảo vệ kẹt tải & quá dòng (Stall & Overcurrent 0xEEEE)
       ▼ ▲  CAN Bus 2.0B @ 500 kbps (PA11/PA12, Transceiver TJA1050 / VP230)
[ZLAC8015D Dual Servo Driver (Node ID: 0x01)]
       │
   ┌───┴───┐
   ▼       ▼
[Motor A] [Motor B]
(Trái)    (Phải)
```

---

## 📁 2. CẤU TRÚC CODEBASE & CHI TIẾT CÁC FILE NODE, CONFIG, LAUNCH

### 2.1. Cây thư mục tổng thể dự án
```
Can_test_motor/
├── Core/
│   ├── Inc/
│   │   ├── zlac_can.h            # Khai báo cấu trúc, macro, hằng số cơ khí, mã lỗi CANopen
│   │   └── main.h                # Khai báo chân GPIO, SPI1, CAN1
│   └── Src/
│       ├── main.c                # Vòng lặp chính STM32: Đọc/ghi W5500, Watchdog 250ms, gửi Telemetry 50Hz
│       └── zlac_can.c            # CANopen State Machine, PDO mapping, SDO Write/Read, Kinematics
├── src/
│   ├── zlac_hardware_interface.cpp  # [LÕI PHẦN CỨNG ROS2_CONTROL] Giao tiếp UDP STM32, export Command/State Interfaces
│   └── teleop_joy.cpp               # [NODE TAY CẦM C++] Đọc Gamepad /joy -> /input_joy/cmd_vel
├── include/can_test_motor/
│   ├── zlac_hardware_interface.hpp  # Khai báo lớp Hardware Interface, atomic connection_healthy_
│   ├── zlac_udp_driver.hpp          # Struct gói UDP nhị phân (12 bytes TX / 22 bytes RX, CRC-16)
│   └── teleop_joy.hpp               # Khai báo lớp điều khiển tay cầm C++
├── scripts/
│   ├── test_robot_telemetry.py      # [SCRIPT TEST ĐỘC LẬP] Đo RTT, kiểm tra RPM/dòng điện không cần ROS
│   └── legacy/                      # Scripts Python cũ dự phòng (zlac_udp_odom_node.py, teleop_joy.py)
├── config/
│   ├── diff_drive_controller.yaml   # Cấu hình bộ điều khiển 2 bánh vi sai ros2_control (50Hz, use_stamped_vel: false)
│   ├── twist_mux_topics.yaml        # Điều phối ưu tiên vận tốc (Joy 99 > Key 90 > Nav 10)
│   ├── twist_mux_locks.yaml         # Khóa an toàn E-stop
│   ├── ekf.yaml                     # Cấu hình bộ lọc Extended Kalman Filter dung hợp /diff_drive_controller/odom và IMU
│   ├── bno055_params_i2c.yaml       # Cấu hình IMU 9-DOF BNO055 qua I2C (offsets calib, NDOF 50Hz)
│   ├── ole2dv2.yaml                 # Cấu hình LiDAR OLE qua mạng Ethernet UDP (IP 192.168.1.101)
│   ├── angular_filter.yaml          # Bộ lọc góc quét laser_filters (+-119 độ gọt góc sau xe)
│   └── legacy/                      # File cấu hình cũ (joy.yaml)
├── launch/
│   ├── bringup_all.launch.py        # [LAUNCH TOÀN BỘ TỰ HÀNH] 1 lệnh duy nhất (Hardware + AMCL + Nav2)
│   ├── robot.launch.py              # [LAUNCH NỀN TẢNG PHẦN CỨNG] ros2_control + EKF + LiDAR + IMU + Gamepad
│   ├── amcl.launch.py               # Map Server + AMCL Localization
│   ├── nav2.launch.py               # Costmaps, MPPI Controller, Planner, Recovery
│   ├── teleop_mux.launch.py         # Launch riêng Gamepad + twist_mux
│   ├── bno055.launch.py             # [STANDALONE DEBUG] Test riêng IMU
│   ├── ole_lidar.launch.py          # [STANDALONE DEBUG] Test riêng OLE LiDAR + filter
│   ├── lidar.launch.py              # [STANDALONE DEBUG] Test tổng hợp LiDAR
│   └── legacy/                      # Launch cũ (teleop.launch.py, teleop_robot.launch.py)
├── STM32_TECHNICAL_GUIDE.md         # [TÀI LIỆU STM32] Chi tiết phần cứng, sơ đồ chân I/O, CANopen & Firmware STM32
├── AGENT_HANDOVER_GUIDE.md          # Tài liệu này (Living Document - kim chỉ nam cho Agent)
└── README.md                        # Hướng dẫn đấu dây phần cứng và tài liệu kỹ thuật
```

### 2.2. Chi tiết Cụm Node Điều khiển Phần cứng (`src/` & `scripts/`)
| Tên File | Chức năng chính | Các tính năng & logic đã hoàn thành |
| :--- | :--- | :--- |
| **`zlac_hardware_interface.cpp`** | **Lõi Phần cứng ros2_control (C++)** | • **Giao tiếp UDP nhị phân (50 Hz):** Gửi gói 12 bytes (`AA 55 v w CRC16`) tới STM32 `192.168.1.100:8888`. Hứng gói Telemetry 22 bytes (`55 AA`) từ STM32.<br>• **Tự phục hồi kết nối:** Khi mất kết nối UDP > 1.0s, tự động hãm vận tốc về 0 và trả `return_type::OK` để giữ controller không bị sập. Khi có lại mạng, tự động ghi nhận và tiếp tục chạy bình thường.<br>• **Đọc cấu hình từ URDF:** Đọc đầy đủ `wheel_radius`, `wheel_base`, `cpr`, `motor_b_reverse` (mặc định true) và `local_port` (mặc định 8888 khớp STM32). |
| **`teleop_joy.cpp`** | **Node Điều khiển Tay cầm (C++)** | • Lắng nghe topic `/joy` từ `joy_node`.<br>• Xuất bản lệnh vận tốc tới `/input_joy/cmd_vel` để `twist_mux` điều phối ưu tiên.<br>• **Deadman Switch:** Giữ L1 (Button 4/9/10) mới cho phép chạy xe.<br>• **Phanh khẩn cấp (E-Stop):** Nhấn nút B / Tròn (`btn_estop = 1`) để dừng khẩn.<br>• **Nút Reset Odom:** Nhấn nút Y / Tam giác (`btn_reset_odom = 3`) phát lệnh `/set_pose` reset EKF về $(0,0,0)$. |
| **`test_robot_telemetry.py`** | **Script kiểm thử độc lập không cần ROS 2** | • Chạy bằng Python thuần (`python3 test_robot_telemetry.py`).<br>• Đo độ trễ khứ hồi RTT thực tế giữa PC và STM32 (đạt `0.20 ~ 0.30 ms`).<br>• Bảng điều khiển Console trực quan: Hiện RPM 2 bánh, Xung encoder, Dòng điện 2 motor, Điện áp Pin, Mã lỗi, Tỉ lệ mất gói.<br>• Tự động bắt lỗi bận cổng 8888 nếu robot đang chạy. |
| **`scripts/legacy/`** | **Scripts Python cũ (Dự phòng)** | • Chứa `zlac_udp_odom_node.py` và `teleop_joy.py` phiên bản Python cũ. |

### 2.3. Chi tiết các File Cấu hình (`config/`)
| Tên File | Chức năng & Phạm vi áp dụng | Nội dung cấu hình chi tiết đã thiết lập |
| :--- | :--- | :--- |
| **`diff_drive_controller.yaml`** | Bộ điều khiển 2 bánh vi sai (`ros2_control`) | • Chạy ở tần số `50.0 Hz`, `use_stamped_vel: false` (chuẩn Twist cho Humble).<br>• Bán kính bánh `0.0535 m`, khoảng cách 2 bánh `0.45 m`. |
| **`twist_mux_topics.yaml`** | Điều phối ưu tiên nguồn vận tốc | • Mức 1 (Ưu tiên 99): Gamepad `/input_joy/cmd_vel` (khi giữ Deadman).<br>• Mức 2 (Ưu tiên 90): Bàn phím `/key_vel` (dự phòng).<br>• Mức 3 (Ưu tiên 10): Tự hành Nav2 `/cmd_vel`. |
| **`ekf.yaml`** | Bộ lọc Kalman mở rộng (`robot_localization`) | • Chạy ở tần số `10.0 Hz` nhẹ tải CPU Jetson TX2, chế độ `two_d_mode = true`.<br>• `odom0: /diff_drive_controller/odom`, `imu0: /bno055/imu`. |
| **`bno055_params_i2c.yaml`** | Cấu hình cảm biến IMU 9-DOF BNO055 | • Giao tiếp I2C bus 1, tần số đọc `50 Hz`. Frame ID: `imu_link`. Chế độ NDOF (`12`).<br>• Đã nạp sẵn bảng bù sai số thực tế (Calibration Offsets). |
| **`ole2dv2.yaml`** | Cấu hình cảm biến LiDAR công nghiệp OLE | • Giao tiếp Ethernet UDP IP `192.168.1.101`, subnet `255.255.255.0`, frame `laser_frame`. |
| **`angular_filter.yaml`** | Bộ lọc tia quét (`laser_filters`) | • Lọc góc sau lưng xe: giới hạn góc quét $[ -119^\circ, +119^\circ ]$ ($[-2.077, +2.077]\,\text{rad}$). |

### 2.4. Chi tiết các File Khởi động (`launch/`)
| Tên File | Các Node được khởi chạy | Tham số & Tùy biến quan trọng |
| :--- | :--- | :--- |
| **`bringup_all.launch.py`** | **[LAUNCH TOÀN DIỆN TỰ HÀNH — ALL-IN-ONE CHÍNH THỨC]**<br>1. `robot.launch.py` (Hardware + EKF + LiDAR + IMU + Gamepad)<br>2. `amcl.launch.py` (Map Server + AMCL Localization)<br>3. `nav2.launch.py` (Costmap, Planner, Controller MPPI, Recovery) | • Khởi chạy trọn vẹn toàn bộ xe tự hành trong đúng **1 câu lệnh duy nhất**.<br>• Tham số tùy biến linh hoạt: `use_amcl:=true`, `use_nav2:=true`, `use_joy:=true`, `enable_deadman:=false`.<br>• Lệnh chạy: `ros2 launch can_test_motor bringup_all.launch.py`. |
| **`robot.launch.py`** | **[LAUNCH NỀN TẢNG PHẦN CỨNG — TEST TAY CẦM / CẢM BIẾN]**<br>1. `ros2_control` (`ZlacHardwareInterface` C++ kết nối STM32 50Hz)<br>2. `joint_state_broadcaster` + `diff_drive_controller`<br>3. `twist_mux` (Ưu tiên Joy > Nav)<br>4. Gamepad `joy_node` + `teleop_joy`<br>5. IMU `bno055_node` + Static TF<br>6. EKF `ekf_node` (`robot_localization` 20Hz)<br>7. OLE LiDAR + `laser_filters` (`/scan_raw` $\to$ `/scan` 15Hz) | • Dùng khi chỉ cần test lái tay, test động cơ hoặc test cảm biến mà không cần nạp bản đồ.<br>• Lệnh chạy: `ros2 launch can_test_motor robot.launch.py enable_deadman:=false`. |
| **`amcl.launch.py`** | 1. `map_server`<br>2. `amcl`<br>3. `lifecycle_manager_localization` | • Nạp bản đồ tĩnh `maps/map.yaml` và chạy thuật toán hạt Monte Carlo so khớp `/scan` để phát TF `map -> odom`. |
| **`nav2.launch.py`** | 1. `controller_server` (MPPI)<br>2. `planner_server`<br>3. `bt_navigator`<br>4. `behavior_server` + `lifecycle_manager_navigation` | • Điều hướng tránh vật cản tự động, xuất lệnh `/cmd_vel` tới `twist_mux`. |
| **`legacy/teleop.launch.py`** | **[LEGACY - ĐÃ CHUYỂN VÀO THƯ MỤC LEGACY]** | • Kiến trúc Python cũ (dùng `zlac_udp_odom_node.py`). KHÔNG chạy cùng `robot.launch.py`. |
| **`bno055.launch.py`** | 1. `bno055_node` + TF `base_link -> imu_link` | • **[STANDALONE DEBUG ONLY]** Kiểm tra riêng cảm biến IMU (không chạy kèm `robot.launch.py`). |
| **`ole_lidar.launch.py`** | 1. `ole2dv2_launch.py` + `laser_filters` + TF | • **[STANDALONE DEBUG ONLY]** Kiểm tra riêng LiDAR OLE và bộ lọc góc quét $\pm 119^\circ$. |
| **`lidar.launch.py`** | 1. OLE hoặc RPLidar + `laser_filters` + TF | • **[STANDALONE DEBUG ONLY]** Kiểm tra tổng hợp các loại LiDAR. |

---

## ⚙️ 3. CÁC THÔNG SỐ CƠ KHÍ & CẤU HÌNH HỆ THỐNG ĐÃ CĂN CHỈNH CHUẨN

| Thông số | Giá trị | File quy định | Ghi chú |
| :--- | :--- | :--- | :--- |
| **Bán kính bánh xe ($R$)** | `0.0535 m` (53.5 mm) | `zlac_can.h`, `zlac_udp_odom_node.py` | Đường kính bánh 107 mm (bánh cao su công nghiệp) |
| **Khoảng cách 2 bánh ($L$)** | `0.450 m` (450 mm) | `zlac_can.h`, `zlac_udp_odom_node.py` | Đo giữa 2 tâm vết tiếp xúc sàn |
| **Encoder CPR** | `4096 counts/vòng` | `zlac_udp_odom_node.py` | 1024 lines x 4 (quadrature) |
| **Đảo chiều Motor B** | `ZLAC_MOTOR_B_REVERSE = 1` | `zlac_can.h`, `zlac_udp_odom_node.py` | Do 2 motor lắp đối xứng 180 độ |
| **Vận tốc tối đa an toàn** | `1.5 m/s` (~1.5 vòng/s = 90 RPM) | `zlac_can.h`, `zlac_udp_odom_node.py` | Giới hạn phần mềm chống lật |
| **Gia tốc làm mượt ROS 2** | `linear: 0.8 m/s²`, `angular: 1.5 rad/s²` | `zlac_udp_odom_node.py` | Velocity Smoother chống giật |
| **Breakaway Kick (Ma sát tĩnh)**| `min_breakaway_velocity = 0.04 m/s` | `zlac_udp_odom_node.py` | Giúp 2 bánh bứt phá ma sát tĩnh đồng thời |
| **Profile Accel/Decel Driver**| Accel: `700 ms`, Decel: `900 ms` | `zlac_can.c` (`0x6083`, `0x6084`) | Cài đặt nội bộ trong driver ZLAC |
| **CAN Baudrate & Node ID** | `500 kbps`, Node ID = `0x01` | `zlac_can.c`, DIP switch | Phải có trở đầu cuối 120 Ohm trên bus |
| **IP / Port STM32 (W5500)** | `192.168.1.100:8888` | `main.c` | Static IP |
| **Phím bấm tay cầm PS4** | Deadman: Button `9` (L1), Quay: Axis `2` | `teleop.launch.py` | Nút L1 bắt buộc nhấn giữ khi lái |

---

## 📡 4. ĐỊNH DẠNG GIAO THỨC TRUYỀN THÔNG (PACKET PROTOCOLS)

### A. Gói điều khiển từ ROS 2 xuống STM32 (Downlink - 12 Bytes nhị phân, Little-Endian)
- Tần số gửi: **50 Hz** (20ms/gói).
- Cấu trúc struct pack: `'<BBffH'`
  1. `Header[0]`: `0xAA` (1 byte)
  2. `Header[1]`: `0x55` (1 byte)
  3. `linear_velocity`: `float32` (4 bytes, đơn vị: m/s, tiến dương / lùi âm)
  4. `angular_velocity`: `float32` (4 bytes, đơn vị: rad/s, quay trái dương / quay phải âm)
  5. `CRC16`: `uint16` (2 bytes, thuật toán CRC-16 Modbus tính trên 10 bytes đầu)

### B. Gói Telemetry từ STM32 phản hồi lên ROS 2 (Uplink - 22 Bytes nhị phân, Little-Endian)
- Tần số gửi: **50 Hz** (20ms/gói).
- Cấu trúc struct unpack: `'<BBhhllHhhH'`
  1. `Header[0..1]`: `0x55`, `0xAA` (2 bytes)
  2. `vel_a`: `int16` (2 bytes, vận tốc thực tế Motor A, đơn vị: 0.1 RPM)
  3. `vel_b`: `int16` (2 bytes, vận tốc thực tế Motor B, đơn vị: 0.1 RPM)
  4. `pos_a`: `int32` (4 bytes, vị trí xung encoder Motor A)
  5. `pos_b`: `int32` (4 bytes, vị trí xung encoder Motor B)
  6. `error_code`: `uint16` (2 bytes, 0: OK, `0xEEEE`: Kẹt tải/Quá dòng, `0xEE01`: Mất kết nối CAN)
  7. `current_a`: `int16` (2 bytes, dòng điện thực tế Motor A, đơn vị: 0.1A)
  8. `current_b`: `int16` (2 bytes, dòng điện thực tế Motor B, đơn vị: 0.1A)
  9. `bus_voltage`: `uint16` (2 bytes, điện áp nguồn Pin DC Bus, đơn vị: 0.1V hoặc 0.01V)

### C. Giao thức CANopen giữa STM32 và ZLAC8015D
- **TPDO0 (CAN ID: `0x181`):** Vận tốc thực tế 2 motor (`0x606C sub 01 & 02`, 32-bit mỗi motor).
- **TPDO1 (CAN ID: `0x281`):** Dòng điện thực tế 2 motor (`0x6077 sub 01 & 02`, 16-bit mỗi motor, đơn vị 0.1A).
- **TPDO2 (CAN ID: `0x381`):** Xung góc Encoder 2 motor (`0x6064 sub 01 & 02`, 32-bit mỗi motor).
- **TPDO3 (CAN ID: `0x481`):** Mã lỗi phần cứng nội bộ của driver (16-bit).
- **SYNC (CAN ID: `0x080`):** Lệnh đồng bộ gửi từ STM32 định kỳ 20ms để chốt dữ liệu encoder/vận tốc.
- **Lệnh điều khiển vận tốc:** Ghi bằng **SDO Write** vào `0x60FF sub 01` (Motor A) và `0x60FF sub 02` (Motor B) kèm `HAL_Delay(2)` giữa 2 bánh.

---

## ⚠️ 5. CÁC "HỐ SÂU" ĐÃ GẶP & BÀI HỌC KINH NGHIỆM XƯƠNG MÁU (CRITICAL PITFALLS)

> [!CAUTION]
> **ĐẶC BIỆT LƯU Ý CHO AGENT KẾ THỪA:** Tuyệt đối không thử lại các giải pháp đã thất bại dưới đây trừ khi có lý do phần cứng cực kỳ đặc thù!

### ❌ Hố sâu 1: Đổi SDO sang RPDO1 để gửi vận tốc
- **Hiện tượng:** Trước đây từng thử thay thế việc gửi lệnh vận tốc từ `SDO_Write(0x60FF)` sang `RPDO1 (CAN ID 0x301)` để giảm tải bus CAN.
- **Hậu quả:** Động cơ **hoàn toàn không quay và không phản hồi**. Nguyên nhân do firmware ZLAC8015D yêu cầu phải cấu hình RPDO mapping lưu vào EEPROM bằng chuỗi lệnh đồng bộ chuyên biệt và yêu cầu bit Event Timer.
- **Bài học:** Giữ nguyên hàm `ZLAC_SetSpeed_raw` dùng `SDO_Write` vào `0x60FF:01` và `0x60FF:02` với lệnh nghỉ `HAL_Delay(2)` ở giữa. Cơ chế này đã được thử nghiệm thực tế và **chạy mượt 100% ổn định**.

### ❌ Hố sâu 2: Lỗi dòng điện luôn đọc về 0.0A (Mapping TPDO1)
- **Hiện tượng:** Biến `current_a` và `current_b` gửi về máy tính luôn luôn bằng `0.0A`, bộ bảo vệ quá dòng không phát huy tác dụng.
- **Nguyên nhân:** Hàm `_TPDO1_Config` cũ cố gắng map đối tượng `0x6077 sub 03` (32-bit gộp). Driver ZLAC8015D từ chối map này vì trong Object Dictionary, dòng điện thực tế chỉ cho phép map ở dạng 16-bit riêng lẻ:
  - `0x6077 sub 01`: Dòng motor A (16-bit).
  - `0x6077 sub 02`: Dòng motor B (16-bit).
- **Bài học & Đã sửa:** Trong `Core/Src/zlac_can.c`, hàm `_TPDO1_Config` phải map tách rời 2 sub-index (`0x1A01:01 -> 0x6077:01:10` và `0x1A01:02 -> 0x6077:02:10`), kích hoạt `0x1A01 sub 00 = 2`. Khi đó CAN ID `0x281` mới được driver phát ra đều đặn 20ms.

### ❌ Hố sâu 3: Ma sát tĩnh (Stiction) khiến xe bị "chột" bánh khi xuất phát
- **Hiện tượng:** Khi bắt đầu nhấn ga từ vận tốc 0, 1 bánh lăn trước, bánh kia bị ì lại hoặc kêu rít rè rè, làm robot bị xoay lệch hướng trước khi đi thẳng.
- **Nguyên nhân:** Ma sát nghỉ (static friction) của hộp số hành tinh và lốp cao su lớn hơn lực kéo ban đầu nếu bộ lọc gia tốc tăng tốc từ từ từ 0.001 m/s.
- **Bài học & Đã sửa:** Trong file `scripts/zlac_udp_odom_node.py`, hàm `move_towards` được tích hợp cơ chế **Breakaway Kick**:
  - Khi vận tốc hiện tại đang bằng 0 và nhận lệnh chạy, hàm sẽ "đạp nhẹ" một bước nhảy tức thời lên `min_breakaway_vel = 0.04 m/s` (đủ vượt qua ma sát tĩnh mà không làm giật xe), sau đó mới tăng tốc mượt mà theo gia tốc `linear_accel = 0.8 m/s²`.
  - Profile Acceleration trên STM32 cài ở mức `700 ms`, Profile Deceleration cài ở mức `900 ms`.

### ❌ Hố sâu 4: Lỗi kẹp vận tốc góc (Angular velocity clamping bug)
- **Hiện tượng:** Khi tích hợp Breakaway kick, nếu người dùng chỉ xoay xe tại chỗ ($v=0, \omega \neq 0$), xe không thể quay góc.
- **Nguyên nhân:** Trước đó logic kick áp dụng chung hoặc kẹp nhầm góc xoay vào dải ma sát tĩnh tịnh tiến.
- **Bài học & Đã sửa:** Breakaway kick **chỉ áp dụng cho `current_linear`**, còn `current_angular` thì dùng `min_kick = 0.0` để người điều khiển có thể xoay xe tại chỗ êm ái ở mọi dải tốc độ.

### ❌ Hố sâu 5: Yêu cầu phạm vi của người dùng (User Scope Constraints)
- **Quy tắc quan trọng:** Người dùng **tuyệt đối không muốn tạo thêm các topic ROS 2 riêng lẻ cho dòng điện** (như `/motor_a_current`, `/motor_b_current`). Dữ liệu dòng điện chỉ được bóc tách và lưu vào biến nội bộ trong node hoặc đưa vào chẩn đoán. Đừng tự ý thêm publisher mới nếu người dùng không yêu cầu.

### ❌ Hố sâu 6: Tần số EKF (robot_localization) trên Jetson TX2 & Hiện tượng "Failed to meet update rate"
- **Hiện tượng:** Nếu đặt EKF chạy ở `50.0 Hz` (chu kỳ chỉ có `20.0 ms`), CPU ARM Cortex-A57 của Jetson TX2 khi tính toán nhân các ma trận trạng thái và hiệp phương sai của 2 nguồn cảm biến (Odom + IMU) mất khoảng `20.2 ms ~ 23.5 ms`. Việc vượt quá chu kỳ một lượng nhỏ ($0.2 \sim 3.5\text{ ms}$) khiến `ekf_node` liên tục spam cảnh báo `[ekf_node] Failed to meet update rate! Took 0.023s`.
- **Bài học & Giải pháp chuẩn:** 
  - Trong file `config/ekf.yaml`, cấu hình **`frequency: 30.0`** (chu kỳ $33.3\text{ ms}$). Mức này cho CPU Jetson TX2 hơn $10\text{ ms}$ vùng đệm (headroom an toàn), triệt tiêu hoàn toàn cảnh báo trễ hạn trong suốt quá trình xe vận hành bình thường. Cảm biến phần cứng vẫn giữ nguyên 50 Hz.
  - **Hiện tượng 1 dòng duy nhất khi nhấn nút Reset (Y / Tam giác):** Khi bấm reset, node `teleop_joy` phát lệnh `/set_pose` khiến EKF phải khóa luồng, xóa bộ đệm lịch sử đo và nạp lại toàn bộ ma trận ban đầu ($15 \times 15$). Tác vụ khởi tạo lại này mất đúng `33.56 ms` (chỉ nhỉnh hơn ngưỡng 33.33 ms đúng 0.23 ms), sinh ra đúng 1 dòng thông báo duy nhất tại khoảnh khắc bấm nút rồi tắt hẳn. **Hiện tượng này hoàn toàn bình thường và vô hại**.
  - Nếu muốn console sạch bóng 100% không bao giờ xuất hiện cảnh báo dù là khi reset, có thể đặt `frequency: 25.0` (chu kỳ $40.0\text{ ms}$, vẫn vượt xa nhu cầu 10-20 Hz của Nav2).

---

## 🛠️ 6. CẨM NANG "BẮT BỆNH" NHANH KHI HỆ THỐNG GẶP SỰ CỐ (TROUBLESHOOTING)

### Triệu chứng 1: Gửi vận tốc xuống nhưng 2 động cơ không quay
1. **Kiểm tra tay vần bánh xe:**
   - Nếu bánh xe **cứng ngắc (có lực ghì)**: Servo đã ON. Hãy kiểm tra nút Deadman L1 trên tay cầm (phải nhấn giữ) hoặc kiểm tra topic `/cmd_vel` xem vận tốc có khác 0 không (`ros2 topic echo /cmd_vel`).
   - Nếu bánh xe **xoay nhẹ tênh**: Servo chưa ON (`ZLAC_READY == false`). Hãy kiểm tra đèn LED trên driver ZLAC hoặc kiểm tra cáp CAN.
2. **Kiểm tra terminal ROS 2:**
   - Nếu thấy log: `CẢNH BÁO: KÍCH HOẠT BẢO VỆ KẸT TẢI / QUÁ DÒNG TRÊN DRIVER (0xEEEE)!`: Do dòng điện vọt lên > 6.0A trong khi bánh bị chặn cơ khí. STM32 tự ngắt bảo vệ cuộn dây trong 2 giây.
   - Nếu thấy log: `CẢNH BÁO: MẤT KẾT NỐI CAN GIỮA STM32 VÀ ZLAC (0xEE01)!`: Tuột cáp CAN H / CAN L hoặc thiếu trở đầu cuối 120 Ohm.
   - Nếu thấy log: `CẢNH BÁO: MẤT KẾT NỐI ETHERNET TỚI STM32!`: Dây LAN bị lỏng, IP không đúng subnet `192.168.1.xxx`, hoặc STM32 chưa cấp nguồn.
3. **Kiểm tra Watchdog 250ms trên STM32:** Nếu máy tính phát gói UDP với tần số dưới 4 Hz hoặc delay chập chờn, STM32 sẽ tự kích hoạt `ZLAC_Stop()` để tránh trôi xe.

### Triệu chứng 2: Xe chạy thẳng nhưng Odometry báo quay vòng vòng (hoặc ngược lại)
- Kiểm tra cờ `motor_b_reverse`: Mặc định trong code là `True` (trên ROS 2) và `1` (trên STM32). Nếu động cơ B lắp cùng chiều hoặc cơ khí thay đổi, đảo cờ này.
- Kiểm tra CPR: Phải đúng `4096`.
- Kiểm tra bán kính bánh xe $R = 0.0535\text{ m}$ và khoảng cách bánh $L = 0.450\text{ m}$.

### Triệu chứng 3: Cảnh báo `[ekf_node] Failed to meet update rate! Took 0.035s / 0.023s`
- **Nguyên nhân:** Tần số EKF đặt quá cao so với khả năng tính toán ma trận của CPU ARM Jetson TX2.
- **Khắc phục:** Mở `config/ekf.yaml`, hạ `frequency` từ `50.0` xuống `30.0` hoặc `25.0`.
- **Lưu ý lúc Reset Odometry:** Nếu chỉ hiện đúng 1 dòng duy nhất lúc bấm nút Y (Reset), đây là hiện tượng hoàn toàn bình thường do tác vụ nạp lại ma trận `/set_pose`, không gây mất dữ liệu hay ảnh hưởng tới điều khiển.

---

## 🚀 7. QUY TRÌNH BIÊN DỊCH, NẠP FIRMWARE & VẬN HÀNH

### Bước 1: Biên dịch & Nạp STM32 (Keil MDK ARM v5)
1. Mở project: `MDK-ARM/Can_test_motor.uvprojx`.
2. Nhấn **F7** (Build Project) — đảm bảo `0 Errors, 0 Warnings`.
3. Cắm mạch nạp ST-Link (SWD: SWDIO, SWCLK, GND, 3.3V).
4. Nhấn **F8** (Download) để nạp firmware xuống STM32F103.

### Bước 2: Cấu hình mạng máy tính (ROS 2 PC)
- Đặt IP tĩnh cho card mạng Ethernet máy tính cùng dải mạng:
  - **IP:** `192.168.1.50` (hoặc bất kỳ IP nào khác `192.168.1.100`)
  - **Subnet Mask:** `255.255.255.0`
  - **Gateway:** `192.168.1.1`
- Kiểm tra kết nối phần cứng bằng lệnh ping:
  ```bash
  ping 192.168.1.100
  ```
  *(Thời gian phản hồi bình thường là `< 1 ms`)*.

### Bước 3: Chạy hệ thống điều khiển ROS 2
- Khởi chạy nền tảng robot bằng launch file chính thức:
  ```bash
  ros2 launch can_test_motor robot.launch.py enable_deadman:=false
  ```
  *(File này tự động mở ros2_control Hardware Interface C++, EKF dung hợp, LiDAR kèm bộ lọc góc, IMU BNO055, cụm Gamepad và twist_mux)*.
- **Hoặc khởi chạy toàn bộ xe tự hành (Hardware + AMCL + Nav2):**
  ```bash
  ros2 launch can_test_motor bringup_all.launch.py enable_deadman:=false
  ```
- Nhấn giữ nút **L1** trên tay cầm và đẩy cần joystick bên trái để tiến/lùi, cần bên phải để quay góc.
- Kiểm tra dữ liệu Odometry bánh xe & EKF:
  ```bash
  ros2 topic echo /diff_drive_controller/odom
  ros2 topic echo /odometry/filtered
  ```
- Kiểm tra điện áp Pin:
  ```bash
  ros2 topic echo /battery_voltage
  ```

---

## 📝 8. NGUYÊN TẮC LÀM VIỆC DÀNH CHO AGENT TIẾP THEO
1. **Luôn giải thích rõ ràng trước khi sửa:** Giải thích nguyên nhân, giải pháp dự kiến và xin ý kiến xác nhận của người dùng đối với các thay đổi lớn.
2. **Bảo toàn tính ổn định:** Giữ nguyên các hàm cốt lõi đã chạy ổn định (`SDO_Write 0x60FF`, `_TPDO1_Config 16-bit`, `Breakaway kick 0.04 m/s`, `Watchdog an toàn`).
3. **Kiểm tra cú pháp trước khi commit:** Dùng `python -m py_compile` cho file Python và kiểm tra logic C cẩn thận trước khi hướng dẫn người dùng nhấn F7 trong Keil.
4. **Đồng bộ hóa Git:** Luôn commit với thông điệp rõ ràng theo chuẩn Conventional Commits (`feat:`, `fix:`, `docs:`) và push lên `origin/main`.
5. **Quy tắc Duy trì & Đọc lại Tài liệu này (BẮT BUỘC):**
   - **Đọc trước khi làm:** Mỗi khi bắt đầu một phiên làm việc hoặc chuẩn bị sửa đổi code, Agent **phải lướt qua file này trước** để nắm bắt nhanh các thông số chuẩn, các quyết định kiến trúc và các "hố sâu" cấm kỵ.
   - **Cập nhật sau khi làm:** Bất kỳ khi nào có thay đổi về tính năng, thông số cơ khí, thêm mã lỗi, hoặc giải quyết một bài toán mới, Agent **phải cập nhật ngay vào file này** để tài liệu luôn phản ánh chính xác trạng thái mới nhất của hệ thống.
6. **Quy tắc Bàn giao khi Sắp hết Quota/Token (BẮT BUỘC):**
   - Khi Agent nhận thấy sắp hết quota (lỗi 429, `FreeUsageLimitError`), context dài, hoặc người dùng báo `sắp hết`, Agent **phải ghi chú ngay** công việc đang dở vào `Mục 9` bên dưới trước khi dừng.
   - Không được thoát phiên mà không để lại: đang làm gì, sửa tới đâu, bước tiếp theo là gì.
7. **Quy tắc Ghi chú Phát hiện mới (BẮT BUỘC, hiệu lực từ 2026-09-09):**
   - Mỗi khi phát hiện bất thường, lỗi tiềm ẩn, cạm bẫy vận hành hay điểm sai chuẩn (dù chưa sửa), Agent **phải ghi ngay** vào `TROUBLESHOOTING_GUIDE.md` (đúng format Hiện tượng → Tác hại → Nguyên nhân → Cách xử lý) + 1 entry ngắn ở `Mục 9`.
   - Không để kiến thức nằm trong chat — chat mất là mất.
8. **Quy trình Mở đầu Phiên làm việc (BẮT BUỘC, hiệu lực từ 2026-09-09):**
   - Trước khi làm BẤT CỨ việc gì, Agent phải tự giác đọc lại để nắm tiến độ, theo thứ tự:
     1. `git log --oneline -10` + `git status --short` (ai vừa làm gì, còn dở gì).
     2. `Mục 9` entry mới nhất + `TROUBLESHOOTING_GUIDE.md` (lỗi đã biết, cạm bẫy).
     3. Các file code/config liên quan trực tiếp tới việc sắp làm (không đoán mò từ trí nhớ).
   - Không được sửa code khi chưa đọc file đó trong phiên hiện tại.

---

## 📌 9. NHẬT KÝ BÀN GIAO LIVE (AGENT GHI NỐI TIẾP VÀO ĐÂY)

> **Hướng dẫn cho Agent:** Mỗi lần bàn giao thì copy khung dưới, điền ngày giờ, điền nội dung, đặt lên ĐẦU mục 9 (mới nhất lên trên). Giữ tối đa 5 entry gần nhất, entry cũ hơn thì xóa tóm tắt gọn 1 dòng.

### Template (copy khi bàn giao):
```markdown
#### [YYYY-MM-DD HH:MM] - <Tên Agent/Model> - <Tóm tắt 1 dòng>
- **Trạng thái hiện tại:** Đang làm gì, tới bước nào, kết quả ra sao?
- **File đã sửa:** Liệt kê file + dòng/hàm đã chạm vào (VD: `Core/Src/zlac_can.c:_TPDO1_Config`, `scripts/zlac_udp_odom_node.py:move_towards`).
- **Lệnh đã chạy & kết quả:** (VD: `python -m py_compile ... OK`, `ping 192.168.1.100 <1ms`, `ros2 launch ... lỗi gì`).
- **Việc còn dở / Bước tiếp theo:** Agent sau cần làm gì cụ thể (1, 2, 3...).
- **Cách verify nhanh:** Lệnh kiểm tra để biết đã xong chưa.
- **Lưu ý / Hố mới phát hiện:** Nếu có.
---
```

### Lịch sử bàn giao:
<!-- Agent mới ghi tiếp vào dưới dòng này, entry mới nhất lên trên cùng -->

#### [2026-09-10 12:20] - Antigravity (Gemini 3.8 Flash) — Tổng kết phiên test Nav2 thực tế: DWB turn-in-place, đồng bộ thời gian TF, gỡ lỗi start/goal in obstacle
- **Các lỗi đã phân tích & giải quyết thực tế:**
  1. **Robot đi lùi khi Goal ở sau lưng (Lỗi 23):** `config/nav2/controller.yaml`: Giữ nguyên `min_vel_x: -0.15` kèm chú thích; khi cần cấm lùi để xe bắt buộc xoay đầu tại chỗ thì đổi thành `0.0`. Đổi `vy_samples: 1` (tiết kiệm CPU TX2).
  2. **`Extrapolation Error into the past` (Lỗi 24):** Do lệch đồng hồ giữa Laptop mở RViz và Jetson TX2 (đo lệch 4 giây). Khi click Goal trên RViz, timestamp thuộc quá khứ đối với TX2 $\to$ rơi khỏi TF buffer 10s. Đã xử lý bằng đồng bộ giờ `date -s` qua SSH.
  3. **RViz drop gói LaserScan queue is full (Lỗi 25):** Khi Fixed Frame là `map` nhưng AMCL chưa có `2D Pose Estimate`, TF `map -> odom` chưa có $\to$ RViz drop laser. Sau khi gán Pose ban đầu, TF thông suốt và laser hiện bình thường. Khắc phục thêm cảnh báo QoS `/particle_cloud` bằng cách chuyển sang `Best Effort`.
  4. **`Either of the start or goal pose are an obstacle!` (Lỗi 26):** Do click Goal quá gần tường (trong phạm vi `inflation_radius: 0.45m`) hoặc vị trí xuất phát của robot bị ước lượng nhầm đè lên vật cản trên map. Cách khắc phục: đặt xe ở khu vực thoáng ($>1$m), nạp lại `2D Pose Estimate` và click Goal vào vùng trắng giữa phòng.
  5. **Bẫy vận hành Git trên TX2 (Bẫy 4 & 5):** `dubious ownership` khi chạy quyền root $\to$ thêm `safe.directory`; conflict `config/ekf.yaml` $\to$ dùng `git stash` trước khi `git pull`.
- **File đã sửa:** `config/nav2/controller.yaml`, `TROUBLESHOOTING_GUIDE.md` (Lỗi 23-26, Bẫy 4-5), `AGENT_HANDOVER_GUIDE.md`.
- **Bước tiếp theo:** Người dùng xác nhận cập nhật code lên Jetson TX2 $\to$ kiểm tra robot quay đầu mượt mà khi đặt Goal sau lưng.

#### [2026-09-09 12:30] - OpenCode (Muse Spark) — Quét phòng ngừa toàn repo: alias TF đã sạch, còn 4 mìn vận hành
- **Đã verify commit 0423e31:** alias xóa sạch (định nghĩa + list), `static_tf_laser` về chỗ cũ, mỗi frame 1 cha. Không còn lỗi logic nào tìm ra được.
- **4 điểm ghi nhận (chi tiết trong TROUBLESHOOTING Lỗi 23-24 + cập nhật Lỗi 22):**
  1. Binary ma `zlac_udp_odom_node` còn sót trong `install/` Jetson (colcon không tự xóa target đã gỡ) — phải `rm` tay.
  2. `use_ekf:=false` gãy TF `odom→base_link` (diff_drive tắt TF) → chỉ lái tay, cấm Nav2.
  3. `use_lidar:=false` đói scan → chỉ lái tay.
  4. `config/nav2/behavior.xml` chết (launch không nạp `bt_xml`) — đừng sửa nhầm tưởng có tác dụng.
- **Quy tắc làm việc mới (bổ sung §8.7):** Agent mỗi lần phát hiện vấn đề/bất thường (dù chưa sửa) PHẢI ghi chú ngay vào `TROUBLESHOOTING_GUIDE.md` + entry §9, không để kiến thức nằm trong chat.
- **Bước tiếp theo:** Jetson rm binary ma → test goal tự hành end-to-end.

#### [2026-09-09 12:00] - OpenCode (Muse Spark) — Fix filter mất tác dụng (đổi tên node), dual-parent TF, pose mặc định ngoài map
- **Lỗi filter (nặng nhất, do chính lần rename tránh duplicate gây ra):** node đổi tên `scan_to_scan_filter_main` nhưng yaml giữ block `scan_to_scan_filter_chain:` → ROS 2 lờ params → chain rỗng → đuôi xe thành vật cản. Đã xác minh bằng source `laser_filters` (`filter_chain_.configure("", ...)` đọc `filter1...` trực tiếp). Fix: block `/**:` wildcard. Verify: `ros2 param list /scan_to_scan_filter_main | grep filter1`.
- **Dual-parent TF:** revert hướng đảo alias — đã xóa alias, khôi phục `static_tf_laser` của mình. Mỗi frame 1 cha: `laser` (driver) + `laser_frame` (mình).
- **AMCL pose mặc định:** `(0,0)` ngoài map → đặt default `(11.165, -8.485)` trong `amcl_config.yaml` (giữ `set_initial_pose: true`, RViz vẫn override được).
- **Bác bỏ:** bật `vyaw` bánh xe cho EKF — giữ `false` (tránh trượt lốp nhiễm yaw, đúng chuẩn diff-drive). Chỉ xem lại nếu yaw trôi khi đứng yên.
- **File sửa (đã commit & push):** `config/angular_filter.yaml`, `launch/robot.launch.py`, `config/amcl_config.yaml` (commit `0423e31`).
- **Bước tiếp theo:** commit/push → Jetson pull/build/relaunch → verify filter1 + đặt goal tự hành end-to-end.

#### [2026-09-09 11:30] - OpenCode (Muse Spark) — Debug bringup Nav2 full: MPPI SIGILL→DWB, plugin `/` vs `::`, EKF đói CPU, discovery mù
- **P0 MPPI SIGILL (đã vượt qua):** `controller_server` chết exit -4. GDB backtrace: lệnh `ldaddal` (ARMv8.1-LSE) trong `MPPIController::configure()` của lib apt 1.1.18 (cả 1.1.20 cũng dính 117 LSE) — TX2 ARMv8.0 không chạy được. Fix: `config/nav2/controller.yaml` chuyển `FollowPath` sang `dwb_core::DWBLocalPlanner` (DWB + critics sạch LSE, đã configure đủ 7 critics). MPPI muốn dùng lại phải build source trên TX2 (quy trình đã ghi trong chat).
- **Tên plugin `/` vs `::` (đã sửa):** `planner_server` FATAL vì `nav2_theta_star_planner::ThetaStarPlanner` không tồn tại (tên đúng `nav2_theta_star_planner/ThetaStarPlanner`); `behavior_server` FATAL tương tự với 4 behaviors (`nav2_behaviors/Spin|BackUp|DriveOnHeading|Wait`). Cả hai làm lifecycle abort bringup → bt_navigator không active → click goal bị ngó lơ. Đã sửa `planner_server.yaml`, `recovery.yaml`.
- **EKF đói CPU (đã giảm tải):** load ~14/6 nhân (rviz2 62% + bno055 Python 31% D-state I2C). Đã hạ EKF 20→10Hz, IMU 50→25Hz, AMCL 3000/800→1500/400 hạt, tắt RViz trên Jetson. Kết quả: `/odometry/filtered` chuẩn 10.0Hz stddev 0.003. Nới thêm `amcl transform_tolerance` 0.5→1.0.
- **Discovery mù (đã rõ nguyên nhân):** `ros2 node list` rỗng dù process sống + domain khớp → ros2 daemon kẹt. Bypass `--no-daemon`. Phát hiện thêm driver LiDAR ngoài tự spawn `scan_to_scan_filter_chain` trùng tên với filter của mình → đã đổi tên bên mình thành `scan_to_scan_filter_main` trong `robot.launch.py`.
- **File đã sửa (chưa commit hết — kiểm tra `git status`):** `config/nav2/controller.yaml` (DWB), `planner_server.yaml` (`/`), `recovery.yaml` (`/` ×4), `ekf.yaml` (10Hz), `bno055_params_i2c.yaml` (25Hz), `amcl_config.yaml` (particles + tolerance), `launch/robot.launch.py` (tên filter), `TROUBLESHOOTING_GUIDE.md` (+Lỗi 16, 17).
- **Trạng thái bringup:** `Managed nodes are active` cả 2 manager lần đầu tiên. Còn dở: đặt pose (đã nhận 11.165,-8.485) → chờ hết spam out-of-bounds → test goal tự hành. AMCL vẫn drop scan khi TF trễ (frame `laser` của driver vs `laser_frame` của mình — backlog).
- **Bước tiếp theo:** 1) Test goal tự hành end-to-end. 2) Dọn filter thừa của driver ngoài. 3) Gộp frame laser về 1 mối.

#### [2026-09-09 10:45] - OpenCode (Muse Spark) — Viết lại TROUBLESHOOTING_GUIDE.md đầy đủ 15 lỗi (hiện tượng/tác hại/nguyên nhân/xử lý)
- **Trạng thái hiện tại:** Giữ nguyên 7 lỗi cũ, bổ sung: spawner timeout, mất UDP khi chạy (E1), CAN `0xEE01`/kẹt tải `0xEEEE`, Twist type, odom ngược hướng, nút Y nửa chết, EKF trễ hạn + reset spike, MPPI/RK3399, AMCL nhảy pose, 3 pitfalls firmware cấm tái phạm, cheatsheet mở rộng (controller list, TF echo, frame_id check).
- **File đã sửa:** `TROUBLESHOOTING_GUIDE.md` (viết lại toàn bộ 7 nhóm).
- **Lưu ý:** Tài liệu cũ ghi Jetson `.50`, chuẩn hiện tại `.10` — đã ghi chú verify trong guide mục 1.
- **Bước tiếp theo:** Test rút dây LAN kiểm tra E1 tự hồi phục trên xe thật.
---

#### [2026-09-09 10:35] - Antigravity (Gemini 3.8 Flash) — Hoàn tất chuẩn hóa 14 mục kỹ thuật, dọn sạch build target legacy & đồng bộ an toàn
- **Trạng thái hiện tại:**
  - **Chuẩn hóa Build Target:** Gỡ bỏ target build `zlac_udp_odom_node` khỏi `CMakeLists.txt` (vì hệ thống đã chuyển hẳn sang C++ `ros2_control` hardware interface `zlac_hardware_interface`). Chuyển file mã nguồn `src/zlac_udp_odom_node.cpp` vào `src/legacy/` và header `include/can_test_motor/zlac_udp_odom_node.hpp` vào `include/can_test_motor/legacy/` để tránh header mồ côi. Cập nhật banner thông báo trong `launch/legacy/teleop.launch.py` và `teleop_robot.launch.py`.
  - **Đồng bộ An toàn Deadman (Chuẩn công nghiệp):** Thống nhất đặt mặc định `enable_deadman:=true` trên toàn bộ hệ thống (`robot.launch.py` và `bringup_all.launch.py`). Khi thử nghiệm kê bổng xe không muốn giữ cần Deadman, người vận hành chủ động truyền cờ `enable_deadman:=false`.
  - **Dọn dẹp Config chết & Trùng lặp:**
    - `config/bno055_params_i2c.yaml`: Xóa bỏ hoàn toàn block `bno055:` nhân đôi thừa, chỉ giữ block `bno055_node:` duy nhất.
    - `config/ole2dv2.yaml`: Đã chuyển vào `config/legacy/ole2dv2.yaml`. Ghi chú rõ: Cấu hình OLE LiDAR thật sự chạy trên máy Jetson TX2 nằm ở `ros2_lidar/params/ole2dv2.yaml`.
    - `launch/lidar.launch.py`: Bỏ khai báo argument `ole_param_file` không sử dụng.
  - **Chuẩn hóa luồng LiDAR cho RPLidar:**
    - Cập nhật `launch/rplidar.launch.py`: Đưa luồng quét vào chuẩn toàn hệ thống: remap `/scan -> /scan_raw`, nạp bộ lọc `laser_filters` (`config/angular_filter.yaml` gọt góc $\pm 119^\circ$) phát ra `/scan`, và phát Static TF `base_link -> laser_frame` (`x=0.20, y=0.0, z=0.15`).
  - **Đồng bộ Tên Node & TF:**
    - `launch/teleop_mux.launch.py`: Đổi tên node `teleop_joy` thành `teleop_joy_node` đồng bộ với `robot.launch.py`.
    - `AGENT_HANDOVER_GUIDE.md`: Cập nhật toàn bộ tọa độ TF Laser thành `x=0.20, y=0.0, z=0.15`, child frame `laser_frame` kèm ghi chú: *"Số đo thực tế trên xe hiện tại, cần đo lại nếu đổi giá đỡ"*.
  - **Ghi nhận Backlog:** Topic `/safety_stop` cho `twist_mux` (chuẩn bị tích hợp bumper vật lý hoặc vùng bảo vệ an toàn lidar stop).
- **Cách verify nhanh trên Jetson TX2:**
  ```bash
  cd /home/nhatbot_ws/src/can_test_motor && git pull origin main
  cd /home/nhatbot_ws && colcon build --packages-select can_test_motor --symlink-install && source install/setup.bash
  # Chạy thử nghiệm hệ thống hoàn chỉnh:
  ros2 launch can_test_motor bringup_all.launch.py enable_deadman:=false
  ```
---

#### [2026-09-08 18:05] - Antigravity (Gemini 3.8 Flash) — Thông suốt Full-stack ROS 2 Control (ZLAC + STM32), OLE LiDAR (15Hz), IMU BNO055 & EKF Fusion
- **Trạng thái hiện tại:**
  - **Động cơ (ZLAC8015D + STM32 + W5500 `192.168.1.100:8888`):** Đã thông suốt 100% qua `ros2_control` C++ hardware interface (`ZlacHardwareInterface`). Khi phát lệnh `/diff_drive_controller/cmd_vel_unstamped` hoặc gạt tay cầm, 2 bánh xe quay mượt mà, phản hồi telemetry 50Hz (trễ khứ hồi RTT 0.2ms, `err=0x0000`, `vbus=27.8V`).
  - **LiDAR OLE 2D (`192.168.1.101:2368`):** Đã giải quyết triệt để lỗi mất tia quét, xuất bản topic `/scan` và `/scan_filtered` cực kỳ ổn định ở tần số chuẩn **15.000 Hz** (900 RPM).
  - **IMU BNO055 & EKF Fusion:** IMU hoạt động trên bus I2C-1 (50Hz), bộ lọc Kalman mở rộng (`robot_localization`) chạy ở **20.0 Hz** (chu kỳ 50.0ms theo `config/ekf.yaml`, cực kỳ mượt mà cho Nav2 và nhẹ tải cho CPU ARM Jetson TX2, hoàn toàn sạch bóng cảnh báo trễ hạn), dung hợp vận tốc bánh xe và góc xoay IMU, xuất bản ra topic **`/odometry/filtered`** (chính là Odom chuẩn cấp cho Nav2/SLAM).
- **Các sự cố then chốt đã phát hiện & khắc phục:**
  1. **Lỗi `Address already in use` (UDP Port 8888):** Tiến trình ROS 2 cũ khi tắt bằng Ctrl+C chưa kịp nhả port. Đã có script Python 1-dòng quét kernel `/proc/net/udp` để kill dứt điểm.
  2. **Xung đột kiểu dữ liệu `Twist` vs `TwistStamped`:** Trên ROS 2 Humble, `twist_mux` chỉ phát `Twist`. Đã đặt `use_stamped_vel: false` trong `diff_drive_controller.yaml` và remap `cmd_vel_out` sang `/diff_drive_controller/cmd_vel_unstamped`.
  3. **Khởi động Spawner tuần tự:** Trong `robot.launch.py`, cấu hình `RegisterEventHandler(OnProcessExit)` đảm bảo `joint_state_broadcaster` nạp xong mới kích hoạt `diff_drive_controller`, triệt tiêu lỗi timeout.
  4. **Ma sát tĩnh & thử nghiệm:** Khi test vận tốc thấp (`0.1 - 0.3 m/s`), mô-men xoắn ban đầu tương ứng tốc độ chậm (~15-18 RPM) khó thắng ma sát sàn. Luôn **kê bổng 2 bánh** khi kiểm tra telemetry/phần mềm.
  5. **Xung đột IP giữa LiDAR và STM32:** File `params/ole2dv2.yaml` cũ ghi nhầm `lidar_ip: 192.168.1.100` (trùng IP của STM32). Qua quét ARP (`arp -a`) tìm ra MAC thực tế của LiDAR ở `192.168.1.101`. Đã sửa toàn bộ file cấu hình về `192.168.1.101`.
  6. **Tiến trình LiDAR ngầm chiếm cổng UDP 2368:** Diệt sạch PID cũ bị treo từ sáng bằng `kill -9`.
  7. **Cơ chế Lifecycle của `lidar_driver`:** Node kết thúc Constructor ở `out2..` và cần sự kiện `configure` $\to$ `activate` từ `ole2dv2_launch.py` để bắt đầu quét tia laser.
  8. **Lỗi FastRTPS SHM lock (`open_and_lock_file failed`):** Giải quyết bằng cách dọn dẹp `rm -rf /dev/shm/fastrtps*` trước mỗi lần chạy.
- **File đã sửa / đồng bộ:**
  - `config/diff_drive_controller.yaml`: `use_stamped_vel: false`, tăng `cmd_vel_timeout: 0.5`.
  - `config/twist_mux_topics.yaml`: Bỏ `use_stamped: true` (chuẩn Twist).
  - `launch/robot.launch.py`: Remap sang `/diff_drive_controller/cmd_vel_unstamped`, kích hoạt tuần tự spawner, tự dọn SHM.
  - `src/teleop_joy.cpp` & `include/can_test_motor/teleop_joy.hpp`: Xuất bản tin `Twist` lên `/input_joy/cmd_vel`, ngắt truyền sau 3 frames dừng để nhường Nav2.
  - `src/zlac_hardware_interface.cpp`: Log định kỳ `[STM32_STAT]` 2s, fix build `steady_clock`.
  - `config/ole2dv2.yaml` & `params/ole2dv2.yaml` (thuộc package ngoài `ros2_lidar` trên Jetson TX2): Cập nhật `lidar_ip: 192.168.1.101`.
  - Tạo sổ tay: `TROUBLESHOOTING_GUIDE.md`.
- **Lệnh verify nhanh (Cheat sheet khởi động):**
  ```bash
  # 1. Dọn dẹp tiến trình cũ & rác SHM:
  rm -rf /dev/shm/fastrtps*
  kill -9 $(ps -ef | grep -E 'ros2_control_node|zlac|lidar|laser_filters|twist_mux' | grep -v grep | awk '{print $2}') 2>/dev/null

  # 2. Khởi chạy toàn bộ hệ thống Robot:
  source /home/nhatbot_ws/install/setup.bash
  ros2 launch can_test_motor robot.launch.py enable_deadman:=false

  # 3. Kiểm tra các topic đầu ra ở Terminal khác:
  ros2 topic hz /scan                     # Đạt chuẩn ~15.0 Hz
  ros2 topic hz /odometry/filtered        # Đạt chuẩn ~20.0 Hz (EKF Fusion mượt mà)
  ros2 topic echo /diff_drive_controller/odom  # Phản hồi vận tốc bánh xe
  ```
- **Bước tiếp theo:**
  1. Thử nghiệm lái xe dưới sàn với tải trọng thực tế, căn chỉnh vận tốc tối đa và gia tốc nếu cần.
  2. Bắt đầu tích hợp Cartographer / SLAM Toolbox để quét và dựng bản đồ 2D cho nhà xưởng / phòng lab.
---

#### [2026-09-06 19:45] - OpenCode (Muse Spark) — Chuyen 2 node Python sang C++ (ament_cmake), giu Python fallback
- **Trang thai:** Da viet xong C++ 1-1 cho ca hai node, migrate build sang `ament_cmake` theo mau `differential_drive` (EIU-FABLAB-AMR). Launch file GIU NGUYEN (executable khong doi).
- **File moi:** `include/can_test_motor/zlac_udp_odom_node.hpp`, `src/zlac_udp_odom_node.cpp` (~500 dong Python -> C++: POSIX UDP socket + SO_RCVTIMEO 50ms, `std::thread` RX + `std::mutex` odom/comm + `atomic<bool>`, CRC16, RK2 odometry, covariance y het Python, `RCLCPP_*_THROTTLE` thay throttle Python); `include/can_test_motor/teleop_joy.hpp`, `src/teleop_joy.cpp` (deadman index 4/9, turbo 5/10, estop toggle, reset_odom client + /set_pose EKF, publish_stop khi tat).
- **File sua:** `package.xml` (build_type `ament_python` -> `ament_cmake`, them `buildtool_depend ament_cmake` + `rclcpp/std_msgs/std_srvs/tf2/tf2_geometry_msgs` + test_depend lint, GIU `rclpy` cho fallback); `CMakeLists.txt` (MOI: C++17, -Wall -Wextra -Wpedantic, 2 executables `zlac_udp_odom_node` + `teleop_joy`, install PROGRAMS giu ban *.py fallback, install launch+config).
- **Chuan ap dung (tham khao):** `differential_drive/CMakeLists.txt + package.xml + motor_controller.hpp/.cpp + odom_estimator.hpp/.cpp` (EIU repo: tach hpp/cpp, declare/get_parameter, QoS KeepLast, tf2 broadcaster unique_ptr, main try/catch + node.reset + rclcpp::ok) + `ros2/examples rclcpp minimal_publisher` (Node subclass + wall_timer + bind).
- **Chua verify:** Chua build (may Windows, khong co ROS2). Can chay tren Jetson/Ubuntu: `colcon build --packages-select can_test_motor` + `ament_cpplint/uncrustify` neu lint bao loi.
- **Buoc tiep theo:** 1) Build tren may ROS2, sua loi bien dich neu co. 2) Chay `ros2 launch can_test_motor teleop.launch.py`, so sanh /odom + /cmd_vel voi ban Python. 3) Khi C++ on dinh, xoa `setup.py/setup.cfg/resource/` (hien thua, bi bo qua khi build ament_cmake) + xoa install PROGRAMS neu muon bo fallback.
- **Luu y:** `setup.py/setup.cfg/resource/can_test_motor` van nam tren dia (legacy ament_python) nhung duoc bo qua; dung xoa truoc khi C++ build xanh.

#### [2026-09-06 19:30] - Antigravity (Gemini 3.8 Flash) — Phát hiện nhatbot_firmware ĐÃ BỊ XÓA, thay bằng Python controller
- **Trạng thái hiện tại:** Đang đọc code ros2_control của repo cũ EIU-FABLAB-AMR. Phát hiện quan trọng: `nhatbot_firmware/` (ros2_control C++ core với `NhatbotInterface`, `driver_manager.hpp`, `zlac_sdk.cpp`) **KHÔNG CÒN TỒN TẠI** trên branch main (404). Đã bị thay thế bằng `differential_drive/differential_drive_controller.py` (Python-based).
- **File đã đọc:** `hardware_interface.ros2_control.xacro` (reference plugin đã mất), `differential_drive/src/motor_controller.cpp`, `differential_drive/src/odom_estimator.cpp`, `differential_drive/differential_drive_controller.py`, `nhatbot_controller/src/nav2_dynamic_window_pure_pursuit_controller.cpp`, `nhatbot_controller/include/nhatbot_controller/lqr_node.hpp`, `nhatbot_msgs/msg/ZlacStatus.msg`.
- **Phát hiện kiến trúc mới thay thế:**
  - `differential_drive_controller.py`: Sub `/nhatbot_controller/cmd_vel` → tính RPM → pub `/nhatbot_controller/wheel_rotational_vel`. Sub `/nhatbot_firmware/JointState` → pub `/nhatbot_controller/odom` + TF.
  - `odom_estimator.cpp`: Sub `/nhatbot/JointState`, pub `/nhatbot/odom`.
  - `motor_controller.cpp`: Sub `/nhatbot/cmd_vel`.
- **File đã sửa:** `AGENT_HANDOVER_GUIDE.md` — cập nhật mục 10.5, 10.6 để phản ánh `nhatbot_firmware` đã bị xóa, thay bằng Python controller.
- **Việc còn dở / Bước tiếp theo:** Đợi user xác nhận kiến trúc đích. Hướng 2 (dùng `zlac_udp_odom_node` chuẩn `/cmd_vel→/odom`) vẫn đang giữ nguyên, không thay đổi.
- **Cách verify nhanh:** `gh api repos/NhatTran-97/EIU-FABLAB-AMR/contents/nhatbot_firmware --jq '.message'` → trả về 404.
- **Lưu ý / Hố mới phát hiện:** `hardware_interface.ros2_control.xacro` trên repo cũ vẫn reference `nhatbot_interface/NhatbotInterface` — plugin này ĐÃ MẤT. Khi code, không dùng file xacro này làm base. Thay vào đó, `zlac_udp_odom_node.py` là node LỰA CHỌN chính cho hệ mới.
- **Trạng thái hiện tại:** Đã kích hoạt và kiểm thử thực tế thành công cảm biến OLE LiDAR qua mạng switch 5V.
  - Giải quyết bài toán trùng IP xuất xưởng: Đổi IP LiDAR từ `192.168.1.100` sang `192.168.1.101` trên Web GUI OLE (giữ nguyên STM32 ở `192.168.1.100`).
  - Đã cấu hình Host Destination trên Web OLE: IP `192.168.1.10` (Jetson TX2), Port UDP `2368`.
  - Driver ROS 2: Package `ros2_lidar` (`/home/nhatbot_ws/src/nhatbot_drivers/oleros2/src/ros2_lidar`).
  - Node: `lidar_driver` (LifecycleNode) + `scan_to_scan_filter_chain` (laser_filters).
  - Tần số quét thực tế đạt **15.0 Hz** cực kỳ ổn định (std dev 0.0035s), góc quét toàn cảnh 360° ($-\pi \rightarrow +\pi$), bán kính tối đa 50m.
  - Topics hoạt động: `/scan` và `/scan_filtered`.
  - Static TF chuẩn xác: `base_link -> laser_frame` (`[0.20, 0.0, 0.15, 0, 0, 0]`) - Số đo thực tế trên xe hiện tại, cần đo lại nếu đổi giá đỡ.
  - Tích hợp launch file: `launch/ole_lidar.launch.py` và `launch/lidar.launch.py` trong package `can_test_motor`.
- **Cách verify nhanh:**
  ```bash
  ros2 launch ros2_lidar ole2dv2_launch.py
  # hoặc
  ros2 launch can_test_motor ole_lidar.launch.py
  # Kiểm tra dữ liệu:
  ros2 topic hz /scan
  ros2 topic echo /scan --once
  ```
---

#### [2026-09-06 17:13] - Antigravity (Gemini 3.8 Flash) - Tối ưu tần số EKF xuống 30Hz cho Jetson TX2 & Giải thích Reset Spike
- **Hiện tượng lỗi:** `[ekf_node-4] Failed to meet update rate! Took 0.023478s / 0.020229s`. Chu kỳ 50Hz (20.0ms) bị quá tải nhẹ (~2-3ms) do năng lực tính toán CPU ARM Cortex-A57 trên Jetson TX2.
- **Giải pháp & File đã sửa:**
  - `config/ekf.yaml`: Hạ `frequency: 30.0` (chu kỳ 33.3ms, dư 10-13ms headroom an toàn cho Jetson TX2 tính toán), tắt `print_diagnostics: false` để giảm overhead CPU.
  - Cảm biến đầu vào vẫn giữ nguyên 50Hz (UDP STM32 50Hz + BNO055 50Hz), EKF nhận đủ toàn bộ các gói tin và cập nhật ma trận với tốc độ 30Hz mượt mà cho Nav2.
- **Hiện tượng Reset Spike (đã kiểm tra thực tế & xác nhận an toàn):**
  - Khi xe chạy bình thường: 100% không còn bất kỳ cảnh báo nào.
  - Khi người dùng nhấn nút Reset (Y / Tam giác): Xuất hiện đúng 1 dòng duy nhất `Took 0.03356s` (chỉ vượt ngưỡng 33.33ms đúng 0.23ms) do tác vụ nạp lại ma trận `/set_pose`. Đây là hiện tượng bình thường, vô hại và không làm mất dữ liệu. Nếu cần xóa sạch 100%, có thể hạ xuống 25Hz.
- **Cách verify nhanh:**
  ```bash
  cd /home/nhatbot_ws/src/can_test_motor && git pull origin main
  cd /home/nhatbot_ws && colcon build --packages-select can_test_motor --symlink-install && source install/setup.bash
  ros2 launch can_test_motor ekf.launch.py
  ```
  -> Khi chạy bình thường sạch bóng cảnh báo, `/odometry/filtered` ổn định ở 30Hz.
---

#### [2026-09-06 17:10] - Antigravity (Gemini 3.8 Flash) - Kích hoạt Bộ lọc Dung hợp Cảm biến EKF (robot_localization)
- **Trạng thái hiện tại:** Đã xây dựng hoàn chỉnh hệ thống dung hợp EKF 50Hz kết hợp Odometry bánh xe và IMU BNO055.
  - Tạo launch file tổng hợp `launch/ekf.launch.py`: Khởi chạy đồng bộ BNO055 (50Hz NDOF), Static TF `base_link -> imu_link`, `zlac_udp_odom_node` với `publish_tf: False`, bộ lọc `robot_localization/ekf_node` nạp `config/ekf.yaml`, và cụm điều khiển tay cầm gamepad (tùy chọn, mặc định bật).
  - Cập nhật `config/ekf.yaml`: Đặt `publish_tf: true` (EKF phát TF duy nhất `odom -> base_link`), `imu0_relative: true` (triệt tiêu góc lệch từ trường lúc bật máy, đưa Yaw ban đầu về 0).
  - Cập nhật `scripts/teleop_joy.py`: Thêm cơ chế phát lệnh `/set_pose` khi người dùng nhấn nút Y / Tam giác trên tay cầm, giúp reset đồng thời cả Odometry thô và bộ lọc EKF về $(0,0,0)$.
  - Sửa `launch/teleop_robot.launch.py`: Đổi package name cũ `project_1` sang `can_test_motor`.
  - Cập nhật `package.xml`: Khai báo thêm phụ thuộc `robot_localization` và `joy`.
- **File đã tạo/sửa:**
  - `launch/ekf.launch.py` (Mới)
  - `config/ekf.yaml`
  - `scripts/teleop_joy.py`
  - `launch/teleop_robot.launch.py`
  - `package.xml`
  - `AGENT_HANDOVER_GUIDE.md`
- **Lệnh đã chạy & kết quả:** `python -m py_compile` tất cả file đều đạt 100% OK.
- **Cách verify nhanh:**
  ```bash
  sudo apt update && sudo apt install -y ros-humble-robot-localization
  cd /home/nhatbot_ws/src/can_test_motor && git pull origin main
  cd /home/nhatbot_ws && colcon build --packages-select can_test_motor --symlink-install && source install/setup.bash
  ros2 launch can_test_motor ekf.launch.py
  # Kiểm tra dữ liệu:
  ros2 topic echo /odometry/filtered
  ros2 run tf2_ros tf2_echo odom base_link
  ```
---

#### [2026-09-06 16:53] - Antigravity (Gemini 3.8 Flash) - Giới hạn tốc độ max 0.3 m/s và tắt Velocity Smoother trên ROS 2
- **Trạng thái hiện tại:** Đã điều chỉnh tốc độ tay cầm giới hạn tối đa 0.3 m/s theo yêu cầu an toàn. Tắt bộ lọc gia tốc phần mềm trên ROS 2 (`enable_smoother = False`) để nhường việc điều tiết tăng/giảm tốc cho phần cứng driver ZLAC8015D (Profile Accel 700ms, Decel 900ms). Cập nhật package name `can_test_motor` trong `teleop.launch.py`.
- **File đã sửa:** 
  - `scripts/zlac_udp_odom_node.py`: Thêm cờ `enable_smoother` (default False), `max_linear_velocity = 0.3`.
  - `scripts/teleop_joy.py`: `scale_linear_normal = 0.3`, `scale_linear_turbo = 0.3`, `scale_angular = 0.5`.
  - `launch/teleop.launch.py`: Cập nhật `package='can_test_motor'`, tốc độ 0.3 m/s, truyền `enable_smoother: False`.
- **Lệnh đã chạy & kết quả:** `python -m py_compile` cả 3 file đều đạt 100% OK.
- **Cách verify nhanh:** `ros2 launch can_test_motor teleop.launch.py` -> đẩy kịch cần joystick xe chạy tối đa 0.3 m/s, tăng/giảm tốc mượt mà do driver tự hãm.
---

#### [2026-09-06 16:25] - Antigravity (Gemini 3.8 Flash) - Hoàn thành Hiệu chuẩn IMU BNO055 và Lưu Offsets
- **Trạng thái hiện tại:** Hiệu chuẩn thực tế BNO055 trên Jetson TX2 thành công xuất sắc (3,3,3,3). Đã gọi service trích xuất mảng offsets thực tế và lưu vĩnh viễn vào `config/bno055_params_i2c.yaml`, bật `set_offsets: true`.
- **Thông số offsets thực tế đo được (2026-09-06):**
  - `offset_acc: [65503, 2, 65501]`, `radius_acc: 1000`
  - `offset_mag: [65341, 366, 65232]`, `radius_mag: 453`
  - `offset_gyr: [0, 65534, 65535]`
- **File đã sửa:** `config/bno055_params_i2c.yaml`
- **Bước tiếp theo:** Khởi động lại launch file để xác nhận cảm biến tự nạp offsets ngay khi bật nguồn mà không cần múa lại, sau đó chuyển sang tích hợp bộ lọc EKF / Nav2.
- **Cách verify nhanh:** `ros2 launch can_test_motor bno055.launch.py` -> log hiển thị `Current sensor offsets` khớp với các giá trị trên.
---

#### [2026-09-06 08:50] - Antigravity (Gemini 3.8 Flash) - Cấu hình IMU BNO055 (50Hz I2C), Launch File và Bộ lọc EKF
- **Trạng thái hiện tại:** Đã tạo toàn bộ file cấu hình và launch chuẩn cho BNO055 + EKF robot_localization trong `Can_test_motor`. Sẵn sàng đấu nối I2C và test trên Jetson TX2.
- **File đã tạo/sửa:** 
  - `config/bno055_params_i2c.yaml`: Cấu hình driver BNO055 chạy 50Hz, NDOF mode, bus 1, addr 0x28, `set_offsets: false` cho bước calib ban đầu.
  - `launch/bno055.launch.py`: Khởi động node `bno055` và `static_transform_publisher` (`base_link -> imu_link`).
  - `config/ekf.yaml`: Cấu hình bộ lọc EKF 50Hz dung hợp `/odom` (vận tốc vx) và `/bno055/imu` (hướng yaw + vận tốc góc vyaw).
- **Lệnh đã chạy & kết quả:** `python -m py_compile launch/bno055.launch.py` thành công 100% không lỗi cú pháp.
- **Việc còn dở / Bước tiếp theo:** 
  1. Đấu dây I2C từ BNO055 sang J21 Jetson TX2 (Pin 1: 3.3V, Pin 27: SDA, Pin 28: SCL, Pin 9: GND; COM3=GND).
  2. Chạy `sudo i2cdetect -y -r 1` kiểm tra địa chỉ `0x28`.
  3. Chạy launch BNO055, thực hiện quy trình xoay cảm biến để hiệu chuẩn 3-3-3-3.
  4. Gọi service `/bno055/calibration_request` lấy offsets mới cập nhật vào `config/bno055_params_i2c.yaml` và bật `set_offsets: true`.
  5. Chạy EKF và kiểm tra `/odometry/filtered`.
- **Cách verify nhanh:** `ros2 topic hz /bno055/imu` (đạt 50Hz ổn định) và `ros2 topic echo /bno055/calib_status`.
---

---

## 🔄 10. TỔNG HỢP REPO CŨ EIU-FABLAB-AMR & KẾ HOẠCH CHUYỂN GIAO (2026-09-06)

> **Nguồn:** https://github.com/NhatTran-97/EIU-FABLAB-AMR/tree/main/nhatbot_drivers
> **Mục tiêu user:** Chuyển giao hệ cũ (Modbus) sang hệ mới (CAN + Ethernet UDP). Chốt hướng 2 (dùng `zlac_udp_odom_node` chuẩn `/cmd_vel` -> `/odom`), hiện tại CHỈ tổng hợp, CHƯA code.

### 10.1 Hệ cũ có gì (Modbus RTU trực tiếp, không gateway)
- Kiến trúc: `PC --USB-RS485 Modbus RTU 115200, slave 1--> ZLAC8015D`.
- `zlac8015d_driver/` (ROS2 C++ Modbus trực tiếp):
  - `src/zlac8015d_driver.cpp`: `modbus_new_rtu("/dev/zlac_8015d", 115200)`, timeout 1s. API: `setRPM / getRPM (/10) / getWheelsTravelled (0x20A7 4 regs) / getBatteryVoltage (*0.01) / getMotor-DriverTemp / getMotorFaults / enable(0x08)-disable(0x07)-eStop(0x05)-clearAlarm(0x06)`.
  - `src/zlac_interfaces.cpp`: node `zlac_driver_node` sub `/nhatbot/wheel_rotational_vel Float32MultiArray rad/s` -> RPM -> `setRPM(-left, right)`, pub `/nhatbot/JointState` 10Hz (đang comment, không pub thực), service reset encoder.
  - Thanh ghi: `0x200E control, 0x200D mode (1 rel/2 abs/3 vel), 0x2080/2081 accel, 0x2082/2083 decel, 0x2088/2089 cmd RPM, 0x20AB/AC fb RPM, 0x20A1 voltage, 0x20A4/0x20B0 temp, 0x2005 clear pos, 0x20A5/A6 fault`.
  - Params (`node_parameters.hpp`): `modbus_port /dev/zlac_8015d, baud 115200, accel/decel 1000ms, max_rpm 200, cpr 4096, wheel_radius 0.0535, travel_in_one_rev 0.336`.
- `nhatbot_firmware/` (bản ros2_control chạy Nav2):
  - `src/nhatbot_hw_interface.cpp`: `NhatbotInterface : SystemInterface`, export `position+velocity state / velocity command`, `read()` lấy pos rad + vel rad/s, `write()` đổi rad/s -> RPM.
  - `include/.../driver_manager.hpp`: singleton + mutex bọc `ZLAC8015D_SDK`, `init()` = `enable + mode SPEED_RPM + accel 100 / decel 100`.
  - `src/zlac_sdk.cpp`: bản SDK đầy đủ, `modbus_fail_read_handler retry 3 lần`, `autoReconnect/healthCheck`, đảo chiều `setRPM(left, -right)`, `get_wheels_tick (Left, -Right)`.
- Vệ tinh: `bno055` IMU, `oleros2` LiDAR OLE 2D/3D (`/scan`, `laser_data_frame`), `rplidar_ros` submodule, `laser_filters/filters`, `peripheral_interfaces/voices`.
- Nhược điểm: Modbus blocking ~10Hz, latency cao, hay rớt phải reconnect, PC dí trực tiếp driver, không watchdog cứng.

### 10.2 Đối chiếu với hệ mới Can_test_motor (CAN + Ethernet)
- Kiến trúc: `PC --UDP 50Hz--> STM32F103+W5500 (192.168.1.100:8888) --CANopen 500kbps--> ZLAC`.
- Down 12B `AA 55 v w CRC16`, Up 22B `55 AA vel_a/b (0.1RPM) pos_a/b error current_a/b voltage`.
- STM32 lo kinematics, watchdog 250ms tự phanh, watchdog CAN 1.5s (`0xEE01`), bảo vệ kẹt (`0xEEEE`), SDO `0x60FF` + TPDO `0x181/281/381/481` + SYNC 20ms.
- ROS2 C++ ros2_control Hardware Interface (`src/zlac_hardware_interface.cpp`): giao tiếp UDP 50Hz, export state/command interfaces cho `diff_drive_controller`, kết nối EKF (`robot_localization` 20Hz), điều phối `twist_mux`. (Bản Python cũ `zlac_udp_odom_node.py` đã lưu dự phòng trong `scripts/legacy/`).
- Trùng khớp 100%: `wheel_radius 0.0535, cpr 4096, travel 0.336 (=2*pi*R)`, cùng mode vel RPM, cùng đảo chiều motor B.
- Khác biệt: `max_rpm 200` cũ vs `1.5 m/s (~90 RPM)` mới; `accel 1000/100ms` cũ vs `700/900ms + smoother` mới; topic `/nhatbot/*` cũ vs `/cmd_vel /odom` mới; fault Modbus regs cũ vs `error_code 0xEEEE/0xEE01` mới.

### 10.3 Kế hoạch chuyển giao (hướng 2, chưa code)
1. Giữ tầng trên: Nav2/SLAM, OLE/rplidar, BNO055, voices. Bỏ `zlac8015d_driver + nhatbot_hw_interface/DriverManager` Modbus.
2. Thay chân đế: `diff_drive_controller` xuất `/cmd_vel` cắm vào `zlac_udp_odom_node`; lấy `/odom` từ UDP node trả về cho Nav2/EKF thay `JointState` cũ.
3. Mapping khi code: copy `wheel_radius/base/cpr/motor_b_reverse` sang YAML mới; viết bridge `/odom` -> `joint_states` giả nếu Nav2 còn cần + `/battery_voltage + fault` -> `/diagnostics`; đổi `modbus_port` thành `stm32_ip/port`; verify `ping 192.168.1.100 <1ms` + `ros2 topic echo /odom`; watchdog STM32 thay `tryReconnectEvery`.
- Trạng thái: ĐÃ tổng hợp xong 2026-09-06, CHƯA sửa code nào. Agent sau đọc mục này + mục 9 rồi hỏi user `code đi?` mới làm.

### 10.4 IMU BNO055 (đọc kỹ 2026-09-06, nguồn: EIU-FABLAB-AMR/nhatbot_drivers/bno055)
- Driver ROS2 Python (gốc flynneva/bno055), Bosch BNO055 9-DOF fusion cứng.
- File lõi: `bno055/bno055.py` (node `bno055`, 2 timer + `threading.Lock`), `bno055/sensor/SensorService.py` (`configure()` check chip ID 0xA0, UNIT_SEL 0x83, axis remap; `get_sensor_data()` burst 45B từ 0x08, normalize quaternion tay; `get_calib_status()` JSON sys/gyro/accel/mag), `bno055/params/NodeParameters.py`, `params/bno055_params_i2c.yaml` (file đang dùng), `bno055/registers.py`, `connectors/i2c.py+uart.py`, `launch/bno055.launch.py`.
- Cấu hình đang chạy: `i2c bus 1 addr 0x28, data_query 100Hz, calib 0.1Hz, frame imu_link, mode 0x0C NDOF, placement P0, factors acc100/mag16M/gyr900/grav100, set_offsets true + offsets xe cũ`.
- Topics: `bno055/imu, bno055/imu_raw, bno055/mag, bno055/grav, bno055/temp, bno055/calib_status`, service `bno055/calibration_request`. TF tĩnh: `base_link -> imu_link [0.175, -0.048, 0.041, 0,0,0]`.
- Lưu ý chuyển giao: `Can_test_motor` hiện CHƯA có IMU. Bê sang phải kiểm tra lại bus I2C, đo lại TF + P0-P7, calib lại offsets (offsets cũ của xe khác), hạ 100Hz -> 50Hz nếu warn `skipping query cycle` để đồng bộ vòng UDP 50Hz. Chi tiết các bước xem hướng dẫn vận hành (user hỏi riêng, không code vội).

### 10.5 Các file còn lại cần thay đổi (CHỈNH SỬA 2026-09-06 — nhấn mạnh: nhatbot_firmware ĐÃ BỊ XÓA)

> ⚠️ **THUẬT TOÁN QUAN TRỌNG:** `nhatbot_firmware/` (ros2_control C++ core) **KHÔNG CÒN TỒN TẠI** trên branch main của EIU-FABLAB-AMR (404). Đã bị xóa và thay thế hoàn toàn bằng Python-based architecture.

1. **ĐÃ BỎ HẾT (đặc thù Modbus):** `nhatbot_firmware` ros2_control (`nhatbot_hw_interface.cpp`, `driver_manager.hpp`, `zlac_sdk.cpp`, `motor_interfaces.xml/sensor_*.xml`, `launch/bringup_hardware_interface.launch.py`) + `zlac8015d_driver/params/motor_driver_params.yaml` (`modbus_port /dev/ttyUSB0`) — **đã bị xóa khỏi repo**, không cần xóa nữa. Hướng 2 dùng `zlac_udp_odom_node` thẳng, không cần `controller_manager`.

2. **Kiến trúc thay thế hiện tại trong EIU-FABLAB-AMR (Python-based):**
   - `differential_drive/differential_drive_controller.py` — Node Python thay thế ros2_control:
     - Sub `nhatbot_controller/cmd_vel` (Twist) → tính wheel RPM → pub `nhatbot_controller/wheel_rotational_vel` (Float32MultiArray)
     - Sub `nhatbot_firmware/JointState` (encoder) → tính odometry → pub `nhatbot_controller/odom` + TF `odom→base_link`
     - Service `reset_odom`
     - Params: `wheel_radius 0.0535`, `wheel_separation 0.45`, `max_linear_velocity 0.6`, `max_angular_velocity 0.4`
   - `differential_drive/src/odom_estimator.cpp` — C++ node thay thế, sub `nhatbot/JointState`, pub `nhatbot/odom` + TF
   - `differential_drive/src/motor_controller.cpp` — C++ node, sub `nhatbot/cmd_vel`, pub wheel commands
   - `nhatbot_controller/src/nav2_dynamic_window_pure_pursuit_controller.cpp` — Nav2 plugin custom (DPW)
   - `nhatbot_controller/include/nhatbot_controller/lqr_node.hpp` — LQR controller header

3. **Sửa `nhatbot_firmware/config/diff_drive_controller.yaml`** (file vẫn còn trên repo nhưng reference plugin đã mất): giữ `wheel_separation 0.45 / wheel_radius 0.0535`; tắt 1 bên TF (`enable_odom_tf` vs `publish_tf` của UDP node, tránh double broadcast `odom->base_link`); kiểm tra lại đảo tên `left_wheel_names: [wheel_right_joint]` theo dây xe mới; nâng limits cũ (`max_velocity 0.5/accel 0.3`) lên theo xe mới (`1.5/0.8`); bỏ `SensorBroadcaster` Modbus. Giữ `update_rate 50` khớp UDP 50Hz.

4. **Sửa `peripheral_interfaces/nhatbot_status.py`:** viết lại sub `/nhatbot/zlac_status (ZlacStatus)` + `/safety_stop` sang `/battery_voltage` + `error_code 0xEEEE/0xEE01` của UDP node; đo lại ngưỡng pin (`FULL 29.8/WARN 28.0/LOW 25.5` là của pack cũ); kiểm tra lại map chân Jetson.GPIO BOARD theo dây mới. Giữ `audio_server/client + voices/*.mp3`.

5. **Giữ, chỉ remap:** `filters`, `laser_filters` (sửa `frame_id laser_data_frame` + `/scan`); `rplidar_ros`, `oleros2` (fix IP qua switch + `ole2dv2.yaml`); `odom_calibration/` (chạy lại lấy `wheel_multiplier`, đang 1.0).

6. **Sửa `nhatbot_description/urdf/hardware_interface.ros2_control.xacro`:** file vẫn còn trên repo nhưng reference plugin `nhatbot_interface/NhatbotInterface` đã mất → cần xóa hoặc comment ra, thay bằng tham chiếu đến Python controller nếu cần.

- **Thứ tự khi code:** diff_drive yaml (TF + limit) -> nhatbot_status (pin/lỗi) -> filters frame -> calib odom.
- **Thứ tự khi code:** diff_drive yaml (TF + limit) -> nhatbot_status (pin/lỗi) -> filters frame -> calib odom.

### 10.6 Toàn repo EIU-FABLAB-AMR (quét root 2026-09-06, CHỈNH SỬA 2026-09-06)
- Repo cũ là full-stack AMR + tay máy (~19 packages), xe mới `Can_test_motor` hiện mới có tầng chân đế (STM32 gateway + `zlac_udp_odom_node` + teleop).
- **Bê sang, sửa nhẹ (tầng trên, không dính Modbus):** `nhatbot_description` (URDF/meshes, đo lại xe mới + TF IMU/lidar), `nhatbot_localization` (EKF, đổi input sang `/odom` UDP 50Hz + `/bno055/imu`), `nhatbot_mapping / nhatbot_navigation / nav2` (SLAM online_async, Nav2, nav_to_pose, rviz; remap odom/scan/tf + nâng `max_vel 0.5->1.5`), `nhatbot_safety` (`/safety_stop`), `nhatbot_twist_teleop`, `differential_drive` (Python controller), `nhatbot_behavior/controller/utils`, `nhatbot_msgs`, `scripts/maps/rviz` trong `nhatbot_stack`. Trigger an toàn viết lại từ `error_code 0xEEEE/0xEE01 + /battery_voltage`.
- **ĐÃ BỊ XÓA KHỎI REPO:** toàn bộ `nhatbot_firmware` (ros2_control C++ core) — thay bằng Python `differential_drive_controller.py`.
- **Để sau:** `nhatbot_dobot_magician`, `vision_perception` (chỉ bê khi xe mới có tay máy/camera), `nhatbot_ros2_basic` demo.

---

## 🔭 11. CẢM BIẾN LIDAR (OLE Oleros2 + RPLidar) - ĐÃ HOÀN THÀNH & HOẠT ĐỘNG THỰC TẾ

> **Trạng thái:** **ĐÃ HOÀN THÀNH 100% & ĐÃ KIỂM THỬ THỰC TẾ TRÊN XE (06/09/2026)**.  
> Cả 3 thiết bị (Jetson TX2, STM32 W5500, OLE LiDAR) đã thông mạng Gigabit qua Switch 5V mượt mà với độ trễ < 0.5ms.

### 11.1 Tổng quan hệ thống LIDAR thực tế

| Thành phần | Cấu hình thực tế | Ghi chú |
|:---|:---|:---|
| **Model LiDAR** | **OLE Oleros2 (OLE_2D_V2)** | Quét 360 độ toàn cảnh ($-\pi \rightarrow +\pi$) |
| **Giao thức mạng** | Ethernet UDP qua Switch 5V | Bắn gói tin 1240 bytes về cổng `2368` của Jetson |
| **IP Thiết bị** | • Jetson TX2: `192.168.1.10`<br>• STM32 W5500: `192.168.1.100`<br>• OLE LiDAR: **`192.168.1.101`** | Đã đổi IP trên Web GUI OLE để tránh trùng IP `100` |
| **Package ROS 2** | `ros2_lidar` | Thư mục: `nhatbot_drivers/oleros2/src/ros2_lidar`. Driver nạp params từ `ros2_lidar/params/ole2dv2.yaml`. Mẫu lịch sử nằm tại `config/legacy/ole2dv2.yaml`. |
| **Node thực thi** | `lidar_driver` (LifecycleNode) | Tự động configure & activate |
| **Bộ lọc tia** | `scan_to_scan_filter_chain` (`laser_filters`) | Nạp `config/angular_filter.yaml` (gọt góc sau lưng xe $\pm 119^\circ$) |
| **Topics xuất ra** | **`/scan_raw`** (thô 360°) $\to$ **`/scan`** (đã lọc góc) | Tần số đo thực tế: **15.0 Hz** cực kỳ ổn định. Nav2 & AMCL nghe trực tiếp `/scan` |
| **Static TF chuẩn** | `base_link -> laser_frame` | Tọa độ: `x = 0.20 m, y = 0.0 m, z = 0.15 m`<br>*(Số đo thực tế trên xe hiện tại, cần đo lại nếu đổi giá đỡ)* |

### 11.2 Sơ đồ mạng Switch 5V hoàn chỉnh
```
[Jetson TX2]   IP: 192.168.1.10  (Port 2368 UDP) ─┐
[STM32 W5500]  IP: 192.168.1.100 (Port 8888 UDP) ─┼──→ [Switch 5V 5-Port Gigabit]
[OLE LiDAR]    IP: 192.168.1.101 (Port 2368 UDP) ─┘          (Subnet: 255.255.255.0)
```
- Ping cả 3 thiết bị đồng thời: `0.32 ~ 0.37 ms`, 0% rớt gói.
- Băng thông tải rất nhẹ, Switch 5V gánh mượt mà.

### 11.3 Cách khởi chạy & Kiểm tra
```bash
# Khởi chạy driver LiDAR:
ros2 launch ros2_lidar ole2dv2_launch.py
# (hoặc qua package can_test_motor):
ros2 launch can_test_motor ole_lidar.launch.py

# Kiểm tra dữ liệu:
ros2 topic hz /scan          # Đạt ~15.0 Hz
ros2 topic echo /scan --once # Xem mảng ranges quét 360 độ
```
- **Repo:** `github.com/olelidar/oleros2`
- **Giao thức:** Ethernet UDP dùng `libpcap` (bắt gói tin từ mạng)
- **Cần file cấu hình:** `ole2dv2.yaml` (chưa đọc nội dung cụ thể trong repo cũ)
- **Topics phát ra:**
  - `/scan` — `sensor_msgs/LaserScan` (2D scan)
  - `/laser_data_frame` — `sensor_msgs/PointCloud2` hoặc dạng frame riêng
  - Có thể kèm `/imu` nếu OLE có tích hợp IMU

#### 11.3.2 Cấu hình mạng OLE
```yaml
# ole2dv2.yaml (cấu hình mẫu - cần verify lại từ driver)
ole2d:
  ros__parameters:
    ip_address: "192.168.1.x"       # IP tĩnh của OLE trên cùng subnet
    subnet_mask: "255.255.255.0"
    udp_port: 60001                  # Cổng UDP nhận dữ liệu (thường 60001-60002)
    frame_id: "laser_frame"          # Frame ID của LIDAR
    rpm: 10                          # Tốc độ quay (10 Hz mặc định)
    scan_frequency: 10.0
    range_min: 0.15                  # Khoảng cách tối thiểu (m)
    range_max: 12.0                  # Khoảng cách tối đa (m)
    angle_min: -3.14159              # Góc bắt đầu (-π)
    angle_max: 3.14159               # Góc kết thúc (+π)
    angle_increment: 0.00872665       # Tính từ 360° / số điểm
    scan_time: 0.1                   # Thời gian quét 1 vòng (s)
```

#### 11.3.3 Launch file cho OLE
```python
# launch/ole_lidar.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='oleros2',
            executable='oleros2_node',
            name='ole_lidar',
            output='screen',
            parameters=[
                os.path.join(get_package_share_directory('can_test_motor'), 'config', 'ole2dv2.yaml'),
                {'frame_id': 'laser_frame'},
            ],
        ),
    ])
```

#### 11.3.4 TF cho LiDAR (OLE & RPLidar)
- Static TF chuẩn: `base_link → laser_frame`
- Tọa độ thực tế đo trên xe: `x = 0.20 m, y = 0.0 m, z = 0.15 m, yaw = 0, pitch = 0, roll = 0` (cần đo lại nếu đổi giá đỡ).
- Static transform publisher:
  `ros2 run tf2_ros static_transform_publisher --x 0.20 --y 0.0 --z 0.15 --yaw 0.0 --pitch 0.0 --roll 0.0 --frame-id base_link --child-frame-id laser_frame`

### 11.4 RPLidar - Cấu hình chi tiết

#### 11.4.1 Package & Driver
- **Repo ROS2:** `github.com/Slamtec/sllidar_ros2` (dành riêng cho ROS2)
- **Repo ROS1:** `github.com/Slamtec/rplidar_ros` (không dùng cho ROS2)
- **Giao thức:** USB Serial (UART)
- **Baud rate theo model:**

| Model | Baud rate | Launch file |
|:---|:---|:---|
| RPLIDAR A1, A2M8 | `115200` | `sllidar_a1_launch.py` |
| RPLIDAR A2M7, A2M12, A3, S1 | `256000` | `sllidar_a2m7_launch.py` |
| RPLIDAR S2, S3, S2E | `1000000` | `sllidar_s2_launch.py` |
| RPLIDAR C1 | `460800` | `sllidar_c1_launch.py` |
| RPLIDAR T1 | UDP network | Cấu hình IP (không phải serial) |

#### 11.4.2 Build & chạy
```bash
# Clone package
mkdir -p ~/rplidar_ws/src
cd ~/rplidar_ws/src
git clone https://github.com/Slamtec/sllidar_ros2.git
cd ~/rplidar_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# Chạy (ví dụ RPLIDAR A1)
ros2 launch sllidar_ros2 sllidar_a1_launch.py \
  serial_port:=/dev/ttyUSB0 \
  serial_baudrate:=115200 \
  frame_id:=laser
```

#### 11.4.3 Verify
```bash
ros2 topic list                  # Phải thấy /scan
ros2 topic echo /scan --once     # Xem dữ liệu LaserScan
ros2 topic hz /scan              # Kiểm tra tần số
```

### 11.5 Laser Filters (lọc dữ liệu LIDAR)

- **Package:** `laser_filters` (từ repo cũ `laser_filters/filters`)
- **Mục đích:** Lọc bỏ các điểm không mong muốn (gần xe quá gần, tự thân robot)
- **Cần sửa:** `frame_id` sang `laser_data_frame` + remap `/scan`
- **Cấu hình filter mẫu:**

```yaml
# laser_filters.yaml
scan_filter_chain:
  - name: range_filter_limiter
    type: "laser_filters/RangeFilterLimits"
    params:
      lower_threshold: 0.15
      upper_threshold: 12.0
      filtering_frame: "laser_frame"
  - name: scan_sharp_edges
    type: "laser_filters/ScanShimmering"
    params:
      window_size: 5
      tolerance: 0.01
```

### 11.6 Tích hợp LIDAR với EKF (robot_localization)

Khi đã có `/scan` từ LIDAR, cần tích hợp vào EKF để nâng chất lượng định vị:

```yaml
# Bổ sung vào config/ekf.yaml hiện tại:
ekf_filter_node:
  ros__parameters:
    # ... các config hiện có (odom0, imu0) ...
    
    # 3. Nguồn dữ liệu 3: LIDAR scan matching (nếu dùng scan_matching)
    # laser_scan0: /scan
    # laser_scan0_config: [false, false, false, false, false, true, false, false, false, false, false, true, false, false, false]
    # laser_scan0_queue_size: 10
```

> **Lưu ý:** LIDAR 2D chỉ cung cấp `LaserScan` (không phải odometry). Để dùng làm nguồn EKF cần có `rf2o_laser_odometry` hoặc `slam_toolbox` để chuyển scan → odometry. Hoặc EKF hiện tại đã đủ với `/odom` (UDP) + `/bno055/imu`.

### 11.7 Sơ đồ tổng thể hệ thống LIDAR khi hoàn thiện

```
[Jetson TX2 - 192.168.1.50]
     │
     ├── [Switch Ethernet 5P] ── [STM32 192.168.1.100:8888] ── CAN ── [ZLAC] ── [2 Motor]
     │                           (UDP 50Hz, 12/22 bytes)
     │                           └── [OLE LiDAR 192.168.1.x] ── Ethernet ── /scan, /laser_data_frame
     │                           └── [RPLidar USB] ── USB ── /scan
     │
     ├── [BNO055 IMU] ── I2C ── /bno055/imu
     │
     └── [EKF] ── Nguồn: /odom (UDP) + /bno055/imu (+ /scan nếu dùng laser_odom)
              └── /odometry/filtered → Nav2 / SLAM
```

### 11.8 Thứ tự thực hiện khi code LIDAR

1. **Bước 1:** Mua/setup Ethernet switch + cấu hình IP tĩnh cho OLE
2. **Bước 2:** Build `sllidar_ros2` cho RPLidar, test `/scan` trên USB
3. **Bước 3:** Build/setup `oleros2` cho OLE, test `/scan` qua Ethernet
4. **Bước 4:** Tạo `ole2dv2.yaml` cấu hình, thử nghiệm với `ros2 topic echo /scan`
5. **Bước 5:** Tạo launch file tổng hợp cho LIDAR
6. **Bước 6:** Thêm TF static `base_link → laser_frame`
7. **Bước 7:** Tích hợp `laser_filters` nếu cần
8. **Bước 8:** Remap topics trong Nav2/SLAM launch file (`/scan`, `/map`)
9. **Bước 9:** Calib odom thực tế (`odom_calibration`)

### 11.9 Các file LIDAR trong repo cũ cần lấy sang

| File/Package | Mục đích | Trạng thái |
|:---|:---|:---|
| `oleros2/` (toàn package) | Driver OLE LiDAR | Cể clone từ GitHub + build |
| `rplidar_ros` / `sllidar_ros2` | Driver RPLidar | Cể clone từ GitHub + build |
| `laser_filters/` | Lọc dữ liệu scan | Copy + sửa frame_id |
| `ole2dv2.yaml` | Config OLE LiDAR | Cần tìm/đọc trong repo cũ |
| `nhatbot_description` | URDF + meshes (gắn LIDAR) | Đo lại TF lắp LIDAR trên xe mới |
| `laser_data_frame` TF | Frame ID cho LIDAR | Cần cấu hình |
| `odom_calibration/` | Hiệu chỉnh wheel_multiplier | Chạy lại trên xe thực |

### 11.10 Ghi chú tìm hiểu từ Web (2026-09-06)

- **OLE Oleros2:** Sử dụng libpcap để bắt gói tin UDP từ Ethernet. Cấu hình IP tĩnh. Phát dữ liệu dạng `LaserScan` và có thể `PointCloud2` cho 3D.
- **RPLidar ROS2:** Dùng package chính thức `sllidar_ros2`. Lưu ý phân biệt baud rate theo model. Đừng nhầm `rplidar_ros` (ROS1/catkin) với `sllidar_ros2` (ROS2/colcon).
- **Cả 2 LiDAR đều dùng frame_id riêng** (`laser_frame` hoặc `laser_link`), cần static TF từ `base_link`.
- **OLE LiDAR có thể có IMU tích hợp** — kiểm tra datasheet để confirm nếu cần dùng cho fuse EKF thêm.
- **Switch Ethernet có nguồn 5V** là bắt buộc vì OLE LiDAR cần cấp nguồn qua Ethernet (PoE) hoặc nguồn riêng.

---

## 📌 9. NHẬT KÝ BÀN GIAO LIVE (AGENT GHI NỐI TIẾP VÀO ĐÂY)
