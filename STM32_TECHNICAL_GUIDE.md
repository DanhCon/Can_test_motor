# 📘 TÀI LIỆU KỸ THUẬT PHẦN CỨNG & FIRMWARE STM32 (STM32 TECHNICAL GUIDE)
> **Dự án:** Robot AMR vi sai 2 bánh — Gateway STM32F103 + W5500 + ZLAC8015D CANopen  
> **Repository:** [DanhCon/Can_test_motor](https://github.com/DanhCon/Can_test_motor.git)  
> **Phiên bản tài liệu:** 1.0 (Cập nhật ngày 30/11/2026)  
> **Mục tiêu:** Cung cấp tài liệu tra cứu toàn diện về phần cứng, sơ đồ chân I/O, cấu hình xung nhịp, kiến trúc firmware, giao thức truyền thông và hệ thống bảo vệ an toàn của vi điều khiển STM32F103C8T6 trong dự án.

---

## 🧭 1. TỔNG QUAN PHẦN CỨNG & VAI TRÒ CỦA STM32

Trong hệ thống Robot tự hành (AGV / AMR), STM32F103C8T6 đóng vai trò là **Cầu nối phần cứng thời gian thực (Real-Time Hardware Gateway)**:
- **Phía trên (Uplink):** Giao tiếp với Máy tính điều khiển cấp cao (IPC / Jetson / Ubuntu chạy ROS 2) qua cáp mạng Ethernet bằng chip **WIZnet W5500** sử dụng giao thức **UDP nhị phân (Binary Socket)** với chu kỳ **50 Hz (20ms)**.
- **Phía dưới (Downlink):** Giao tiếp với Driver công nghiệp **ZLAC8015D** điều khiển 2 động cơ Hub không chổi than qua bus **CAN 2.0B (chuẩn CANopen CiA 301 / CiA 402)** với tốc độ **500 kbps**.
- **Xử lý nội tại:**
  - Tính toán động học vi sai (Differential Drive Kinematics): chuyển đổi vận tốc dài $v$ (m/s) và vận tốc góc $\omega$ (rad/s) thành tốc độ quay RPM của từng bánh xe.
  - Bộ kiểm tra toàn vẹn gói tin (CRC-16 Modbus).
  - Hệ thống an toàn 3 tầng: Watchdog mạng Ethernet 250ms, Watchdog CAN 1.5s, và Giám sát kẹt tải / quá dòng động cơ.

```
+-----------------------------------------------------------------------+
|                         MÁY TÍNH ROS 2                                |
|           (IP: 192.168.1.50 - Port lắng nghe / gửi: 8888)             |
+-----------------------------------------------------------------------+
                                  ▲ │
                                  │ │ Ethernet UDP (50 Hz, RTT < 0.3 ms)
                                  │ ▼
+-----------------------------------------------------------------------+
|                       MODULE ETHERNET W5500                           |
|                    (IP Tĩnh: 192.168.1.100:8888)                      |
+-----------------------------------------------------------------------+
                                  ▲ │
                                  │ │ SPI1 (SCK: PA5, MISO: PA6, MOSI: PA7)
                                  │ │ Control: CS=PA4, RST=PA3
                                  │ ▼
+-----------------------------------------------------------------------+
|                        STM32F103C8T6 GATEWAY                          |
|  - System Clock: 72 MHz (HSE 8MHz x PLL 9)                            |
|  - Watchdog an toàn mạng 250ms (Tự phanh xe nếu mất gói UDP)         |
|  - CANopen State Machine (CiA 402)                                    |
|  - Bộ bảo vệ kẹt tải & quá dòng (Stall / Overcurrent 0xEEEE)          |
|  - Đóng gói Telemetry 22 bytes phản hồi 50Hz                          |
+-----------------------------------------------------------------------+
                                  ▲ │
                                  │ │ CAN1 (RX: PA11, TX: PA12) @ 500 kbps
                                  │ │ Trở đầu cuối 120 Ohm
                                  │ ▼
+-----------------------------------------------------------------------+
|                    TRANSCEIVER TJA1050 / VP230                        |
+-----------------------------------------------------------------------+
                                  ▲ │
                                  │ │ CAN_H / CAN_L (Cặp dây xoắn)
                                  │ ▼
+-----------------------------------------------------------------------+
|                   DRIVER ĐỘNG CƠ ZLAC8015D                            |
|        (Node ID: 0x01 | Profile Velocity Mode 3 | Accel/Decel)        |
+-----------------------------------------------------------------------+
                 │                                       │
                 ▼                                       ▼
       [ĐỘNG CƠ HUB TRÁI (A)]                 [ĐỘNG CƠ HUB PHẢI (B)]
```

---

## 📌 2. BẢNG SƠ ĐỒ CHÂN I/O CHI TIẾT (PINOUT ASSIGNMENT)

Vi điều khiển sử dụng là **STM32F103C8T6** (Package LQFP48, Flash 64KB, RAM 20KB). Bảng dưới đây mô tả đầy đủ các chân chức năng đã cấu hình:

| Tên Chân STM32 | Tên Tín Hiệu | Hướng / Chế độ | Thiết bị kết nối | Chức năng chi tiết |
| :--- | :--- | :--- | :--- | :--- |
| **PA3** | `W5500_RST` | GPIO Output PP (Low Speed) | Chân **RSTn** của W5500 | Reset phần cứng W5500 (Kéo LOW 10ms rồi kéo HIGH khi khởi động) |
| **PA4** | `W5500_CS` | GPIO Output PP (Low Speed) | Chân **SCSn** của W5500 | Chip Select SPI (Active LOW: kéo LOW khi truyền/nhận SPI, kéo HIGH khi nghỉ) |
| **PA5** | `SPI1_SCK` | AF Push-Pull (High Speed) | Chân **SCLK** của W5500 | Xung nhịp SPI1 Clock ($4.5\text{ Mbps}$, Mode 0: CPOL=0, CPHA=0) |
| **PA6** | `SPI1_MISO` | Input Floating / No Pull | Chân **MISO** của W5500 | Nhận dữ liệu từ W5500 về STM32 (Master In Slave Out) |
| **PA7** | `SPI1_MOSI` | AF Push-Pull (High Speed) | Chân **MOSI** của W5500 | Truyền dữ liệu từ STM32 sang W5500 (Master Out Slave In) |
| **PA11** | `CAN_RX` | Input Floating / No Pull | Chân **CRX / RXD** Transceiver | Chân nhận tín hiệu CAN1 (USB_LP_CAN1_RX0_IRQn) |
| **PA12** | `CAN_TX` | AF Push-Pull (High Speed) | Chân **CTX / TXD** Transceiver | Chân phát tín hiệu CAN1 với tốc độ 500 kbps |
| **PA13** | `SWDIO` | AF Debug | Mạch nạp **ST-Link (SWDIO)** | Chân nạp & nạp gỡ lỗi (Serial Wire Debug Data) |
| **PA14** | `SWCLK` | AF Debug | Mạch nạp **ST-Link (SWCLK)** | Chân nạp & xung nhịp gỡ lỗi (Serial Wire Clock) |
| **PB6** | `I2C1_SCL` | AF Open-Drain (High Speed) | Cảm biến I2C / Mở rộng | Chân xung nhịp I2C1 (Standard Mode: 100 kHz) |
| **PB7** | `I2C1_SDA` | AF Open-Drain (High Speed) | Cảm biến I2C / Mở rộng | Chân dữ liệu I2C1 (Standard Mode: 100 kHz) |
| **PA1** | `GPIO_Input` | Input Pull-Up | Nút bấm / Dự phòng | Chân mở rộng tín hiệu ngoại vi |
| **PD0** | `OSC_IN` | RCC HSE In | Thạch anh ngoài 8 MHz | Chân đầu vào bộ dao động thạch anh chính |
| **PD1** | `OSC_OUT` | RCC HSE Out | Thạch anh ngoài 8 MHz | Chân đầu ra bộ dao động thạch anh chính |
| **VBAT / VDD** | `3.3V` | Nguồn cấp | Nguồn 3.3V ổn định | Cấp nguồn cho vi điều khiển (tối thiểu 100mA) |
| **VSS** | `GND` | Nối đất | Mass chung hệ thống | Bắt buộc chung GND giữa STM32, W5500, Transceiver CAN và Driver |

> ⚠️ **LƯU Ý QUAN TRỌNG KHI ĐẤU DÂY:**
> 1. **Chân PB3, PB4 (JTAG):** Tuyệt đối không dùng làm GPIO điều khiển CS/RST của W5500 vì trên STM32F103 các chân này mặc định là chân debug JTAG (JTDO, JNTRST). Việc dùng PB3/PB4 có thể làm treo chip hoặc mất quyền nạp ST-Link nếu chưa remap phần mềm. Ở dự án này, **PA3** và **PA4** được chọn làm CS/RST chuẩn xác.
> 2. **Trở đầu cuối Bus CAN:** Bắt buộc phải có trở đầu cuối **$120\,\Omega$** giữa dây CAN_H và CAN_L ở hai đầu đường truyền để triệt tiêu sóng phản xạ, tránh rớt gói tin CAN ở tốc độ cao 500 kbps.
> 3. **Nguồn cấp Transceiver CAN:** Module TJA1050 yêu cầu nguồn nuôi **5V** (nếu cấp 3.3V transceiver sẽ không phát đủ biên độ vi sai trên bus CAN). Module VP230 có thể chạy nguồn 3.3V.

---

## ⚡ 3. CẤU HÌNH XUNG NHỊP HỆ THỐNG & NGOẠI VI (CLOCK & PERIPHERALS)

Cấu hình chi tiết được khởi tạo trong hàm `SystemClock_Config()` ([`Core/Src/main.c`](file:///C:/Users/hocho/OneDrive/Documents/Can_test_motor/Core/Src/main.c#L407-L440)):

### A. Cây xung nhịp (Clock Tree)
- **Nguồn dao động chính (HSE):** Thạch anh ngoài $8.0\text{ MHz}$ qua bộ nhân tần PLL $\times 9$.
- **Xung nhịp CPU (SYSCLK / HCLK):** $72.0\text{ MHz}$ (tốc độ tối đa của STM32F103).
- **Bus ngoại vi APB1 (Low-Speed Peripherals):**
  - Bộ chia Prescaler: $/2 \rightarrow \text{PCLK1} = 36.0\text{ MHz}$.
  - Cung cấp xung nhịp cho: **CAN1** ($36\text{ MHz}$), **I2C1** ($36\text{ MHz}$).
- **Bus ngoại vi APB2 (High-Speed Peripherals):**
  - Bộ chia Prescaler: $/1 \rightarrow \text{PCLK2} = 72.0\text{ MHz}$.
  - Cung cấp xung nhịp cho: **SPI1** ($72\text{ MHz}$), các cổng **GPIO**.

### B. Cấu hình ngoại vi CAN1 (500 kbps)
Chi tiết trong hàm `MX_CAN_Init()` ([`Core/Src/can.c`](file:///C:/Users/hocho/OneDrive/Documents/Can_test_motor/Core/Src/can.c#L30-L60)):
$$\text{Baudrate} = \frac{\text{PCLK1}}{\text{Prescaler} \times (1 + \text{TimeSeg1} + \text{TimeSeg2})} = \frac{36\,000\,000}{4 \times (1 + 15 + 2)} = \frac{36\,000\,000}{72} = 500\,000\text{ bps (500 kbps)}$$
- **Prescaler:** $4$
- **TimeSeg1 (BS1):** $15\text{ TQ}$
- **TimeSeg2 (BS2):** $2\text{ TQ}$
- **SyncJumpWidth (SJW):** $1\text{ TQ}$
- **Ngắt nhận dữ liệu:** Kích hoạt ngắt `USB_LP_CAN1_RX0_IRQn` mức ưu tiên cao nhất `(0, 0)`. Dữ liệu được đọc tức thời trong hàm callback `HAL_CAN_RxFifo0MsgPendingCallback()`.

### C. Cấu hình ngoại vi SPI1 cho W5500 (4.5 Mbps)
Chi tiết trong hàm `MX_SPI1_Init()` ([`Core/Src/spi.c`](file:///C:/Users/hocho/OneDrive/Documents/Can_test_motor/Core/Src/spi.c#L32-L62)):
$$\text{SPI Clock} = \frac{\text{PCLK2}}{\text{BaudRatePrescaler}} = \frac{72\,000\,000}{16} = 4.5\text{ Mbps}$$
- **Chế độ:** SPI Master, Full-Duplex, 8-bit Data Size, MSB First.
- **Clock Polarity & Phase:** CPOL = LOW, CPHA = 1 Edge (Mode 0: W5500 hoạt động chuẩn xác nhất ở chế độ này).
- **Hỗ trợ DMA:** Cấu hình sẵn DMA1 Channel 2 (SPI1_RX) và DMA1 Channel 3 (SPI1_TX) để tối ưu truyền burst.

---

## 💻 4. KIẾN TRÚC FIRMWARE VÀ VÒNG LẶP CHÍNH (`Core/Src/main.c`)

Firmware được thiết kế theo mô hình **Non-blocking Super-Loop** kết hợp ngắt CAN (Interrupt-driven CAN reception) với tần số lấy mẫu cố định **50 Hz**.

### Quy trình khởi tạo (Initialization Sequence)
1. `HAL_Init()` và `SystemClock_Config()` (72 MHz).
2. Khởi tạo ngoại vi: GPIO, DMA, CAN1, I2C1, SPI1.
3. **Reset phần cứng W5500:** Kéo chân PA3 xuống LOW 10ms, sau đó đưa lên HIGH và chờ 50ms để chip W5500 ổn định.
4. **Đăng ký hàm Callback WIZnet:**
   - `reg_wizchip_cs_cbfunc(W5500_Select, W5500_Deselect);`
   - `reg_wizchip_spi_cbfunc(W5500_ReadByte, W5500_WriteByte);`
   - `reg_wizchip_spiburst_cbfunc(W5500_ReadBurst, W5500_WriteBurst);`
5. **Cài đặt thông số mạng tĩnh (Static Network Config):**
   - Địa chỉ IP: `192.168.1.100`
   - Subnet Mask: `255.255.255.0`
   - Gateway: `192.168.1.1`
   - Địa chỉ MAC: `00:08:DC:55:66:77`
6. **Mở Socket UDP:** Sử dụng Socket 0, chế độ `Sn_MR_UDP`, cổng lắng nghe `8888`.
7. **Khởi tạo CANopen:** Gọi `ZLAC_CAN_Init()` để bật Filter nhận tất cả các gói tin từ Node ID 1 (0x181, 0x281, 0x381, 0x481, 0x581, 0x701) và bắt đầu lắng nghe bus CAN.

### 5 Nhiệm vụ trong vòng lặp chính (`while(1)`)

```c
while (1)
{
    /* NHIỆM VỤ 1: State Machine quản lý Driver ZLAC (Heartbeat, Config, Enable, Fault) */
    ZLAC_StateMachine();

    /* NHIỆM VỤ 2: Định kỳ 1 Hz đọc điện áp Pin / DC Bus qua SDO (Object 0x2035) */
    if (HAL_GetTick() - last_vbus_poll_time >= 1000) { ... }

    /* NHIỆM VỤ 2.1: Giám sát & Tự phục hồi Socket UDP W5500 (mỗi 500ms) */
    if (HAL_GetTick() - last_sock_check_time >= 500) {
        if (getSn_SR(0) != SOCK_UDP) {
            close(0);
            socket(0, Sn_MR_UDP, 8888, 0);
        }
    }

    /* NHIỆM VỤ 3: Tiếp nhận & Kiểm tra toàn vẹn gói UDP điều khiển từ máy tính */
    uint16_t rx_len = getSn_RX_RSR(0);
    if (rx_len >= sizeof(UDP_ControlPacket_t)) {
        recvfrom(0, (uint8_t*)&cmd_pkt, sizeof(UDP_ControlPacket_t), remote_ip, &remote_port);
        if (cmd_pkt.header[0] == 0xAA && cmd_pkt.header[1] == 0x55) {
            if (Calculate_CRC16((uint8_t*)&cmd_pkt, 10) == cmd_pkt.checksum) {
                last_udp_rx_time = HAL_GetTick(); // Reset Watchdog an toàn
                if (ZLAC_IsReady()) {
                    ZLAC_SetSpeed_mps(cmd_pkt.v, cmd_pkt.omega);
                }
            }
        }
    }

    /* NHIỆM VỤ 4: Watchdog an toàn mạng (Mất gói UDP > 250ms -> Phanh dừng xe lập tức) */
    if (HAL_GetTick() - last_udp_rx_time > 250) {
        ZLAC_Stop();
    }

    /* NHIỆM VỤ 5: Định kỳ 50 Hz (20ms) gửi SYNC 0x080 & đóng gói 22 bytes Telemetry gửi lên PC */
    if (HAL_GetTick() - last_feedback_time >= 20) {
        last_feedback_time += 20;
        // 5.1 Gửi lệnh CAN SYNC (CAN ID 0x080, DLC=0)
        // 5.2 Đóng gói UDP_FeedbackPacket_t (22 bytes) và sendto() lên IP máy tính
    }

    HAL_Delay(1); // Nhường chu kỳ CPU
}
```

---

## 🚗 5. TẦNG GIAO DIỆN CANOPEN VÀ ĐIỀU KHIỂN ĐỘNG CƠ (`Core/Src/zlac_can.c`)

### A. State Machine quản lý Driver ZLAC8015D
Driver ZLAC được quản lý qua một máy trạng thái 5 bước hoàn toàn tự động trong `ZLAC_StateMachine()`:

```
[Khởi động nguồn]
       │
       ▼
[0. ZLAC_WAIT_HB] ◄────────────────────────────────────────┐
       │ (Nhận Heartbeat 0x701)                            │
       ▼                                                   │
[1. ZLAC_CONFIG]                                           │
  - NMT Pre-Operational (0x80)                             │ (Mất kết nối CAN > 1.5s)
  - Cấu hình TPDO0 (0x606C - Vận tốc thực tế)              │
  - Cấu hình TPDO1 (0x6077 sub 01 & 02 - Dòng điện thực tế)│
  - Cấu hình TPDO2 (0x6064 - Xung Encoder)                 │
  - Cài đặt Profile Accel 700ms (0x6083)                   │
  - Cài đặt Profile Decel 900ms (0x6084)                   │
  - Cài đặt Mode 3: Profile Velocity (0x6060 = 3)          │
  - NMT Start Node (0x01)                                  │
       │                                                   │
       ▼                                                   │
[2. ZLAC_ENABLING]                                         │
  - Trình tự bật Servo (Controlword 0x6040):               │
    0x06 (Shutdown) -> 0x07 (Switch On) -> 0x0F (Enable)   │
       │                                                   │
       ▼                                                   │
[3. ZLAC_READY] ─────────── (Kẹt tải / Quá dòng 0xEEEE) ──►│
  - Sẵn sàng nhận lệnh điều khiển vận tốc                  │
  - Giám sát an toàn liên tục                              ▼
                                                    [4. ZLAC_FAULT]
                                                      - Phanh dừng xe
                                                      - Chờ 2s tản nhiệt
                                                      - Xả lỗi (Controlword 0x80)
                                                      - Tự động quay lại ENABLING
```

### B. Cấu hình PDO Mapping chi tiết

1. **TPDO0 (CAN ID: `0x181` — 8 Bytes):** Driver tự động gửi **Vận tốc thực tế 2 motor**:
   - `0x1A00 sub 01`: `0x606C sub 01` (Motor A, 32-bit).
   - `0x1A00 sub 02`: `0x606C sub 02` (Motor B, 32-bit).
   - Transmission Type: `0xFF` (Timer), Event Time: $20\text{ ms}$ (`0x28`).
2. **TPDO1 (CAN ID: `0x281` — 4 Bytes):** Driver tự động gửi **Dòng điện thực tế 2 motor**:
   - `0x1A01 sub 01`: `0x6077 sub 01` (Dòng Motor A, 16-bit, đơn vị 0.1A).
   - `0x1A01 sub 02`: `0x6077 sub 02` (Dòng Motor B, 16-bit, đơn vị 0.1A).
   - Transmission Type: `0xFF` (Timer), Event Time: $20\text{ ms}$ (`0x28`).
   - *(Lưu ý: Đây là điểm cốt lõi đã sửa thành công để khắc phục lỗi dòng điện đọc về bị 0.0A)*.
3. **TPDO2 (CAN ID: `0x381` — 8 Bytes):** Driver tự động gửi **Vị trí xung Encoder 2 motor**:
   - `0x1A02 sub 01`: `0x6064 sub 01` (Encoder Motor A, 32-bit).
   - `0x1A02 sub 02`: `0x6064 sub 02` (Encoder Motor B, 32-bit).
   - Transmission Type: `0xFF` (Timer), Event Time: $20\text{ ms}$ (`0x28`).
4. **TPDO3 (CAN ID: `0x481` — 2 Bytes):** Driver tự động gửi **Mã lỗi phần cứng**.

### C. Động học vi sai và Lệnh điều khiển vận tốc

Hàm `ZLAC_SetSpeed_mps(float v, float omega)` thực hiện chuyển đổi:
$$v_L = v - \frac{\omega \cdot L}{2}, \quad v_R = v + \frac{\omega \cdot L}{2}$$
Trong đó khoảng cách giữa 2 bánh $L = 0.450\text{ m}$. Nếu bánh xe vượt quá vận tốc tối đa $v_{\text{max}} = 1.5\text{ m/s}$, cả hai bánh sẽ được co giãn tỉ lệ (scale) để giữ đúng bán kính quay.

Đổi từ vận tốc dài (m/s) sang tốc độ vòng quay (RPM):
$$\text{RPM}_L = \frac{v_L}{R} \times \frac{60}{2\pi}, \quad \text{RPM}_R = \frac{v_R}{R} \times \frac{60}{2\pi}$$
Với bán kính bánh xe $R = 0.0535\text{ m}$.

Hàm `ZLAC_SetSpeed_raw(vel_a, vel_b)` gửi lệnh xuống Driver:
```c
void ZLAC_SetSpeed_raw(int16_t vel_a, int16_t vel_b)
{
    g_vel_a = vel_a;
    g_vel_b = vel_b;

#if ZLAC_MOTOR_B_REVERSE
    vel_b = -vel_b;   /* Đảo dấu motor B do lắp đối xứng ngược chiều */
#endif

    /* Ghi SDO vào Target Velocity 0x60FF */
    SDO_Write(ZLAC_NODE_ID, 0x60FF, 0x01, (int32_t)vel_a, 4);
    HAL_Delay(2);     /* Nghỉ 2ms bắt buộc để Driver xử lý mailbox CAN */
    SDO_Write(ZLAC_NODE_ID, 0x60FF, 0x02, (int32_t)vel_b, 4);
}
```

---

## 🛡️ 6. HỆ THỐNG BẢO VỆ AN TOÀN 3 TẦNG (3-TIER SAFETY PROTECTION)

| Tầng bảo vệ | Điều kiện kích hoạt | Hành vi xử lý của STM32 | Mã lỗi báo lên ROS 2 |
| :--- | :--- | :--- | :--- |
| **Tầng 1: Mất kết nối mạng Ethernet** | Quá **250 ms** không nhận được gói UDP điều khiển từ máy tính ROS 2 (do đứt cáp LAN, lag mạng, hoặc tắt node điều khiển) | Tự động gọi `ZLAC_Stop()` để **phanh dừng xe khẩn cấp**, ngăn xe chạy mất kiểm soát. Khi có lại gói tin UDP, xe tự động vận hành bình thường. | `0x0000` (ở chế độ chờ lệnh) |
| **Tầng 2: Mất kết nối bus CAN** | Quá **1.5 giây** không nhận được bất kỳ frame CAN nào từ Driver ZLAC (đứt dây CAN_H/CAN_L, driver mất nguồn) | Dừng xe, reset trạng thái về `ZLAC_WAIT_HB`, chuyển sang chế độ chờ Heartbeat. | **`0xEE01`** (`ZLAC_ERR_CAN_TIMEOUT`) |
| **Tầng 3A: Quá dòng cực đại tức thời** | Dòng điện bất kỳ motor nào vượt quá ngưỡng cực đại: $\|I\| > 12.0\text{ A}$ (`ZLAC_OVERCURRENT_THRESHOLD = 120`) | Ngắt xung driver khẩn cấp, chuyển sang `ZLAC_FAULT`. Khóa lệnh chạy trong 2 giây để bảo vệ tầng công suất H-Bridge. | **`0xEEEE`** (`ZLAC_ERR_STALL_OVERCURRENT`) |
| **Tầng 3B: Kẹt tải cơ khí (Stall Protection)** | Dòng điện cao $\|I\| > 6.0\text{ A}$ trong khi bánh xe đứng yên/quay rất chậm ($\|v\| < 3.0\text{ RPM}$) kéo dài liên tục quá **400 ms** | Ngắt xung khẩn cấp, chuyển sang `ZLAC_FAULT` để chống cháy cuộn dây stato động cơ. Tự xả lỗi sau 2 giây. | **`0xEEEE`** (`ZLAC_ERR_STALL_OVERCURRENT`) |

---

## 📦 7. ĐỊNH DẠNG GÓI TIN TRUYỀN THÔNG UDP QUA W5500

### A. Gói lệnh điều khiển (Máy tính $\rightarrow$ STM32): 12 Bytes nhị phân
```c
#pragma pack(push, 1)
typedef struct {
    uint8_t  header[2];   /**< Header cố định: 0xAA, 0x55 */
    float    v;           /**< Vận tốc dài tịnh tiến (m/s) - float32 (4 bytes) */
    float    omega;       /**< Vận tốc góc quay (rad/s) - float32 (4 bytes) */
    uint16_t checksum;    /**< Checksum CRC-16/Modbus của 10 bytes đầu */
} UDP_ControlPacket_t;
#pragma pack(pop)
```

### B. Gói Telemetry phản hồi (STM32 $\rightarrow$ Máy tính): 22 Bytes nhị phân (50 Hz)
```c
#pragma pack(push, 1)
typedef struct {
    uint8_t  header[2];   /**< Header cố định: 0x55, 0xAA */
    int16_t  vel_a;       /**< Vận tốc thực tế Motor A (đơn vị: 0.1 RPM) */
    int16_t  vel_b;       /**< Vận tốc thực tế Motor B (đơn vị: 0.1 RPM) */
    int32_t  pos_a;       /**< Vị trí xung Encoder Motor A (xung 32-bit) */
    int32_t  pos_b;       /**< Vị trí xung Encoder Motor B (xung 32-bit) */
    uint16_t error_code;  /**< Mã lỗi (0: OK, 0xEEEE: Kẹt tải, 0xEE01: Mất CAN) */
    int16_t  current_a;   /**< Dòng điện thực tế Motor A (đơn vị: 0.1A) */
    int16_t  current_b;   /**< Dòng điện thực tế Motor B (đơn vị: 0.1A) */
    uint16_t bus_voltage; /**< Điện áp nguồn Pin DC Bus (đơn vị: 0.1V hoặc 0.01V) */
} UDP_FeedbackPacket_t;
#pragma pack(pop)
```

---

## 🔧 8. HƯỚNG DẪN BIÊN DỊCH VÀ NẠP FIRMWARE TRÊN KEIL MDK ARM

1. **Mở dự án:**
   - Khởi động **Keil uVision 5**.
   - Mở file dự án: `MDK-ARM/Can_test_motor.uvprojx`.
2. **Cấu hình mạch nạp (Options for Target $\rightarrow$ Debug):**
   - Chọn **ST-Link Debugger**.
   - Mục **Settings $\rightarrow$ Port:** Chọn **SW (Serial Wire)**. Tần số xung nhịp SW: $4.0\text{ MHz}$.
   - Kiểm tra thấy mục *SW Device* nhận diện được Chip `ARM CoreSight JTAG-DP / SW-DP`.
   - Mục **Flash Download:** Đã tích chọn *Reset and Run*.
3. **Biên dịch dự án:**
   - Nhấn phím tắt **F7** (hoặc nút *Rebuild*).
   - Kiểm tra log biên dịch đảm bảo: `0 Error(s), 0 Warning(s)`.
4. **Nạp firmware xuống STM32:**
   - Cắm ST-Link vào máy tính và kết nối đúng 4 dây: **SWDIO (PA13), SWCLK (PA14), GND, 3.3V**.
   - Nhấn phím tắt **F8** (hoặc nút *Download*).
   - Quan sát đèn LED trên mạch nạp nhấp nháy và báo `Flash Load finished at ...`.
5. **Kiểm tra hoạt động sau khi nạp:**
   - Cắm cáp mạng Ethernet từ W5500 vào Switch/PC.
   - Mở terminal trên máy tính gõ `ping 192.168.1.100`. Nếu thấy phản hồi `< 1ms` là W5500 và STM32 đã chạy chuẩn xác!
