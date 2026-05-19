# ESP32 Modbus RTU Gateway + ThingsBoard

ESP32 trong project này chạy như một **Modbus RTU Master**, đọc dữ liệu từ 5 slave qua RS485/MAX485, gửi telemetry lên **ThingsBoard Cloud** bằng MQTT qua Ethernet LAN8720, đồng thời nhận **RPC từ ThingsBoard** để điều khiển ngược lại các thanh ghi/coil Modbus.

Mạng hiện tại dùng laptop Windows share Internet từ Wi-Fi sang cổng Ethernet. ESP32 dùng IP tĩnh `192.168.137.5`, gateway laptop là `192.168.137.1`.

## Hình Ảnh

Mạch thực tế:

![Mạch thực tế](image/thuc_te.jpg)

Dashboard ThingsBoard:

![ThingsBoard dashboard](image/things_boad.png)

App mô phỏng Modbus slave:

![Modbus slave simulator](image/app_simulator.png)

## Luồng Hoạt Động

```text
ThingsBoard Cloud
   ^ MQTT telemetry / RPC
   |
Laptop Wi-Fi Internet Sharing
   |
Ethernet 192.168.137.1
   |
LAN8720 + ESP32 192.168.137.5
   |
UART2 + MAX485
   |
Modbus RTU slaves 1..5
```

Các slave đang cấu hình:

| Slave | Thiết bị | Dữ liệu chính |
| --- | --- | --- |
| 1 | ES35/SHT35 | Nhiệt độ, độ ẩm, alarm high/low |
| 2 | PM2133 | Điện áp, dòng, công suất, tần số, năng lượng |
| 3 | VFD | Tần số, dòng, torque, RUN/STOP, fault |
| 4 | ADAM-6050 | DO/DI, watchdog |
| 5 | Moxa R1200 | AI 4-20 mA, DO/DI |

## Phần Cứng

### ESP32 + LAN8720

| Tín hiệu | GPIO / Giá trị |
| --- | --- |
| RMII REF_CLK input | GPIO0 |
| MDC | GPIO23 |
| MDIO | GPIO18 |
| PHY address | 1 |
| PHY reset | `-1`, không dùng |
| PHY type | LAN87XX/LAN8720 |

Lưu ý:

- LAN8720 cần clock 50 MHz đúng theo module đang dùng.
- GPIO0 liên quan boot mode, nên cần kiểm tra mạch clock/strap khi ESP32 khó nạp.
- GND LAN8720, ESP32 và MAX485 phải nối chung.

### ESP32 + MAX485

| MAX485 | ESP32 | Cấu hình |
| --- | --- | --- |
| DI | GPIO16 | `CONFIG_MB_UART_TXD=16` |
| RO | GPIO17 | `CONFIG_MB_UART_RXD=17` |
| DE + /RE | GPIO4 | `CONFIG_MB_UART_RTS=4` |
| VCC | 3.3V hoặc 5V theo module |  |
| GND | GND |  |
| A/B | RS485 bus A/B |  |

Thông số Modbus RTU:

```text
UART port: UART2
Baudrate: 115200
Mode: Modbus RTU
RS485: half duplex
```

## Chia Sẻ Wi-Fi Từ Laptop

Trên Windows:

1. Mở `Control Panel > Network Connections`.
2. Chuột phải adapter Wi-Fi đang có Internet, chọn `Properties`.
3. Tab `Sharing`, bật `Allow other network users to connect...`.
4. Chọn adapter Ethernet nối với LAN8720.
5. Windows thường đặt Ethernet là `192.168.137.1`.

Project đang dùng:

```text
ESP32 IP: 192.168.137.5
Gateway: 192.168.137.1
DNS main: 192.168.137.1
DNS backup: 8.8.8.8
```

Nếu không vào được ThingsBoard, kiểm tra nhanh trên laptop:

```powershell
Test-NetConnection mqtt.thingsboard.cloud -Port 1883
Resolve-DnsName mqtt.thingsboard.cloud
```

## Setup ThingsBoard

1. Tạo customer, ví dụ `Modbus RTU Gateway`.
2. Tạo device `ESP32_ModbusRTU_Master`.
3. Copy `Access token` của device.
4. Cấu hình firmware:

```text
CONFIG_TB_MQTT_HOST="mqtt.thingsboard.cloud"
CONFIG_TB_MQTT_PORT=1883
CONFIG_TB_ACCESS_TOKEN="YOUR_DEVICE_ACCESS_TOKEN"
```

Telemetry sẽ nằm trong `Device > Latest telemetry`. Tên key lấy trực tiếp từ bảng Modbus descriptor, ví dụ:

```text
S1_ES35_Temperature
S1_ES35_Humidity
S2_PM2133_VoltA
S3_VFD_RunStop
S4_ADAM_DO_Ch0
S5_Moxa_AI_Ch0
```

## RPC Điều Khiển

Firmware subscribe RPC topic của ThingsBoard và hỗ trợ các method sau:

| Method | Params | Chức năng |
| --- | --- | --- |
| `setValue` | `{"key":"S1_ES35_AlarmTempHi","value":35}` | Ghi một key Modbus bất kỳ có quyền write |
| `setVfdRun` | `true` hoặc `false` | RUN/STOP VFD |
| `setVfdFreq` | `50` | Set tần số VFD theo Hz |
| `setVfdDirection` | `true` hoặc `false` | Đổi chiều FWD/REV |
| `resetVfdFault` | `true` | Reset fault VFD |
| `setAdamDO` | `{"channel":0,"value":true}` | Điều khiển DO0..DO2 của ADAM |
| `setMoxaDO` | `{"channel":1,"value":false}` | Điều khiển DO0..DO1 của Moxa |

Khi dùng ThingsBoard dashboard, có thể tạo các Action Button gọi RPC tương ứng. File widget/dashboard export đang giữ trong repo:

```text
modbus_rtu_gateway_-_5_slaves_modbus_rtu_gateway_-_5_slaves.json
```

## Build Và Flash

Yêu cầu:

- ESP-IDF đã cài và mở trong ESP-IDF terminal.
- Board ESP32 đã kết nối USB.

Lệnh build:

```powershell
idf.py build
```

Flash và monitor:

```powershell
idf.py -p COMx flash monitor
```

Log kết nối thành công sẽ có dạng:

```text
NETWORK_ETH: Ethernet got IP: 192.168.137.5
TB_MQTT: Connecting to mqtt://mqtt.thingsboard.cloud:1883
TB_MQTT: Connected
MASTER: Start continuous polling - 50 CIDs across 5 slaves
```

## Modbus Slave Simulator

Nếu chưa có thiết bị thật, có thể chạy simulator:

```powershell
python mobus_slave_simulator/app_modbus.py
```

Kết nối:

```text
ESP32 MAX485 A/B <-> USB-RS485 A/B laptop
GND chung nếu cần
Baudrate 115200
Slave ID 1..5
```

App simulator tự cập nhật trạng thái coil/register. Nếu ThingsBoard bấm `ADAM_DO_Ch0 OFF` mà log ESP32 đã báo OFF, app cũng sẽ đổi trạng thái sau chu kỳ refresh.

## Cấu Trúc Code

```text
main/
  master.c              App chính, polling Modbus, publish telemetry, gọi control write
  mb_config.c/.h        Bảng 50 Modbus descriptors cho 5 slave
  master_control.h      API điều khiển Modbus dùng bởi RPC
  network_eth.c/.h      Khởi tạo Ethernet LAN8720, static IP, DNS
  thingsboard_mqtt.c/.h MQTT ThingsBoard, telemetry, RPC parser/response

mobus_slave_simulator/
  app_modbus.py         GUI mô phỏng 5 Modbus slave

image/
  thuc_te.jpg           Ảnh mạch thực tế
  things_boad.png       Ảnh dashboard ThingsBoard
  app_simulator.png     Ảnh app simulator
```

Phần nền tảng dựa trên ESP-IDF và các component:

- `espressif/esp-modbus`: Modbus master stack.
- `espressif/ethernet_init`: helper khởi tạo Ethernet.
- `mb_example_common`: phần common từ example ESP-IDF.

Phần app trong `main/`, MQTT ThingsBoard, bảng 5 slave, RPC control và simulator là phần được viết/chỉnh riêng cho project này.

## Lỗi Thường Gặp

| Lỗi | Nguyên nhân hay gặp | Cách kiểm tra |
| --- | --- | --- |
| `getaddrinfo() returns 202` | DNS/gateway chưa đúng | Kiểm tra Internet Sharing, DNS `192.168.137.1` hoặc `8.8.8.8` |
| `select() timeout` khi MQTT | Không tới được broker/port 1883 | `Test-NetConnection mqtt.thingsboard.cloud -Port 1883` |
| ThingsBoard không có telemetry | Token sai hoặc MQTT chưa connected | Xem log `TB_MQTT: Connected`, kiểm tra Access token |
| Simulator chưa đổi trạng thái | App chưa refresh hoặc chưa restart bản mới | Restart `app_modbus.py` |
| Modbus timeout | Sai A/B, baudrate, slave ID, RTS DE/RE | Đảo A/B, kiểm tra COM/baud/slave address |

