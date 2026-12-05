# Danh mục linh kiện mạch Bướm v5.0 PRO (BOM thực tế)

Số liệu dưới đây được đồng bộ trực tiếp từ [`BOM_JLCPCB_v5.csv`](../manufacturing/BOM_JLCPCB_v5.csv) (`44` linh kiện dán SMT / `28` mã BOM) và [`CPL_JLCPCB_v5.csv`](../manufacturing/CPL_JLCPCB_v5.csv).

## 1. Bảng BOM đặt hàng SMT tại JLCPCB / LCSC

| STT | Trị số / Tên (Comment) | Ký hiệu (Designator) | SL | Kiểu chân (Footprint) | Mã LCSC | Mặt lắp |
|---|---|---|---|---|---|---|
| 1 | `ESP32-C3FH4` | `U1` | 1 | `QFN-32-1EP 5x5mm P0.5mm` | `C2858491` | Top |
| 2 | `40MHz 10ppm` | `Y1` | 1 | `Crystal_SMD_3225-4Pin` | `C5380316` | Top |
| 3 | `2450AT18A100E` | `ANT1` | 1 | `Johanson_2450AT18x100` | `C101431` | Top |
| 4 | `GT-USB-7051A` | `USB1` | 1 | `USB_C_Receptacle_G-Switch_GT-USB-7051x` | `C2843970` | Top |
| 5 | `TPS54302DDCR` | `U2` | 1 | `SOT-23-6` | `C311983` | Top |
| 6 | `4.7uH 5A` (`CKST0503-4.7uH/M`) | `L1` | 1 | `L_Sunlord_MWSA0503S` | `C3002619` | Top |
| 7 | `SPX3819M5-L-3-3` | `U3` | 1 | `SOT-23-5` | `C18536` | Bottom |
| 8 | `B5819WS` | `D1, D2` | 2 | `D_SOD-323` | `C64886` | Bottom |
| 9 | `24nH` | `L_XTAL` | 1 | `L_0402_1005Metric` | `C76808` | Top |
| 10 | `2.4nH` | `L_RF` | 1 | `L_0402_1005Metric` | `C26443` | Top |
| 11 | `18pF C0G` | `C_XTAL1, C_XTAL2` | 2 | `C_0402_1005Metric` | `C1549` | Top |
| 12 | `10uF 25V` | `C_BUCK_IN1` | 1 | `C_0805_2012Metric` | `C15850` | Top |
| 13 | `22uF 16V` | `C_BUCK_OUT1, C_BUCK_OUT2` | 2 | `C_0805_2012Metric` | `C129302` | Top |
| 14 | `100nF 16V` | `C_RF_VDD1, C_RTC, C_CPU, C_VDDA1, C_BOOT, C_BUCK_OUT3` | 6 | `C_0402_1005Metric` | `C1525` | Bottom |
| 15 | `10uF 16V` | `C_RF_VDD2, C_LDO_IN, C_LDO_OUT` | 3 | `C_0603_1608Metric` | `C96446` | Bottom |
| 16 | `1uF 16V` | `C_VDDA2, C_SPI, C1` | 3 | `C_0402_1005Metric` | `C52923` | Bottom |
| 17 | `100nF 25V` | `C_BUCK_IN2` | 1 | `C_0402_1005Metric` | `C83060` | Bottom |
| 18 | `10nF 16V` | `C_BP` | 1 | `C_0402_1005Metric` | `C15195` | Bottom |
| 19 | `22pF C0G` | `C_FF` | 1 | `C_0402_1005Metric` | `C1552` | Bottom |
| 20 | `10k 1%` | `R6, R3, R4` | 3 | `R_0402_1005Metric` | `C25744` | Bottom |
| 21 | `330R 1%` | `R5` | 1 | `R_0402_1005Metric` | `C25104` | Bottom |
| 22 | `5.1k 1%` | `R1, R2` | 2 | `R_0402_1005Metric` | `C25905` | Bottom |
| 23 | `100k 1%` | `R_FB1, R_LED_PD` | 2 | `R_0402_1005Metric` | `C25741` | Bottom |
| 24 | `11k 1%` | `R_FB2` | 1 | `R_0402_1005Metric` | `C25950` | Bottom |
| 25 | `187k 1%` | `R_BUCK_EN` | 1 | `R_0402_1005Metric` | `C2120016` | Bottom |
| 26 | `38.3k 1%` | `R_EN_PD` | 1 | `R_0402_1005Metric` | `C26976` | Bottom |
| 27 | `SM4007PL 1A` | `D3` | 1 | `D_SOD-123` | `C64898` | Bottom |
| 28 | `AO3400A` | `Q1` | 1 | `SOT-23` | `C20917` | Bottom |

## 2. Linh kiện không gắn máy (DNP, jump đực xuyên lỗ và pad hàn dây)

| Ký hiệu | Loại | Mặt PCB | Ghi chú |
|---|---|---|---|
| `C_RF1`, `C_RF2` | `1.2pF C0G` (`0402`, DNP, tham chiếu `C1574`) | Top | Để trống mặc định; chỉ hàn khi đo VNA tinh chỉnh Pi-network |
| `J_SRV_L`, `J_SRV_R` | Jump đực xuyên lỗ `1x3` pitch `2.54 mm` đứng (`PinHeader_1x03_P2.54mm_Vertical`) | Top (xuyên lỗ đối xứng 2 bên) | Hàn thủ công 2 hàng rào đực `2.54 mm` đối xứng trái/phải để cắm trực tiếp 2 giắc servo |
| `J_BAT`, `J_LED`, `J_RX` | Pad đồng hàn dây SMD (`WirePad_1x2_P2.54mm` / `1x3_P1.50mm` / `1x3_P2.00mm`) | Top | Không mua linh kiện, hàn trực tiếp dây silicone lên bo (`J_LED` 3 pad `+ / D / -` cho dây LED cánh 2 dây hoặc 3 dây WS2812B; `J_RX` giữ thứ tự `T - G - V`) |
| `JP_BOOT`, `JP_RST` | Pad jumper mở (`P1.3 mm`) | Bottom | In sẵn chữ `BOOT` / `RST` trên `B.SilkS`; dùng nhíp hoặc thiếc chập tạm khi cần đưa MCU vào Download Mode / Reset |
