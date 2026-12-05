# Mạch Bướm ESP32-C3 v5.0 PRO (Bionic Pod RealFit)

Mạch điều khiển bay siêu gọn thiết kế khớp cơ khí cho khoang chứa trong file 3D [`01_Than_Lien_Khoi_Bionic_Pod_ESP32_C3_SuperMini_RealFit.step`](../thanV3/01_Than_Lien_Khoi_Bionic_Pod_ESP32_C3_SuperMini_RealFit.step). Toàn bộ dự án KiCad 10 và hồ sơ xuất xưởng đã vượt qua ERC, DRC và đối soát tự động ở trạng thái `READY`.

## Thông số phần cứng cốt lõi

- Kích thước bo mạch: `18.00 x 22.50 mm`, bo 4 góc `R = 1.00 mm`, dày `1.20 mm` (lọt lòng khoang `19.00 x 23.70 mm`).
- Cấu trúc lớp (Stackup 4 lớp JLC04121H-7628): `F.Cu` (Top tín hiệu + RF 50 Ohm), `In1.Cu` (Mặt phẳng mass `/GND`), `In2.Cu` (Mặt phẳng chia nguồn `/V_SERVO` + `/+3V3`), `B.Cu` (Mạch phụ thấp + `/GND`).
- Vi điều khiển và RF: Chip rời `ESP32-C3FH4` (QFN-32 `5 x 5 mm`, 4 MB Flash nội, LCSC `C2858491`), thạch anh `40 MHz ±10 ppm` SMD3225 (`C5380316`), ăng-ten gốm `2450AT18A100E` (`C101431`) kèm mạng phối hợp trở kháng Pi `0402` và đường truyền vi dải `0.27 mm`.
- Kiến trúc nguồn 2S: Mạch hạ áp xung `TPS54302DDCR` (`C311983`) + cuộn cảm `4.7 uH 5 A` `CKST0503-4.7uH/M` (`C3002619`) ổn áp `6.0 V 3 A` cho 2 servo (`/V_SERVO`, ngưỡng UVLO khoảng `7.1 V` bật / `6.4 V` ngắt), kết hợp cặp diode Schottky `B5819WS` (`C64886`) chọn nguồn tự động giữa `/V_SERVO` và `/USB_VBUS` (cổng USB-C đứng `G-Switch GT-USB-7051A`, `C2843970`, lắp mặt `F.Cu` cắm từ trên xuống) đi qua LDO `SPX3819M5-L-3-3` (`C18536`) cấp `3.3 V` sạch cho MCU và mạch thu.
- Lắp ráp SMT 2 mặt có kiểm soát: `20` phần tử bắt buộc mặt trên (`F.Cu`) và `33` linh kiện thấp mặt đáy (`B.Cu`) nằm gọn trong cửa sổ hở đáy `X trong [2.20, 15.80]`, `Y trong [2.20, 19.10]` (né hoàn toàn gờ đỡ viền `1.70 mm` và vùng cấm đồng ăng-ten `[5.50..12.50, 19.20..22.50]`). Trong đó `44` linh kiện dán máy SMT (`13 Top`, `31 Bottom`), `2` vị trí tinh chỉnh RF `DNP` (`C_RF1`, `C_RF2`), `2` jump đực đứng `2.54 mm` đối xứng 2 bên (`J_SRV_L`, `J_SRV_R`), `3` cụm pad hàn dây SMD (`J_BAT`, `J_LED`, `J_RX`) và `2` jumper (`JP_BOOT`, `JP_RST`, có in chữ `BOOT` / `RST` mặt đáy).
- Mạch điều khiển dây LED cánh đa năng (`J_LED` 3 pad `+ / D / -`): lấy nguồn từ đường Buck `3 A` qua diode `D3` (`SM4007PL 1A`, `C64898`) hạ áp an toàn từ `6.014 V` xuống khoảng `5.15 V`, đóng cắt âm bằng MOSFET `Q1` (`AO3400A`, `C20917`) điều khiển từ `GPIO4` kèm trở kéo xuống `R_LED_PD 100k` chống nháy khi khởi động, và chân dữ liệu `D` từ `GPIO8` qua `R5 330R`. Hỗ trợ cả dây LED 2 dây `5V/6V` lẫn dây RGB địa chỉ 3 dây `WS2812B / SK6812`.

## Bảng ánh xạ cổng cắm, pad hàn dây và firmware

| Cổng / Pad | Chân 1 | Chân 2 | Chân 3 | GPIO ESP32-C3FH4 | Ghi chú kết nối |
|---|---|---|---|---|---|
| `J_BAT` (pad SMD `2.54 mm`, trái) | `2S+` (`/V_2S`) | `GND` | Chưa dùng | Nguồn Pin 2S | Đầu vào Pin LiPo 2S (`7.4 V` danh định, tối đa `8.4 V`) |
| `J_RX` (pad SMD `2.00 mm`, phải trên) | `T` (`/RX_SIG`) | `G` (`/GND`) | `V` (`/+3V3`) | `GPIO3` (QFN Pin 8) | Receiver ELRS / SBUS, cấp nguồn `3.3 V`, hàn dây theo thứ tự `T - G - V` |
| `J_LED` (pad SMD `1.50 mm`, trái giữa) | `+` (`/V_LED`, ~`5.15 V` qua `D3`) | `D` (`/LED_OUT`, `GPIO8` qua `R5 330R`) | `-` (`/LED_NEG`, GND qua `Q1`) | `GPIO4` (Pin 9) + `GPIO8` (Pin 14) | Dây LED cánh đa năng từ Buck `3 A`: dây LED 2 dây hàn `+` và `-` rồi bật/PWM qua `GPIO4` (bỏ trống `D`); dây 3 dây `WS2812B/SK6812` hàn `+`, `D`, `-`, kéo `GPIO4 HIGH` trong `setup()` để đóng mass `Q1` và xuất dữ liệu trên `GPIO8` |
| `J_SRV_L` (jump đực `2.54 mm`, trái dưới) | `S` (`/PWM_SRV_L`) | `V` (`/V_SERVO`) | `G` (`/GND`) | `GPIO5` (QFN Pin 10) | Servo Trái cấp nguồn `6.0 V` từ Buck, cắm trực tiếp giắc 3 chân |
| `J_SRV_R` (jump đực `2.54 mm`, phải dưới) | `S` (`/PWM_SRV_R`) | `V` (`/V_SERVO`) | `G` (`/GND`) | `GPIO6` (QFN Pin 12) | Servo Phải cấp nguồn `6.0 V` từ Buck, đặt đối xứng với `J_SRV_L` |
| `JP_BOOT` / `JP_RST` | Nối tắt | `GND` | Chưa dùng | `GPIO9` / `EN` | Jumper pad mặt `B.Cu` (có in chữ `BOOT` / `RST`) kích Download Mode / Reset |

## Danh sách tệp chính trong dự án

| Tệp / Thư mục | Mô tả |
|---|---|
| [`index.html`](index.html) | Trình xem tổng quan phần cứng v5.0 PRO, render 3D và BOM trực quan |
| [`manufacturing/Gerber_machbuom_v5_JLCPCB.zip`](manufacturing/Gerber_machbuom_v5_JLCPCB.zip) | Gói Gerber 4 lớp RS-274X + file khoan Excellon chuẩn gửi xưởng JLCPCB |
| [`manufacturing/BOM_JLCPCB_v5.csv`](manufacturing/BOM_JLCPCB_v5.csv) | Danh mục `44` linh kiện SMT chia làm `28` dòng đặt hàng kèm mã LCSC |
| [`manufacturing/CPL_JLCPCB_v5.csv`](manufacturing/CPL_JLCPCB_v5.csv) | Tọa độ gắp linh kiện Pick and Place cho cả 2 mặt `Top` và `Bottom` |
| [`manufacturing/machbuom_v5.step`](manufacturing/machbuom_v5.step) | Mô hình 3D STEP đầy đủ bo mạch để ướm thử trên CAD |
| [`visuals/machbuom_schematic.pdf`](visuals/machbuom_schematic.pdf) / [`visuals/machbuom_schematic.png`](visuals/machbuom_schematic.png) | Bản vẽ sơ đồ nguyên lý KiCad 10 (chia 8 khối chức năng trên khổ A3) |
| [`visuals/pcb_top.png`](visuals/pcb_top.png) / [`visuals/pcb_bottom.png`](visuals/pcb_bottom.png) | Ảnh raytracing 3D mặt trên và mặt dưới từ KiCad 10 |
| [`visuals/pcb_4_layers.png`](visuals/pcb_4_layers.png) / [`visuals/pcb_routing_4_layers.png`](visuals/pcb_routing_4_layers.png) / [`visuals/pcb_routing_4_layers_combined.png`](visuals/pcb_routing_4_layers_combined.png) | Hình ảnh phân tách 4 lớp đồng và đường đi dây PCB |
| [`kicad/machbuom.kicad_pro`](kicad/machbuom.kicad_pro) / [`kicad/machbuom.kicad_sch`](kicad/machbuom.kicad_sch) / [`kicad/machbuom.kicad_pcb`](kicad/machbuom.kicad_pcb) | Dự án KiCad 10 gốc kèm [`kicad/fp-lib-table`](kicad/fp-lib-table), [`kicad/sym-lib-table`](kicad/sym-lib-table) và thư viện footprint nội bộ [`kicad/lib/machbuom.pretty`](kicad/lib/machbuom.pretty) |
| [`docs/BAO_CAO_KIEM_THU_MACH.md`](docs/BAO_CAO_KIEM_THU_MACH.md) | Báo cáo kết quả ERC, DRC và đối soát cơ khí 3D |
| [`docs/HUONG_DAN_SAN_XUAT.md`](docs/HUONG_DAN_SAN_XUAT.md) | Quy trình đặt mạch JLCPCB (kiểm tra xoay linh kiện 3D trước thanh toán) |
| [`docs/BOM_machbuom.md`](docs/BOM_machbuom.md) | Bảng chi tiết từng linh kiện theo mặt đặt và mã LCSC |
| [`reports/verification.json`](reports/verification.json) / [`reports/erc.json`](reports/erc.json) / [`reports/drc.json`](reports/drc.json) / [`reports/component_review.json`](reports/component_review.json) | Kết quả kiểm định tự động ERC, DRC, BOM/CPL và rà soát cơ khí 3D |
