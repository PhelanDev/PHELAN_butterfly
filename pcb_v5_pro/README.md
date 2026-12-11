# Mạch Bướm ESP32-C3 v5.1 PRO (Bionic Pod RealFit)

Mạch điều khiển bay siêu gọn thiết kế khớp cơ khí cho khoang chứa trong file 3D [`01_Than_Lien_Khoi_Bionic_Pod_ESP32_C3_SuperMini_RealFit.step`](../thanV3/01_Than_Lien_Khoi_Bionic_Pod_ESP32_C3_SuperMini_RealFit.step). Toàn bộ dự án KiCad 10 phiên bản REV 5.1 và bộ hồ sơ xuất xưởng đã vượt qua ERC, DRC, phân tích EMC `kicad-happy` và đối soát hình học ở trạng thái `READY`.

## Thông số phần cứng cốt lõi

- Kích thước bo mạch: `18.00 x 22.50 mm`, bo 4 góc `R = 1.00 mm`, dày `1.20 mm` (lọt lòng khoang `19.00 x 23.70 mm`).
- Cấu trúc 4 lớp chuẩn `JLC04121H-7628` (`SIG / GND / +3V3(+vùng chắn GND) / SIG`): `F.Cu` (tín hiệu chính, vi dải RF 50 Ohm rộng `0.34 mm`, thạch anh 40 MHz), `In1.Cu` (mặt phẳng mass tham chiếu `/GND` liền mạch `314.26 mm²` / `82.5%`, `1` đảo, `0` tuyến cắt), `In2.Cu` (mặt phẳng nguồn `/+3V3` `174.40 mm²` / `45.8%` kèm `12` vùng chắn `/GND` dưới các đường tín hiệu đáy, tổng phủ `238.10 mm²` / `62.5%`), `B.Cu` (tín hiệu phụ, USB ESD và LDO).
- Vi điều khiển và RF: Chip `ESP32-C3FH4` (QFN-32 `5 x 5 mm`, 4 MB Flash nội, LCSC `C2858491`), thạch anh `40 MHz ±10 ppm` SMD3225 (`C5380316`) kèm tụ tải `15pF C0G` (`C_XTAL1`, `C_XTAL2`, `C1548`) đi hoàn toàn trên `F.Cu` với `0` via và `0` góc vuông, ăng-ten gốm `2450AT18A100E` (`C101431`) qua mạch phối hợp Pi và đường truyền `0.34 mm` có hàng rào via mass cách tối đa `2.45 mm`.
- Bảo vệ và phối hợp trở kháng USB: Bổ sung IC chống tĩnh điện `USBLC6-2SC6` (`U_ESD`, `C7519`) và tụ lọc `C_VBUS` (`1uF 16V`, `C52923`) ngay dưới cổng Type-C đứng `G-Switch GT-USB-7051A` (`C2843970`). Cặp vi sai `/USB_DP` (`20.13 mm`) và `/USB_DM` (`20.63 mm`) có độ lệch `0.50 mm`, tham chiếu mass liên tục `100%`.
- Kiến trúc nguồn 2S: Mạch hạ áp `TPS54302DDCR` (`C311983`) + cuộn cảm `4.7 uH 5 A` `CKST0503-4.7uH/M` (`C3002619`) cấp `6.0 V 3 A` cho 2 servo (`/V_SERVO`, UVLO bật `~7.1 V` / ngắt `~6.4 V`), cặp diode Schottky `B5819WS` (`C64886`) chọn nguồn giữa `/V_SERVO` và `/USB_VBUS` qua LDO `SPX3819M5-L-3-3` (`C18536`) cấp `3.3 V`.
- Lắp ráp SMT 2 mặt có kiểm soát: Bo gồm `61` footprint (`23 Top`, `38 Bottom`), trong đó `55` phần tử mạch (`20 Top`, `35 Bottom`) và `6` điểm định chuẩn quang học (`FID1..FID3` mặt trên, `FID4..FID6` mặt đáy). Bộ linh kiện gắp máy SMT gồm `46` vị trí (`13 Top`, `33 Bottom`, `29` dòng BOM), phần tử đáy nằm gọn trong cửa sổ `X [2.20, 15.80]`, `Y [2.20, 19.10]`, né gờ đỡ viền `1.70 mm` và vùng cấm đồng ăng-ten 4 lớp `[5.50..12.50, 19.20..22.50]`.
- Mạch LED cánh đa năng (`J_LED` `+ / D / -`): Lấy nguồn Buck qua diode `D3` (`SM4007PL 1A`, `C64898`) xuống `~5.15 V`, đóng cắt âm bằng `Q1` (`AO3400A`, `C20917`, điều khiển từ `GPIO4` có trở kéo xuống `R_LED_PD 100k`), chân dữ liệu `D` từ `GPIO8` qua `R5 330R`, dùng được cả dây LED 2 dây lẫn dây RGB địa chỉ `WS2812B / SK6812`.

## Lưu ý trước khi đặt gia công PCBA

Trước khi xác nhận đơn hàng SMT 2 mặt tại JLCPCB, cần mở JLCPCB 3D Assembly Preview kiểm tra chiều chân (Pin 1) của `U_ESD` (`C7519`) và 4 linh kiện đã xoay góc ở REV 5.1 (`U2` góc `180.00°`, `U3` góc `90.00°`, `D2` góc `90.00°`, `D3` góc `90.00°`), đồng thời kiểm tra khớp lắp tệp [`machbuom_v5.step`](manufacturing/machbuom_v5.step) với vỏ `thanV3` trong phần mềm CAD. Chi tiết xem tại [`docs/HUONG_DAN_SAN_XUAT.md`](docs/HUONG_DAN_SAN_XUAT.md).

## Bảng ánh xạ cổng cắm, pad hàn dây và firmware

| Cổng / Pad | Chân 1 | Chân 2 | Chân 3 | GPIO ESP32-C3FH4 | Ghi chú kết nối |
|---|---|---|---|---|---|
| `J_BAT` (pad SMD `2.54 mm`, trái) | `2S+` (`/V_2S`) | `GND` | Chưa dùng | Nguồn Pin 2S | Đầu vào Pin LiPo 2S (`7.4 V` danh định, tối đa `8.4 V`) |
| `J_RX` (pad SMD `2.00 mm`, phải trên) | `T` (`/RX_SIG`) | `G` (`/GND`) | `V` (`/+3V3`) | `GPIO3` (QFN Pin 8) | Receiver ELRS / SBUS, cấp nguồn `3.3 V`, hàn theo thứ tự `T - G - V` |
| `J_LED` (pad SMD `1.50 mm`, trái giữa) | `+` (`/V_LED`, `~5.15 V` qua `D3`) | `D` (`/LED_OUT`, `GPIO8` qua `R5 330R`) | `-` (`/LED_NEG`, GND qua `Q1`) | `GPIO4` (Pin 9) + `GPIO8` (Pin 14) | Dây 2 dây hàn `+` và `-`, điều khiển `GPIO4`; dây 3 dây hàn `+`, `D`, `-`, kéo `GPIO4 HIGH` trong `setup()` và xuất dữ liệu `GPIO8` |
| `J_SRV_L` (jump đực `2.54 mm`, trái dưới) | `S` (`/PWM_SRV_L`) | `V` (`/V_SERVO`) | `G` (`/GND`) | `GPIO5` (QFN Pin 10) | Servo trái cấp nguồn `6.0 V` từ Buck |
| `J_SRV_R` (jump đực `2.54 mm`, phải dưới) | `S` (`/PWM_SRV_R`) | `V` (`/V_SERVO`) | `G` (`/GND`) | `GPIO6` (QFN Pin 12) | Servo phải cấp nguồn `6.0 V` từ Buck, đối xứng với `J_SRV_L` |
| `JP_BOOT` / `JP_RST` | Nối tắt | `GND` | Chưa dùng | `GPIO9` / `EN` | Jumper pad mặt `B.Cu` (có nhãn `BOOT` / `RST`) kích Download Mode / Reset |

## Danh sách tệp chính trong dự án

| Tệp / Thư mục | Mô tả |
|---|---|
| [`manufacturing/Gerber_machbuom_v5_JLCPCB.zip`](manufacturing/Gerber_machbuom_v5_JLCPCB.zip) | Gói Gerber 4 lớp + file khoan Excellon + drill map gửi xưởng JLCPCB |
| [`manufacturing/BOM_JLCPCB_v5.csv`](manufacturing/BOM_JLCPCB_v5.csv) | Danh mục `46` linh kiện SMT chia làm `29` dòng đặt hàng kèm mã LCSC |
| [`manufacturing/CPL_JLCPCB_v5.csv`](manufacturing/CPL_JLCPCB_v5.csv) | Tọa độ gắp linh kiện Pick and Place 2 mặt (`13 Top`, `33 Bottom`) |
| [`manufacturing/machbuom_v5.step`](manufacturing/machbuom_v5.step) | Mô hình 3D STEP bo mạch để kiểm tra khớp cơ khí |
| [`visuals/machbuom_schematic.pdf`](visuals/machbuom_schematic.pdf) / [`visuals/machbuom_schematic.png`](visuals/machbuom_schematic.png) | Sơ đồ nguyên lý KiCad 10 REV 5.1 (8 khối chức năng, khổ A3) |
| [`visuals/pcb_top.png`](visuals/pcb_top.png) / [`visuals/pcb_bottom.png`](visuals/pcb_bottom.png) | Ảnh raytracing 3D mặt trên và mặt dưới từ KiCad 10 |
| [`visuals/pcb_4_layers.png`](visuals/pcb_4_layers.png) / [`visuals/pcb_routing_4_layers.png`](visuals/pcb_routing_4_layers.png) / [`visuals/pcb_routing_4_layers_combined.png`](visuals/pcb_routing_4_layers_combined.png) | Ảnh phân tách 4 lớp đồng và đường đi dây PCB |
| [`kicad/machbuom.kicad_pro`](kicad/machbuom.kicad_pro) / [`kicad/machbuom.kicad_sch`](kicad/machbuom.kicad_sch) / [`kicad/machbuom.kicad_pcb`](kicad/machbuom.kicad_pcb) | Dự án KiCad 10 gốc kèm [`kicad/fp-lib-table`](kicad/fp-lib-table), [`kicad/sym-lib-table`](kicad/sym-lib-table) và thư viện [`kicad/lib/machbuom.pretty`](kicad/lib/machbuom.pretty) |
| [`docs/BAO_CAO_KIEM_THU_MACH.md`](docs/BAO_CAO_KIEM_THU_MACH.md) | Báo cáo kiểm định ERC, DRC, EMC và đối soát hình học |
| [`docs/HUONG_DAN_SAN_XUAT.md`](docs/HUONG_DAN_SAN_XUAT.md) | Quy trình đặt mạch JLCPCB và danh sách kiểm tra xoay chân 3D |
| [`docs/BOM_machbuom.md`](docs/BOM_machbuom.md) | Bảng chi tiết từng linh kiện theo mặt đặt và mã LCSC |
| [`reports/verification.json`](reports/verification.json) / [`reports/erc.json`](reports/erc.json) / [`reports/drc.json`](reports/drc.json) / [`reports/component_review.json`](reports/component_review.json) | Hồ sơ kết quả kiểm định tự động REV 5.1 |
