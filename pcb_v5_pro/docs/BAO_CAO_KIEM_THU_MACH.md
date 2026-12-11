# Báo cáo kiểm thử kỹ thuật mạch Bướm v5.1 PRO

Báo cáo tổng hợp kết quả kiểm tra độc lập bằng KiCad 10 CLI, bộ phân tích EMC `kicad-happy` và kiểm tra hình học PCB trên các tệp xuất xưởng thực tế của `pcb_v5_pro`.

## 1. Kết quả kiểm tra tự động ([`verification.json`](../reports/verification.json))

| Hạng mục kiểm định | Công cụ thực thi | Kết quả | Chi tiết |
|---|---|---|---|
| Trạng thái tổng thể | Kiểm định khép kín KiCad 10 REV 5.1 | `READY` | Toàn bộ cổng tự động thoát với mã `0`; còn 2 bước kiểm tra ngoài tự thực hiện trước đặt hàng (JLCPCB 3D Preview và ướm lại CAD `thanV3`) |
| Schematic ERC | `kicad-cli sch erc --severity-all` | `0` error, `0` warning | Đủ `PWR_FLAG`, cô lập `/VDD_SPI`, cập nhật `U_ESD`, `C_VBUS` và `C_XTAL1/2` `15pF C0G` |
| PCB DRC | `kicad-cli pcb drc --severity-all --all-track-errors --schematic-parity` | `0` error, `0` unconnected, `0` parity | `42` cảnh báo silkscreen không chặn gia công (`silk_edge_clearance: 5`, `text_height: 21`, `silk_overlap: 16`); `0` lỗi clearance, hole clearance, hole-to-hole, shorting, courtyard, copper edge, solder mask bridge, starved thermal, isolated copper, dangling hay silk over copper |
| Luật thiết kế áp dụng | Design Rules trong [`machbuom.kicad_pro`](../kicad/machbuom.kicad_pro) | Đạt | Clearance `0.127 mm`, track min `0.127 mm`, via min `0.45 / 0.25 mm`, copper edge `0.30 mm`, hole clearance `0.250 mm`, solder mask bridge `0.08 mm`, không dùng `.kicad_dru` hay `drc_exclusions` |
| Phân tích EMC (`kicad-happy`) | `analyze_schematic.py` + `analyze_pcb.py --full` + `analyze_emc.py` | Điểm `71.5 / 100` | `RP-001` `48/48` via tín hiệu có via `/GND` `<= 1.00 mm`, `GP-002=GP-003=GP-004=SU-001=SU-002=0`; `GP-001` có `0` lỗi (`100%` trên `/USB_DP`, `/USB_DM`, `/RF_LNA`, `/XTAL_P`, `/XTAL_N`; `4` cảnh báo nhẹ `82.9%–94.7%` trên `/RX_SIG`, `/ANT_FEED`, `/PWM_SRV_R`, `/LED_OUT`). Có `2` cảnh báo mức error theo heuristic `DC-002` cho `U2` và `U3` do cách đặt tụ qua LDO/Buck, thực đo khoảng cách tụ gần nhất đều đạt (`C_BUCK_IN2->U2.3 = 2.49 mm`, `C_LDO_IN->U3.1 = 2.41 mm`, `C_LDO_OUT->U3.5 = 2.57 mm`) |
| Mặt phẳng đồng 4 lớp | Kiểm tra vùng đồng PCB | Đạt | `In1.Cu` `/GND` liền mạch `314.26 mm²` (`82.5%`, `1` đảo, `0` đoạn dây); `In2.Cu` `/+3V3` `174.40 mm²` (`45.8%`, `2` đảo nối kín) + `12` vùng chắn `/GND` tổng `238.10 mm²` (`62.5%`, `0` dây hở); cấm đồng ăng-ten cả 4 lớp; tổng `975` đoạn mạch (`614.22 mm`), `122` via |
| Cao tần, USB và cách ly nhiễu | Kiểm tra hình học `verify_geo.py` | Đạt | `/RF_LNA` + `/ANT_FEED` trên `F.Cu` rộng `0.34 mm` (50 Ohm trên `JLC04121H-7628`), `0` góc vuông, `max_gnd_via = 2.45 mm` theo trung điểm đoạn (`2.625 mm` toàn tuyến tại `X=8.61 mm` cạnh pad mass `C_RF1.2` nối via `(6.25, 16.95)`); `/XTAL_*` 100% `F.Cu`, `0` via, `0` góc vuông; không có linh kiện đáy hay đường mạch không liên quan dưới bụng `Y1`; `/BUCK_SW` đoạn chính `1.00 mm` trên `F.Cu`; không có dây nhạy cảm `/RX_SIG`, `/LDO_BP` cắt vùng cuộn cảm `L1`; `/USB_DP` `20.13 mm` vs `/USB_DM` `20.63 mm` lệch `0.50 mm` đi qua `U_ESD` |
| Lắp ráp 2 mặt và fiducial | Kiểm tra vị trí linh kiện | Đạt (`61` footprint) | `55` phần tử phi-fiducial (`20 Top`, `35 Bottom`) nằm gọn trong cửa sổ `[2.20, 2.20, 15.80, 19.10]`, cộng `6` fiducial (`FID1..3` Top, `FID4..6` Bottom) |
| Đối soát linh kiện & cơ khí 3D | [`component_review.json`](../reports/component_review.json) | `envelope_and_window_verified: true`, `step_interference_recheck_pending: true` (`mechanical_fit_verified: false`) | Giữ nguyên kích thước `18.00 x 22.50 x 1.20 mm` (`dx=dy=0` tại các cổng cắm) và cửa sổ đáy `[2.20..15.80, 2.20..19.10]`; cần kiểm tra lại va chạm `machbuom_v5.step` với khoang [`thanV3`](../../thanV3/01_Than_Lien_Khoi_Bionic_Pod_ESP32_C3_SuperMini_RealFit.step) trong CAD ngoài trước khi đặt mạch |
| Đồng bộ BOM / CPL / Gerber | Đối soát bảng mạch và `analyze_gerbers.py` | Đạt (`0` lỗi Gerber) | `46` linh kiện SMT (`29` dòng BOM) khớp `1:1` với `46` dòng CPL (`13 Top`, `33 Bottom`) và sơ đồ nguyên lý; gói Gerber 4 lớp + Excellon drill có `0` error (`2` cảnh báo paste bình thường cho pad không hàn thiếc/DNP/PTH) |

## 2. Cải tiến EMC/RF ở REV 5.1 so với REV 5.0

1. Phá bỏ hoàn toàn tuyến cắt trên `In1.Cu`: giữ `In1.Cu` làm mặt phẳng `/GND` tham chiếu liên tục (`0` đoạn mạch cắt qua, độ phủ `82.5%`, `1` đảo), giảm bức xạ vòng lặp cho toàn bộ mạch số, thạch anh và RF trên `F.Cu`.
2. Cải tổ tầng `In2.Cu` cho tín hiệu đáy: thay vùng đồng chia mảnh cũ bằng mặt phẳng `/+3V3` nối kín (`174.40 mm²`) kết hợp `12` vùng chắn `/GND` riêng ngay bên dưới các cụm tín hiệu tốc độ cao và nhạy cảm ở `B.Cu`, đưa `RP-001` lên `48/48` (`100%`).
3. Bổ sung bảo vệ USB `U_ESD` (`USBLC6-2SC6`) và tụ `C_VBUS` (`1 uF`): cân bằng chiều dài cặp vi sai `/USB_DP` (`20.13 mm`) và `/USB_DM` (`20.63 mm`, lệch `0.50 mm`) kèm lớp che chắn mass liên tục `100%`.
4. Phối hợp chuẩn 50 Ohm và thạch anh 40 MHz: chỉnh đường truyền RF trên `F.Cu` về đúng bề rộng `0.34 mm` cho điện môi `JLC04121H-7628`, điều chỉnh `C_XTAL1/2` sang `15pF C0G` (`C1548`), triệt tiêu các góc uốn 90 độ trên đường thạch anh và giữ sạch vùng dưới bụng `Y1`.

## 3. Liên kết báo cáo JSON gốc

- [`reports/verification.json`](../reports/verification.json)
- [`reports/drc.json`](../reports/drc.json)
- [`reports/erc.json`](../reports/erc.json)
- [`reports/component_review.json`](../reports/component_review.json)
