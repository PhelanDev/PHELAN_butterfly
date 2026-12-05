# Báo cáo kiểm thử kỹ thuật mạch Bướm v5.0 PRO

Báo cáo tổng hợp kết quả kiểm tra độc lập bằng KiCad 10 CLI và đối soát hình học trên bộ tệp xuất xưởng thực tế của `pcb_v5_pro`.

## 1. Kết quả kiểm tra tự động ([`verification.json`](../reports/verification.json))

| Hạng mục kiểm định | Công cụ thực thi | Kết quả | Chi tiết |
|---|---|---|---|
| Trạng thái tổng thể | Kiểm định khép kín KiCad 10 | `READY` | Đầy đủ tất cả kiểm tra bắt buộc, mã thoát `0` |
| Schematic ERC | `kicad-cli sch erc --severity-all` | `0` error, `0` warning | Khai báo đủ `PWR_FLAG`, tách riêng `/VDD_SPI` khỏi `/+3V3` |
| PCB DRC | `kicad-cli pcb drc --severity-all --all-track-errors --schematic-parity` | `0` error, `0` unconnected, `0` parity | Không có lỗi clearance, hole clearance, shorting hay track/via dangling (`33` cảnh báo silkscreen nhẹ từ cỡ chữ ký hiệu chân và viền thư viện; `0` lỗi `hole_to_hole`, `copper_edge_clearance`, `courtyards_overlap`) |
| Khoảng cách tối thiểu thực thi | Design Rules gốc trong [`machbuom.kicad_pro`](../kicad/machbuom.kicad_pro) | Đạt | Clearance `0.127 mm`, track min `0.127 mm`, via min `0.45 / 0.25 mm`, copper edge `0.30 mm`, hole clearance `0.250 mm`, solder mask bridge `0.08 mm`, không dùng file `.kicad_dru` lách luật |
| Cấu trúc bo và vùng cấm đồng | Kiểm tra hình học PCB | Đạt | `18.00 x 22.50 mm`, `R = 1.00 mm`, dày `1.20 mm`, 4 lớp đồng (`In1.Cu` mass liền mạch, cấm đồng ăng-ten cả 4 lớp) |
| Lắp ráp 2 mặt có kiểm soát | Kiểm tra vị trí & lớp linh kiện | Đạt (`53` linh kiện) | `20` phần tử trên `F.Cu`, `33` phần tử trên `B.Cu` nằm hoàn toàn trong cửa sổ an toàn `[2.20, 2.20, 15.80, 19.10]` |
| Đồng bộ BOM / CPL / Xuất xưởng | Kiểm tra đối soát bảng mạch | Đạt | `44` mã gắn máy SMT trên BOM khớp 1:1 với `44` dòng trong CPL (`13 Top`, `31 Bottom`) |
| Đối soát linh kiện & cơ khí 3D | [`component_review.json`](../reports/component_review.json) | `all_verified: true`, `mechanical_fit_verified: true` | Đối chiếu khoang [`thanV3`](../../thanV3/01_Than_Lien_Khoi_Bionic_Pod_ESP32_C3_SuperMini_RealFit.step), bo `18.00 x 22.50 mm`, bụng hở đáy `15.60 x 20.30 mm` (`U3`, `D3`, `Q1` nằm lọt khoang hở đáy), `L1` (`CKST0503-4.7uH/M`), cổng USB-C đứng `GT-USB-7051A` (`C2843970`, cao `10.5 mm` mặt trên `F.Cu`), 2 jump đực `2.54 mm` đối xứng trái/phải (`J_SRV_L`, `J_SRV_R`), pad dây LED cánh đa năng `J_LED` (`+ / D / -` qua `D3 + Q1 + R_LED_PD`), cụm pad `J_RX` (`T - G - V`) và nhãn `BOOT` / `RST` mặt `B.SilkS` |
| Tính toàn vẹn mapping chân | Kiểm tra đối soát netlist & GPIO | Đạt | Ánh xạ đúng chân `GPIO3` (`J_RX`), `GPIO4`/`GPIO8` (`J_LED`), `GPIO5` (`J_SRV_L`), `GPIO6` (`J_SRV_R`), `GPIO9` (`BOOT`) |

## 2. Nâng cấp giải quyết triệt để lỗi v4.0

1. Vừa cơ khí khoang 3D: thu gọn bo từ `20 x 22 mm` thành `18.00 x 22.50 x 1.20 mm` bằng cách chuyển từ module `ESP32-C3-MINI-1` sang chip rời `ESP32-C3FH4` kèm mạch phối hợp ăng-ten gốm `2450AT18A100E`.
2. Cấp nguồn servo đúng chuẩn `6.0 V`: bổ sung Buck `TPS54302DDCR` (`6.0 V 3 A`) thay cho việc đưa trực tiếp pin 2S `8.4 V` vào servo `5 V / 6 V`, có cầu phân áp UVLO (`R_BUCK_EN 187k` / `R_EN_PD 38.3k`) ngắt an toàn khi pin cạn.
3. Không cấp nguồn từ chân flash nội: cô lập hoàn toàn chân `U1.18` (`/VDD_SPI`) bằng tụ lọc riêng `C_SPI 1 uF`.
4. Không sai chuẩn chân boot: tách riêng lưới `/GPIO2_PU` và `/EN`, giữ kéo lên `R4 10k` cho `GPIO8`, `R5 330R` hạn dòng chân dữ liệu `D` của `J_LED`, và bổ sung tầng điều khiển dây LED cánh từ Buck `3 A` (`D3 SM4007PL` + `Q1 AO3400A` + `R_LED_PD 100k`) cùng nhãn `BOOT` / `RST` rõ nét cạnh `JP_BOOT` / `JP_RST`.
5. Thiết kế 4 lớp thoát nhiễu: lớp `In1.Cu` đóng vai trò mặt phẳng mass tham chiếu cho cả đường truyền `50 Ohm` mặt trên (`0.27 mm`) và các đường tín hiệu, triệt tiêu các túi mass cô lập trên `B.Cu` và `F.Cu`.

## 3. Liên kết báo cáo JSON gốc

- [`reports/verification.json`](../reports/verification.json)
- [`reports/drc.json`](../reports/drc.json)
- [`reports/erc.json`](../reports/erc.json)
- [`reports/component_review.json`](../reports/component_review.json)
