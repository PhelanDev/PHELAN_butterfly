# Hướng dẫn đặt mạch PCB và SMT 2 mặt tại JLCPCB (v5.1 PRO)

## 1. Thông số đặt gia công mạch in (PCB)

- Tệp Gerber tải lên: [`Gerber_machbuom_v5_JLCPCB.zip`](../manufacturing/Gerber_machbuom_v5_JLCPCB.zip) (gồm 16 tệp Gerber 4 lớp, Excellon PTH/NPTH, drill map và `gbrjob` nén phẳng).
- Kích thước: `18.00 mm x 22.50 mm`, bo 4 góc `R = 1.00 mm`.
- Số lớp đồng (Layers): `4 Layers`.
- Độ dày bo (PCB Thickness): `1.2 mm` (bắt buộc đúng `1.2 mm` để vừa gờ đỡ trong thân 3D `thanV3`).
- Impedance Control / Stackup: Chọn chuẩn `JLC04121H-7628` (lớp 1 `F.Cu` và lớp 2 `In1.Cu` cách nhau prepreg `7628`, giúp vi dải `0.34 mm` đạt trở kháng xấp xỉ `50 Ohm` cho ăng-ten 2.4 GHz).
- Bề mặt mạ (Surface Finish): `ENIG-RoHS` (mạ vàng phẳng cho QFN-32 bước chân `0.5 mm`, ăng-ten gốm `2450AT18A100E` và các pad jumper/wirepad).
- Độ dày đồng (Copper Weight): `1 oz` lớp ngoài / `0.5 oz` lớp trong (mặc định của stackup `JLC04121H-7628`).
- Màu sơn phủ (Solder Mask): Tùy chọn (khuyến nghị xanh lá hoặc đen chữ trắng).

## 2. Cấu hình đặt lắp ráp linh kiện (PCBA / SMT)

- Tệp BOM tải lên: [`BOM_JLCPCB_v5.csv`](../manufacturing/BOM_JLCPCB_v5.csv) (`29` mã BOM).
- Tệp Pick and Place (CPL) tải lên: [`CPL_JLCPCB_v5.csv`](../manufacturing/CPL_JLCPCB_v5.csv) (`46` vị trí gắp máy).
- Kiểu lắp ráp (Assembly Side): Bắt buộc chọn Both Sides (2 mặt, gồm `13` linh kiện mặt `Top` và `33` linh kiện mặt `Bottom`, có sẵn fiducial `FID1..FID3` trên `Top` và `FID4..FID6` trên `Bottom`).
- Không chọn gắp các vị trí `DNP` (`C_RF1`, `C_RF2`), 2 hàng rào jump đực xuyên lỗ (`J_SRV_L`, `J_SRV_R`), các pad hàn dây (`J_BAT`, `J_LED`, `J_RX`), pad jumper (`JP_BOOT`, `JP_RST`) và 6 điểm `FID1..FID6` vì đã được tách khỏi BOM và CPL.

> [!IMPORTANT]
> Trước khi nhấn thanh toán đơn hàng SMT trên JLCPCB, bắt buộc mở công cụ JLCPCB 3D Placement Preview / Component Placement Viewer để kiểm tra chiều chân (Pin 1 dot / vạch cực tính). Đặc biệt lưu ý các linh kiện mới hoặc vừa xoay góc ở REV 5.1: `U_ESD` (`USBLC6-2SC6`, mã `C7519`, góc `90.00°` tại `9.0000, -7.3800`, kiểm tra kỹ chấm chân 1), `U2` (`TPS54302DDCR`, xoay `180.00°`), `U3` (`SPX3819M5-L-3-3`, xoay `90.00°`), `D2` (`B5819WS`, xoay `90.00°`), `D3` (`SM4007PL`, xoay `90.00°`), cùng `U1`, `D1`, `Q1`, `ANT1` và `USB1`. Nếu thư viện 3D của JLCPCB hiển thị lệch góc 90 độ hoặc 180 độ so với footprint trên bo, chỉnh trực tiếp góc xoay trên công cụ xem trước của JLCPCB trước khi xác nhận đơn.
>
> Ngoài ra, hãy tải [`machbuom_v5.step`](../manufacturing/machbuom_v5.step) vào phần mềm CAD để kiểm tra lại khoảng hở với vỏ `thanV3` (lưu ý mô hình 3D của cổng `USB1 GT-USB-7051A` không tự nhúng vào file STEP khi xuất từ CLI do thiếu đường dẫn thư viện 3D ngoài, cần chừa khoảng cao `10.5 mm` phía trên pad `USB1` mặt `Top`).

## 3. Hoàn thiện dây nối và nạp firmware lần đầu

1. Hàn 2 hàng rào jump đực `1x3` thẳng đứng pitch `2.54 mm` lên hai cụm lỗ đối xứng `J_SRV_L` (cạnh trái) và `J_SRV_R` (cạnh phải) để cắm trực tiếp giắc 2 servo `S - V - G`, đồng thời hàn dây silicone mảnh lên 3 cụm pad SMD `J_BAT`, `J_LED` (3 pad `+ / D / -` hỗ trợ cả dây LED 2 dây điều khiển qua `GPIO4` lẫn dây 3 dây `WS2812B/SK6812` dùng `GPIO4` mở mass + `GPIO8` dữ liệu) và `J_RX` (`T - G - V`, cạnh phải trên).
2. Nạp firmware ESP32-C3 của dự án qua cổng `USB1` Type-C với cấu hình Arduino IDE / PlatformIO:
   - Board: `ESP32C3 Dev Module`
   - USB CDC On Boot: `Enabled`
   - Flash Mode: `DIO`, Flash Size: `4MB (32Mb)`
3. Nếu mạch mới trắng flash chưa tự mở cổng COM, nối tắt tạm thời hai pad `JP_BOOT` (có nhãn `BOOT` trên `B.SilkS`) rồi cắm cáp USB (hoặc chạm pad `JP_RST` có nhãn `RST`) để vào ROM Download Mode và nạp code.
