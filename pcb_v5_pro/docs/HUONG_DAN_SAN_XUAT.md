# Hướng dẫn đặt mạch PCB và SMT 2 mặt tại JLCPCB (v5.0 PRO)

## 1. Thông số đặt gia công mạch in (PCB)

- Tệp Gerber tải lên: [`Gerber_machbuom_v5_JLCPCB.zip`](../manufacturing/Gerber_machbuom_v5_JLCPCB.zip)
- Kích thước: `18.00 mm x 22.50 mm`
- Số lớp đồng (Layers): `4 Layers`
- Độ dày bo (PCB Thickness): `1.2 mm` (bắt buộc đúng `1.2 mm` để vừa gờ đỡ trong thân 3D `thanV3`)
- Impedance Control / Stackup: Chọn chuẩn `JLC04121H-7628` (lớp 1 `F.Cu` và lớp 2 `In1.Cu` cách nhau lớp prepreg `7628`, giúp microstrip `0.27 mm` đạt xấp xỉ `50 Ohm`)
- Bề mặt mạ (Surface Finish): `ENIG-RoHS` (mạ vàng phẳng cho QFN-32 bước chân `0.5 mm` và ăng-ten gốm `2450AT18A100E`)
- Độ dày đồng (Copper Weight): `1 oz` lớp ngoài / `0.5 oz` lớp trong (theo chuẩn stackup `JLC04121H-7628`)
- Màu sơn phủ (Solder Mask): Tùy chọn (nên chọn xanh lá hoặc đen chữ trắng)

## 2. Cấu hình đặt lắp ráp linh kiện (PCBA / SMT)

- Tệp BOM tải lên: [`BOM_JLCPCB_v5.csv`](../manufacturing/BOM_JLCPCB_v5.csv)
- Tệp Pick and Place (CPL) tải lên: [`CPL_JLCPCB_v5.csv`](../manufacturing/CPL_JLCPCB_v5.csv)
- Kiểu lắp ráp (Assembly Side): Bắt buộc chọn **Both Sides** (2 mặt, gồm `13` linh kiện mặt `Top` và `31` linh kiện mặt `Bottom`, tổng `44` điểm gắp máy).
- Không chọn gắp các vị trí `DNP` (`C_RF1`, `C_RF2`), 2 hàng rào jump đực xuyên lỗ (`J_SRV_L`, `J_SRV_R`), các pad hàn dây (`J_BAT`, `J_LED`, `J_RX`) và jumper (`JP_BOOT`, `JP_RST`) vì chúng đã được loại khỏi file BOM và CPL.

> [!IMPORTANT]
> Trước khi nhấn thanh toán đơn hàng SMT trên JLCPCB, bắt buộc mở **JLCPCB 3D Placement Preview / Component Placement Viewer** để kiểm tra chiều chân (Pin 1 dot / vạch cực tính) của `U1` (`ESP32-C3FH4`), `U2` (`TPS54302`), `U3` (`SPX3819`), `D1`, `D2` (`B5819WS`), `D3` (`SM4007PL`), `Q1` (`AO3400A`), `ANT1` (`2450AT18A100E`) và cổng `USB1`. Nếu phần mềm gắp máy hiển thị lệch góc 90 độ hoặc 180 độ so với footprint trên PCB, chỉnh trực tiếp góc xoay trên công cụ xem trước của JLCPCB rồi mới xác nhận đơn.

## 3. Hoàn thiện dây nối và nạp firmware lần đầu

1. Hàn 2 hàng rào jump đực `1x3` thẳng đứng pitch `2.54 mm` lên hai cụm lỗ đối xứng `J_SRV_L` (cạnh trái) và `J_SRV_R` (cạnh phải) để cắm trực tiếp giắc 2 servo `S - V - G`, đồng thời hàn dây silicone mảnh lên 3 cụm pad SMD `J_BAT`, `J_LED` (3 pad `+ / D / -` hỗ trợ cả dây LED 2 dây điều khiển qua `GPIO4` lẫn dây 3 dây `WS2812B/SK6812` dùng `GPIO4` mở mass + `GPIO8` dữ liệu) và `J_RX` (`T - G - V`, cạnh phải trên). Cổng USB-C đứng `GT-USB-7051A` và 2 hàng rào servo đều hướng lên mặt `F.Cu` nên cần chừa không gian phía trên khi đóng nắp vỏ 3D.
2. Nạp firmware ESP32-C3 của dự án qua cổng `USB1` Type-C với cấu hình Arduino IDE / PlatformIO:
   - Board: `ESP32C3 Dev Module`
   - USB CDC On Boot: `Enabled`
   - Flash Mode: `DIO`, Flash Size: `4MB (32Mb)`
3. Nếu mạch mới trắng flash chưa vào chế độ nhận cổng COM tự động, nối tắt tạm thời hai pad `JP_BOOT` (có in chữ `BOOT` trên `B.SilkS`) rồi cắm cáp USB (hoặc chạm pad `JP_RST` có in chữ `RST`) để vào ROM Download Mode và nạp code.
