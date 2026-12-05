from __future__ import annotations

from pathlib import Path

from cadgen import build123d as bd
from cadgen import read_step, step

_HERE = Path(__file__).resolve().parent
FRAME_STEP = _HERE / "01_Than_Lien_Khoi_Bionic_Pod_ESP32_C3_SuperMini_RealFit.step"
PCB_STEP = Path(r"E:\machbuom\machbuom_v5.step")

PCB_OFFSET = (9.0, 19.50, -4.800)
PCB_ROT_Z_DEG = 180.0

USB1_LOCAL_XY = (9.0, -3.40)
USB1_TOP_Z = 1.195
USB1_WIDTH = 8.94
USB1_DEPTH = 3.20
USB1_HEIGHT = 10.50
USB1_POCKET_WIDTH = 8.34
USB1_POCKET_DEPTH_XY = 2.56
USB1_POCKET_DEPTH_Z = 6.50


def _usb1_proxy() -> bd.Shape:
    """Build vertical GT-USB-7051A receptacle envelope at KiCad USB1 origin."""
    outer = bd.extrude(bd.SlotOverall(USB1_WIDTH, USB1_DEPTH), USB1_HEIGHT)
    pocket = bd.Pos(0.0, 0.0, USB1_HEIGHT - USB1_POCKET_DEPTH_Z) * bd.extrude(
        bd.SlotOverall(USB1_POCKET_WIDTH, USB1_POCKET_DEPTH_XY),
        USB1_POCKET_DEPTH_Z + 0.1,
    )
    shroud = (outer - pocket).moved(
        bd.Pos(USB1_LOCAL_XY[0], USB1_LOCAL_XY[1], USB1_TOP_Z)
    )
    shroud.color = bd.Color(0.75, 0.78, 0.82)
    shroud.label = "usb1_gt_usb_7051a_envelope"
    return shroud


@step(out="fit_machbuom_v5_thanv3.step")
def fit_machbuom_v5_thanv3():
    """Assemble machbuom v5 PCB and USB1 vertical envelope into thanV3 RealFit frame."""
    frame = read_step(FRAME_STEP)
    frame.label = "than_v3_frame"
    frame.color = bd.Color(0.82, 0.84, 0.88)

    pcb_loc = bd.Pos(*PCB_OFFSET) * bd.Rot(0.0, 0.0, PCB_ROT_Z_DEG)
    pcb = read_step(PCB_STEP).moved(pcb_loc)
    pcb.label = "pcb_machbuom_v5"

    usb_proxy = _usb1_proxy().moved(pcb_loc)
    usb_proxy.label = "usb1_gt_usb_7051a_envelope"

    return bd.Compound(
        children=[frame, pcb, usb_proxy],
        label="fit_machbuom_v5_thanv3",
    )


if __name__ == "__main__":
    fit_machbuom_v5_thanv3()
