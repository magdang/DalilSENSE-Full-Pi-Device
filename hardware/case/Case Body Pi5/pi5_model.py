"""
Second prototype - SIMULATED Raspberry Pi 5 (board + cooler), with the Raspberry Pi AI HAT+ 2
stacked on top when WITH_AI_HAT is set.
Powered from outside by a USB-C power bank: no UPS / battery inside the case.

Simplified solid model (boxes) used to
  * place the openings (USB-C / micro-HDMI, USB / Ethernet, power button, microSD), and
  * check that the board, its plugs and the camera cables fit inside the case.

Source: Raspberry Pi 5 mechanical drawing (RP-008347-DS, Raspberry Pi Ltd, 2023-10-09):
  board 85 x 56 mm, mounting holes dia 2.7 mm on a 58 x 49 mm pattern, 3.5 mm from the
  power-button edge and from the USB-C edge; USB-C at 11.2, micro-HDMI at 25.8 and 39.2
  from the power-button edge; Ethernet centre 10.2, USB stacks 29.1 and 47 from the
  USB-C edge, USB/Ethernet overhang the board edge by 3 mm; heights above the PCB:
  power button 4.1, USB-C 3.2, micro-HDMI 3.4.
  Read off the drawing (1:1 at A4), +-0.3 mm: the two 22-pin camera connectors
  (CAM/DISP 0 and 1) at 47.4..50.3 and 53.6..56.5 from the power-button edge,
  0.6..16.1 from the USB-C edge; GPIO header 7.1..58 x 50.3..54.9; microSD card
  sticking out ~1.8 mm under the power-button edge at 22.5..33.5; USB stacks ~16 mm
  tall, Ethernet ~13.5 mm.
Marked MEASURE: not on the drawing, estimated; check on the real board.

Coordinates are the case body's (mm), same as V3 / V4:
  X = width   (+X = power-button / microSD wall, -X = USB / Ethernet side)
  Y = height  (open rim at 40.56, grows DOWN toward the floor)
  Z = depth   (+Z = port wall: USB-C + micro-HDMI, the bottom when worn; back wall at Z ~ 0.6..4.4)
Board-local coordinates used below (the official drawing's: looking at the component side
with the USB / Ethernet ports on the right, bx runs to the right and by runs up):
  bx = distance from the power-button / microSD edge, 0..85
  by = distance from the USB-C / HDMI edge, 0..56
  h  = height above the top face of the PCB

ORIENTATION (fixed 2026-12-11). The first version placed the board with X = X0 + bx, which is a
MIRROR IMAGE of the real Pi 5: the mounting holes are symmetric, so the board still dropped onto
the posts, but the USB-C / HDMI window ended up beside the GPIO header (seen on the first fit-test
print). With the USB-C edge on the port wall (+Z), the real board has its microSD edge toward +X,
so X = X0 - bx. check_handedness() below fails if the mapping is ever mirrored again.
"""
import os

import numpy as np
import manifold3d as m3

# ----------------------------- CASE DATUMS (V3 / V4) --------------------------
RIM_Y = 40.56                 # open rim; the middle frame sits on it
INNER_X_MIN, INNER_X_MAX = -47.85, 57.10
PORT_WALL_IN_Z = 96.3         # inner face of the port wall (4.3 mm wall, as V4)

# ----------------------------- BOARD ------------------------------------------
BOARD_W, BOARD_D = 85.0, 56.0
PCB_T = 1.6                   # MEASURE (the drawing gives no thickness)
HOLE_D = 2.7
HOLES_B = [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)]

# ----------------------------- PLACEMENT --------------------------------------
LEFT_GAP = 1.0                # microSD / power-button edge -> inner face of the +X wall (button sticks out 0.45)
FRONT_GAP = 2.2               # board edge -> port wall (USB-C / HDMI stick out ~1.3..1.7)
X0 = INNER_X_MAX - LEFT_GAP   # X of the microSD / power-button edge; bx runs toward -X
Z_EDGE = PORT_WALL_IN_Z - FRONT_GAP   # Z of the USB-C / HDMI edge

# ----------------------------- AI HAT+ 2 --------------------------------------
# Raspberry Pi AI HAT+ 2 (Hailo-10H) stacked on the Pi. Source: product brief RP-009655,
# "Physical specification": board 65 x 56.5 mm, holes on the same 58 x 49 pattern; a 5 mm deep notch
# on the microSD edge for the PCIe ribbon (17.5 / 18 / 21 mm from the GPIO edge); a 10 x 16 mm cut-out
# 47.5 mm from the microSD edge on the USB-C edge, right above the Pi's two camera connectors;
# heatsink 64 x 42.5 mm, 3.2 mm thick, 14 mm over its two push pins. Supplied with 16 mm spacers and
# a 16 mm GPIO stacking header so the Pi's Active Cooler fits underneath.
WITH_AI_HAT = True
HAT_GAP = 16.0                # spacers: Pi PCB top -> HAT PCB underside
HAT_PCB_T = 1.6               # MEASURE
HAT_W, HAT_D = 65.0, 56.5
HAT_TOP = HAT_GAP + HAT_PCB_T
HAT_PCIE_NOTCH = (0.0, 5.0, 21.0, 39.0)      # bx0, bx1, by0, by1
HAT_CAM_SLOT = (47.5, 57.5, 0.0, 16.0)
HAT_SINK = (0.5, 64.5, 6.0, 48.5)            # MEASURE: where the 64 x 42.5 heatsink sits
HAT_SINK_H = 4.2                             # 3.2 mm heatsink + ~1 mm thermal pads
HAT_PINS_B = [(3.5, 9.5), (60.5, 46.5)]      # MEASURE: the two push pins (diagonal corners)
HAT_PIN_UP, HAT_PIN_DOWN = 10.5, 2.5         # MEASURE: push pin above / below the HAT PCB (14 mm overall)
HAT_GPIO_PIN_H = 6.0                         # MEASURE: stacking-header pins above the HAT
PCIE_RIBBON_OUT = 2.5                        # MEASURE: the ribbon's loop beyond the microSD edge

# ----------------------------- HEIGHTS ----------------------------------------
TOP_ROOM = float(os.environ.get("PI5_TOP_ROOM", 40.8 if WITH_AI_HAT else 30.8))
                              # (the compact case sets PI5_TOP_ROOM before importing this file: its own
                              # frame has shorter parts under the rim, so its body can be lower)
                              # PCB top -> rim. Bare Pi: 30.8 as V4 (a 23.6 mm sensor plug on the GPIO header
                              # and its wires, under the frame). With the AI HAT+ 2 (+10 mm): the plug sits on
                              # the stacking header's pins above the HAT (17.6): seat 18.6 + 14 mm plug + 6 mm
                              # wire bend = 38.6; and the HAT's push pin by the microSD edge (top at 28.1) must
                              # pass under the frame's snap clip, which hangs 11 mm below the rim (at 38.8 the
                              # simulation showed them touching; at 40.8 there are 1.7 mm between them)
Y_TOP = RIM_Y + TOP_ROOM      # top face of the PCB
Y_BOT = Y_TOP + PCB_T         # underside of the PCB
POST_H = 5.0                  # printed posts under the board (underside parts are ~2 mm, microSD card ~1.7)
Y_FLOOR = Y_BOT + POST_H      # inner floor

HEATSINK_H = 13.0 if WITH_AI_HAT else 15.0   # MEASURE: cooler on the Pi. Under the HAT it must stay below
                              # 16 mm (the Active Cooler does); without the HAT anything up to ~28 mm fits
HEATSINK_B = (20.0, 44.0, 12.0, 48.0)   # generic footprint over SoC + RAM, clear of the camera connectors
PLUG_H = 23.6                 # 4-pin sensor plug on the GPIO header (as measured on the Jetson)
WIRE_H = 30.0
CSI_H = 4.1                   # MEASURE: camera connector with its latch closed
CSI = [(47.4, 50.3), (53.6, 56.5)]      # CAM/DISP 0 and 1, along bx; they run 0.6..16.1 along by


def bxz(bx, by):
    return X0 - bx, Z_EDGE - by


def check_handedness():
    """The real board is right-handed in (bx, by, h): on the official drawing bx runs right, by runs up
    and the components face the viewer. Fails if the placement is a mirror image."""
    o = np.array([*bxz(0, 0)])
    ex = np.array([*bxz(1, 0)]) - o                 # body (X, Z) step for +1 bx
    ey = np.array([*bxz(0, 1)]) - o                 # body (X, Z) step for +1 by
    bx_dir = np.array([ex[0], 0.0, ex[1]])
    by_dir = np.array([ey[0], 0.0, ey[1]])
    h_dir = np.array([0.0, -1.0, 0.0])              # h grows toward the rim = -Y
    det = float(np.dot(np.cross(bx_dir, by_dir), h_dir))
    assert det > 0.5, f"board placement is mirrored (handedness {det:+.0f})"
    return det


def hole_xz():
    return [bxz(bx, by) for bx, by in HOLES_B]


# ----------------------------- SOLIDS -----------------------------------------
def box(x0, x1, y0, y1, z0, z1):
    return m3.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def bbox(bx0, bx1, by0, by1, h0, h1):
    """Box in board coordinates (h above the PCB top; negative h = under the board)."""
    return box(X0 - bx1, X0 - bx0, Y_TOP - h1, Y_TOP - h0, Z_EDGE - by1, Z_EDGE - by0)


def cyl_y(d, y0, y1, x, z, seg=48):
    c = m3.Manifold.cylinder(abs(y1 - y0), d / 2, d / 2, seg)
    return c.rotate([90, 0, 0]).translate([x, max(y0, y1), z])


def cyl_z(d, z0, z1, x, y, seg=48):
    return m3.Manifold.cylinder(z1 - z0, d / 2, d / 2, seg).translate([x, y, z0])


PCB = (0.10, 0.36, 0.20)
METAL = (0.78, 0.78, 0.80)
BLACK = (0.13, 0.13, 0.14)
HEATSINK = (0.22, 0.22, 0.24)
BRASS = (0.80, 0.62, 0.22)
WHITE = (0.92, 0.92, 0.90)
RED = (0.90, 0.18, 0.15)
BLUE = (0.20, 0.42, 0.85)
RIBBON = (0.95, 0.60, 0.15)


def build_board(sd_card=True):
    """Returns [(name, solid, rgb)] in case-body coordinates."""
    p = []
    pcb = bbox(0, BOARD_W, 0, BOARD_D, -PCB_T, 0)
    for bx, by in HOLES_B:
        x, z = bxz(bx, by)
        pcb -= cyl_y(HOLE_D, Y_TOP - 1, Y_BOT + 1, x, z, 24)
    p.append(("pcb", pcb, PCB))
    # --- USB-C / micro-HDMI edge (faces the port wall) ---
    p.append(("usb_c", bbox(7.7, 14.7, -1.3, 6.5, 0, 3.2), METAL))
    p.append(("hdmi_0", bbox(22.4, 29.2, -1.7, 6.5, 0, 3.4), METAL))
    p.append(("hdmi_1", bbox(35.8, 42.6, -1.7, 6.5, 0, 3.4), METAL))
    p.append(("uart", bbox(29.8, 35.0, 2.2, 5.4, 0, 4.4), WHITE))
    # --- camera connectors (GenX320 / RGB camera cables) ---
    for i, (b0, b1) in enumerate(CSI):
        p.append((f"csi_{i}", bbox(b0, b1, 0.6, 16.1, 0, CSI_H), WHITE))
    # --- USB / Ethernet edge (+X) ---
    p.append(("ethernet", bbox(66.9, 88.0, 2.1, 18.1, 0, 13.5), METAL))
    p.append(("usb_lower", bbox(70.9, 88.4, 22.0, 36.2, 0, 16.0), METAL))     # USB 3 stack (blue), centre 29.1
    p.append(("usb_upper", bbox(70.9, 88.4, 40.0, 54.2, 0, 16.0), METAL))     # USB 2 stack, centre 47
    p.append(("port_pins", bbox(67.0, 85.0, 2.0, 54.0, -PCB_T - 3.0, -PCB_T), BRASS))   # through-hole legs
    # --- power-button edge (-X) ---
    p.append(("power_button", bbox(-0.45, 3.0, 16.0, 20.7, 0, 4.1), BLACK))
    p.append(("leds", bbox(0.0, 2.5, 11.6, 14.5, 0, 2.0), WHITE))
    p.append(("pcie_fpc", bbox(1.3, 4.7, 24.6, 35.3, 0, 2.5), BLACK))
    p.append(("microsd_socket", bbox(0.0, 14.0, 21.5, 34.5, -PCB_T - 1.5, -PCB_T), METAL))
    if sd_card:
        p.append(("microsd_card", bbox(-1.8, 12.0, 22.5, 33.5, -PCB_T - 1.7, -PCB_T - 0.9), BLUE))
    p.append(("underside", bbox(7.0, 58.0, 7.0, 49.0, -PCB_T - 1.5, -PCB_T), BLACK))   # MEASURE: SMD parts (clear of the posts)
    # --- top side ---
    p.append(("gpio_40pin", bbox(7.1, 58.0, 50.3, 54.9, 0, 8.5), BRASS))
    if WITH_AI_HAT:
        seat = HAT_TOP + 1.0                                                              # plug on the stacking pins
        p.append(("sensor_plug", bbox(7.1, 17.3, 50.3, 54.9, seat, seat + 14.0), BLACK))
        p.append(("sensor_wires", bbox(7.6, 25.0, 50.8, 54.4, seat + 14.0, seat + 20.0), (0.85, 0.72, 0.10)))
    else:
        p.append(("sensor_plug", bbox(7.1, 17.3, 50.3, 54.9, 2.5, PLUG_H), BLACK))       # pins 1..10 end
        p.append(("sensor_wires", bbox(7.6, 25.0, 50.8, 54.4, PLUG_H, WIRE_H), (0.85, 0.72, 0.10)))
    p.append(("soc", bbox(24.6, 41.7, 14.2, 31.3, 0, 1.5), BLACK))
    p.append(("rp1", bbox(52.4, 64.4, 29.0, 41.0, 0, 1.2), BLACK))
    b0, b1, c0, c1 = HEATSINK_B
    p.append(("heatsink_base", bbox(b0, b1, c0, c1, 1.5, 4.0), HEATSINK))
    for k in range(7):
        f0 = b0 + k * (b1 - b0 - 2.0) / 6
        p.append(("heatsink_fin", bbox(f0, f0 + 2.0, c0, c1, 4.0, HEATSINK_H), HEATSINK))
    for bx, by in HOLES_B:                                                 # on top of each hole: M2.5 nut, or the
        x, z = bxz(bx, by)                                                 # HAT's 16 mm spacer + its top screw
        if WITH_AI_HAT:
            p.append(("hat_spacer", cyl_y(5.0 / np.cos(np.pi / 6), Y_TOP - HAT_GAP, Y_TOP, x, z, seg=6), BRASS))
            p.append(("hat_screw", cyl_y(4.6, Y_TOP - HAT_TOP - 1.8, Y_TOP - HAT_TOP, x, z, seg=24), METAL))
        else:
            p.append(("nut", cyl_y(5.0 / np.cos(np.pi / 6), Y_TOP - 2.0, Y_TOP, x, z, seg=6), METAL))
    if WITH_AI_HAT:
        p += hat_parts()
    return p


def hat_parts():
    """Raspberry Pi AI HAT+ 2 on its 16 mm spacers: PCB with its two cut-outs, heatsink with push pins,
    GPIO stacking header and the PCIe ribbon looping up past the microSD edge."""
    p = []
    pcb = bbox(0, HAT_W, 0, HAT_D, HAT_GAP, HAT_TOP)
    pcb -= bbox(*HAT_PCIE_NOTCH, HAT_GAP - 1, HAT_TOP + 1)
    pcb -= bbox(*HAT_CAM_SLOT[:2], HAT_CAM_SLOT[2] - 1, HAT_CAM_SLOT[3], HAT_GAP - 1, HAT_TOP + 1)
    p.append(("hat_pcb", pcb, (0.08, 0.30, 0.18)))
    b0, b1, c0, c1 = HAT_SINK
    sink = bbox(b0, b1, c0, c1, HAT_TOP, HAT_TOP + HAT_SINK_H)
    sink -= bbox(HAT_CAM_SLOT[0] - 2.5, HAT_CAM_SLOT[1] + 2.0, -1, HAT_CAM_SLOT[3] + 2.5, HAT_GAP, HAT_TOP + 20)
    p.append(("hat_heatsink", sink, HEATSINK))
    for bx, by in HAT_PINS_B:
        x, z = bxz(bx, by)
        p.append(("hat_push_pin", cyl_y(7.0, Y_TOP - HAT_TOP - HAT_PIN_UP, Y_TOP - HAT_GAP + HAT_PIN_DOWN, x, z, 24), BLACK))
    p.append(("hat_gpio_header", bbox(7.1, 58.0, 50.3, 54.9, 8.5, HAT_GAP), BLACK))
    p.append(("hat_gpio_pins", bbox(7.1, 58.0, 50.8, 54.4, HAT_TOP, HAT_TOP + HAT_GPIO_PIN_H), BRASS))
    p.append(("pcie_ribbon", bbox(-PCIE_RIBBON_OUT, 1.3, 24.6, 35.3, 1.0, HAT_TOP + 2.0), RIBBON))
    return p


def camera_cables():
    """Keep-out for the two camera cables (GenX320 + RGB): each 22-pin cable leaves its connector
    flat, bends up within ~4 mm and rises straight to the frame. The zone covers either exit side."""
    out = []
    for i, (b0, b1) in enumerate(CSI):
        if WITH_AI_HAT:      # each cable rises through the HAT's 10 x 16 mm cut-out, then on up to the frame
            lo, hi = max(b0 - 2.0, HAT_CAM_SLOT[0] + 0.2), min(b1 + 2.0, HAT_CAM_SLOT[1] - 0.2)
            out.append((f"cable_zone_{i}", bbox(lo, hi, 0.6, HAT_CAM_SLOT[3] - 0.2, CSI_H, TOP_ROOM - 0.3), RIBBON))
        else:
            out.append((f"cable_zone_{i}", bbox(b0 - 2.0, b1 + 2.0, 0.6, 16.1, CSI_H, TOP_ROOM - 0.3), RIBBON))
    return out


def union(parts):
    return m3.Manifold.batch_boolean([p[1] for p in parts], m3.OpType.Add)


check_handedness()


if __name__ == "__main__":
    s = union(build_board())
    bb = np.asarray(s.bounding_box())
    print("board envelope X %.2f..%.2f  Y %.2f..%.2f  Z %.2f..%.2f" % (bb[0], bb[3], bb[1], bb[4], bb[2], bb[5]))
    print("holes (X, Z):", [(round(x, 2), round(z, 2)) for x, z in hole_xz()])
