"""
Second prototype - SIMULATED Raspberry Pi 5 (bare board + a generic passive heatsink).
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
  X = width   (-X = power-button / microSD wall, +X = USB / Ethernet side)
  Y = height  (open rim at 40.56, grows DOWN toward the floor)
  Z = depth   (+Z = port wall, which faces up when worn; back wall at Z ~ 0.6..4.4)
Board-local coordinates used below:
  bx = distance from the power-button (left) edge, 0..85
  by = distance from the USB-C / HDMI edge, 0..56
  h  = height above the top face of the PCB
"""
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
LEFT_GAP = 1.0                # board edge -> inner face of the -X wall (power button sticks out 0.45)
FRONT_GAP = 2.2               # board edge -> port wall (USB-C / HDMI stick out ~1.3..1.7)
X0 = INNER_X_MIN + LEFT_GAP   # X of the power-button edge
Z_EDGE = PORT_WALL_IN_Z - FRONT_GAP   # Z of the USB-C / HDMI edge

# ----------------------------- HEIGHTS ----------------------------------------
TOP_ROOM = 30.8               # PCB top -> rim, same as V4: the 4-pin sensor plug on the GPIO header is
                              # 23.6 mm tall and its wires bend over it (30 mm), under the frame
Y_TOP = RIM_Y + TOP_ROOM      # top face of the PCB
Y_BOT = Y_TOP + PCB_T         # underside of the PCB
POST_H = 5.0                  # printed posts under the board (underside parts are ~2 mm, microSD card ~1.7)
Y_FLOOR = Y_BOT + POST_H      # inner floor

HEATSINK_H = 15.0             # MEASURE: the passive heatsink you buy; anything up to ~28 mm fits
HEATSINK_B = (20.0, 44.0, 12.0, 48.0)   # generic footprint over SoC + RAM, clear of the camera connectors
PLUG_H = 23.6                 # 4-pin sensor plug on the GPIO header (as measured on the Jetson)
WIRE_H = 30.0
CSI_H = 4.1                   # MEASURE: camera connector with its latch closed
CSI = [(47.4, 50.3), (53.6, 56.5)]      # CAM/DISP 0 and 1, along bx; they run 0.6..16.1 along by


def bxz(bx, by):
    return X0 + bx, Z_EDGE - by


def hole_xz():
    return [bxz(bx, by) for bx, by in HOLES_B]


# ----------------------------- SOLIDS -----------------------------------------
def box(x0, x1, y0, y1, z0, z1):
    return m3.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def bbox(bx0, bx1, by0, by1, h0, h1):
    """Box in board coordinates (h above the PCB top; negative h = under the board)."""
    return box(X0 + bx0, X0 + bx1, Y_TOP - h1, Y_TOP - h0, Z_EDGE - by1, Z_EDGE - by0)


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
    p.append(("usb_lower", bbox(70.9, 88.4, 22.0, 36.2, 0, 16.0), METAL))     # USB 2 stack
    p.append(("usb_upper", bbox(70.9, 88.4, 40.0, 54.2, 0, 16.0), METAL))     # USB 3 stack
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
    p.append(("sensor_plug", bbox(7.1, 17.3, 50.3, 54.9, 2.5, PLUG_H), BLACK))           # pins 1..10 end
    p.append(("sensor_wires", bbox(7.6, 25.0, 50.8, 54.4, PLUG_H, WIRE_H), (0.85, 0.72, 0.10)))
    p.append(("soc", bbox(24.6, 41.7, 14.2, 31.3, 0, 1.5), BLACK))
    p.append(("rp1", bbox(52.4, 64.4, 29.0, 41.0, 0, 1.2), BLACK))
    b0, b1, c0, c1 = HEATSINK_B
    p.append(("heatsink_base", bbox(b0, b1, c0, c1, 1.5, 4.0), HEATSINK))
    for k in range(7):
        f0 = b0 + k * (b1 - b0 - 2.0) / 6
        p.append(("heatsink_fin", bbox(f0, f0 + 2.0, c0, c1, 4.0, HEATSINK_H), HEATSINK))
    for bx, by in HOLES_B:                                                 # M2.5 nut on top of each hole
        x, z = bxz(bx, by)
        p.append(("nut", cyl_y(5.0 / np.cos(np.pi / 6), Y_TOP - 2.0, Y_TOP, x, z, seg=6), METAL))
    return p


def camera_cables():
    """Keep-out for the two camera cables (GenX320 + RGB): each 22-pin cable leaves its connector
    flat, bends up within ~4 mm and rises straight to the frame. The zone covers either exit side."""
    out = []
    for i, (b0, b1) in enumerate(CSI):
        out.append((f"cable_zone_{i}", bbox(b0 - 2.0, b1 + 2.0, 0.6, 16.1, CSI_H, TOP_ROOM - 0.3), RIBBON))
    return out


def union(parts):
    return m3.Manifold.batch_boolean([p[1] for p in parts], m3.OpType.Add)


if __name__ == "__main__":
    s = union(build_board())
    bb = np.asarray(s.bounding_box())
    print("board envelope X %.2f..%.2f  Y %.2f..%.2f  Z %.2f..%.2f" % (bb[0], bb[3], bb[1], bb[4], bb[2], bb[5]))
    print("holes (X, Z):", [(round(x, 2), round(z, 2)) for x, z in hole_xz()])
