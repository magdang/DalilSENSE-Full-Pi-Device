"""
Ershad wearable - SIMULATED electronics stack: Jetson Nano Developer Kit (B01)
on top of the Waveshare "UPS Power Module (B)" with 4 x 18650 cells.

This is a simplified solid model (boxes and cylinders) used to
  * derive where the case needs openings (switch, BOOT, 8.4V jack, ports), and
  * check that the assembled stack fits inside the case without touching it.

Sources
  Waveshare outline drawing (UPS-Power-Module-B-details-size.jpg):
      board 100.00 x 79.00 mm, mounting holes on an 86.00 x 58.00 mm pattern,
      holes 10.00 mm from the switch-side edge (so 4 mm from the other one),
      17.00 mm from the charger-jack edge (so 4 mm from the back edge),
      hole diameter 2.5 mm.  ON/OFF slide switch on the short edge next to the
      back corner, 8.4V charger jack on the long (front) edge, same corner side.
  Jetson Nano B01 carrier: 100 x 79 mm, same 86 x 58 hole pattern, overall
      height 29 mm (PCB underside -> top of the heatsink).
  Fit test print with the real stack on it (Nov 16), which corrected the first guesses:
      * the Jetson's hole row is ~4 mm from its back edge, like the UPS board's,
        so the two boards are FLUSH; the Jetson connectors overhang the common
        front edge by ~2.5 mm,
      * the ON/OFF switch and the BOOT button are sunk into the board edge and
        hang BELOW the UPS PCB (not on top of it); BOOT is on the same short
        edge as the switch (Waveshare's drawing shows it on the front edge -
        this board is a newer revision),
      * the 8.4V jack is a small one, ~6 mm tall, ~8.5 mm wide,
      * switch, BOOT and jack positions along the edges matched within ~1 mm.

Everything marked MEASURE below is an estimate that should be confirmed with
calipers on the real stack before the full case is printed.

Coordinates are the case body's (mm), same as build_case_body.py (V3):
  X = width   (+X = barrel-jack side, -X = GPIO-header / switch side)
  Y = height  (open rim at 40.56, grows DOWN toward the floor)
  Z = depth   (ports face +Z, the port wall; back wall at Z ~ 0.6..4.4)
Board-local coordinates used below:
  u = distance from the +X (barrel-jack side) board edge, 0..100
  v = distance from the board's BACK edge toward the ports
"""
import numpy as np
import manifold3d as m3

# ----------------------------- CASE DATUMS (from V3) --------------------------
RIM_Y = 40.56                 # open rim; the middle frame sits on it
X_EDGE = 52.95                # +X edge of the boards: leaves 0.8 mm between the boards and the switch-side wall
                              # (V3 had 0.45 mm, too little now that four screws fix the position)
PORT_WALL_IN_Z = 96.3         # inner face of the port wall (V4: thin 4.3 mm wall)

# ----------------------------- STACK HEIGHTS ----------------------------------
STANDOFF_LOW = 20.0           # MEASURE: brass standoffs under the UPS board (battery bay)
UPS_PCB_T = 1.6
STANDOFF_UP = 10.0            # side photo of the real stack: ~10 mm between UPS board and Jetson carrier
JETSON_PCB_T = 1.6
JETSON_TOP_H = 28.8           # Jetson carrier TOP -> top of the heatsink; set so the whole stack is the
                              # measured 65 mm from the underside of the acrylic to the top of the heatsink
TOP_CLEAR = 2.0               # heatsink top below the RIM. The frame deck is 2 mm higher than its rim ring, so
                              # the heatsink has 4 mm of air and the stack may be up to ~3 mm taller. The 4-pin
                              # sensor plug on the GPIO header is ~23.6 mm tall and its wires must bend under the frame
ACRYLIC = True                # the Waveshare acrylic plate stays on, under the cells (measured 100 x 77 mm)
ACRYLIC_T = 3.0               # MEASURE: plate thickness
ACRYLIC_W, ACRYLIC_D = 100.0, 77.0
MOUNT_RAISE = 0.0             # extra floor pads under the stack (not needed: the harness thread is in the back wall)
PAD_H = MOUNT_RAISE if ACRYLIC else max(2.0, MOUNT_RAISE)   # floor pads under the four standoffs
BASE_H = (ACRYLIC_T if ACRYLIC else 0.0) + PAD_H            # standoff ends -> inner floor

Y_HEATSINK_TOP = RIM_Y + TOP_CLEAR
Y_J_TOP = Y_HEATSINK_TOP + JETSON_TOP_H        # top face of the Jetson carrier PCB
Y_J_BOT = Y_J_TOP + JETSON_PCB_T
Y_UPS_TOP = Y_J_BOT + STANDOFF_UP              # top face of the UPS PCB
Y_UPS_BOT = Y_UPS_TOP + UPS_PCB_T
Y_SEAT = Y_UPS_BOT + STANDOFF_LOW              # bottom end of the long standoffs (= top of the acrylic)
Y_STACK_BOT = Y_SEAT + (ACRYLIC_T if ACRYLIC else 0.0)   # underside of the stack (the acrylic plate)
Y_FLOOR = Y_SEAT + BASE_H                      # inner floor of the case
STACK_H = Y_STACK_BOT - Y_HEATSINK_TOP         # underside of the acrylic -> heatsink top (measured ~65 mm)

# ----------------------------- PLAN POSITION ----------------------------------
BOARD_W = 100.0
UPS_D = 79.0
JETSON_D = 79.0
FRONT_CLEAR = 0.7                              # UPS front edge to the port wall
Z_UPS_FRONT = PORT_WALL_IN_Z - FRONT_CLEAR
Z_UPS_BACK = Z_UPS_FRONT - UPS_D
JETSON_BACK_OVERHANG = 0.0    # fit test: both boards are flush (0); >0 would put the Jetson further back
Z_J_BACK = Z_UPS_BACK - JETSON_BACK_OVERHANG
Z_J_FRONT = Z_J_BACK + JETSON_D

# mounting holes, UPS-local (u, v): 86 x 58 pattern (Waveshare drawing)
HOLES_UV = [(4.0, 4.0), (90.0, 4.0), (4.0, 62.0), (90.0, 62.0)]

# ----------------------------- UPS FEATURES -----------------------------------
SWITCH_V = 16.0               # fit test: centre of the switch body from the UPS back edge
SWITCH_LEN = 13.0             # fit test: switch body length along the edge
LEVER_TRAVEL = 5.5            # fit test: the lever (4 mm wide) sits 3.4 mm either side of the centre
SWITCH_OUT = 4.3              # lever tip beyond the board edge (drawing ~4.3)
SWITCH_DROP = 4.5             # fit test: switch body hangs this far below the UPS PCB underside
LEVER_DROP = 5.1              # fit test: lowest point of the lever below the PCB underside
BOOT_V = 27.9                 # fit test: BOOT button centre from the UPS back edge
BOOT_DROP = 2.6               # fit test: BOOT button below the PCB underside
BOOT_OUT = 1.2
JACK_U = 93.6                 # fit test: 8.4V jack centre from the +X edge (6.4 mm from the switch side)
JACK_W = 8.5                  # fit test: jack body width
JACK_H = 6.0                  # fit test: jack body height below the PCB
JACK_D = 11.0
PLUG_H = 23.6                 # fit test photo: top of the sensor plug above the Jetson PCB
WIRE_H = 30.0                 # room the sensor wires need to bend over (above the Jetson PCB)
CELL_U = [17.8, 37.4, 57.0, 76.6]   # 18650 cell axes (holder pins in the drawing, 19.6 mm pitch)
CELL_D, CELL_L = 18.3, 65.0


def hole_xz():
    return [(X_EDGE - u, Z_UPS_BACK + v) for u, v in HOLES_UV]


Z_SWITCH = Z_UPS_BACK + SWITCH_V
Z_BOOT = Z_UPS_BACK + BOOT_V
X_JACK = X_EDGE - JACK_U
X_BOARD_MIN = X_EDGE - BOARD_W                 # -X edge of the boards (switch side)


# ----------------------------- SOLIDS -----------------------------------------
def box(x0, x1, y0, y1, z0, z1):
    return m3.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def ubox(u0, u1, y0, y1, v0, v1, z_back):
    """Box given in board-local u/v (see module docstring)."""
    return box(X_EDGE - u1, X_EDGE - u0, min(y0, y1), max(y0, y1), z_back + v0, z_back + v1)


def cyl_y(d, y0, y1, x, z, seg=48):
    """Cylinder along Y between y0 and y1 (rotating +Z onto -Y, then lifting it)."""
    c = m3.Manifold.cylinder(abs(y1 - y0), d / 2, d / 2, seg)
    return c.rotate([90, 0, 0]).translate([x, max(y0, y1), z])


def cyl_z(d, z0, z1, x, y, seg=48):
    return m3.Manifold.cylinder(z1 - z0, d / 2, d / 2, seg).translate([x, y, z0])


PCB = (0.10, 0.36, 0.20)
UPS_PCB = (0.07, 0.07, 0.09)
METAL = (0.78, 0.78, 0.80)
BLACK = (0.13, 0.13, 0.14)
HEATSINK = (0.22, 0.22, 0.24)
BRASS = (0.80, 0.62, 0.22)
CELL = (0.55, 0.86, 0.62)
RED = (0.90, 0.18, 0.15)
WHITE = (0.92, 0.92, 0.90)
BLUE = (0.20, 0.42, 0.85)


def build_stack():
    """Returns [(name, solid, rgb)] in case-body coordinates."""
    parts = []
    zu, zj = Z_UPS_BACK, Z_J_BACK
    jt = Y_J_TOP                      # heights above the Jetson PCB go toward -Y

    # --- acrylic plate and battery bay (hang under the UPS board) ---
    if ACRYLIC:
        v0 = (UPS_D - ACRYLIC_D) / 2
        parts.append(("acrylic", ubox((BOARD_W - ACRYLIC_W) / 2, (BOARD_W + ACRYLIC_W) / 2, Y_SEAT, Y_STACK_BOT,
                                      v0, v0 + ACRYLIC_D, zu), (0.78, 0.86, 0.92)))
    for x, z in hole_xz():
        parts.append(("standoff_low", cyl_y(5.0 / np.cos(np.pi / 6), Y_UPS_BOT, Y_SEAT, x, z, seg=6), BRASS))
    holder = ubox(8.0, 87.0, Y_UPS_BOT, Y_UPS_BOT + 1.2, 1.0, 78.0, zu)          # holder base
    holder += ubox(8.0, 87.0, Y_UPS_BOT, Y_UPS_BOT + 14.0, 1.0, 3.0, zu)         # end walls
    holder += ubox(8.0, 87.0, Y_UPS_BOT, Y_UPS_BOT + 14.0, 76.0, 78.0, zu)
    parts.append(("battery_holder", holder, BLACK))
    cy = Y_UPS_BOT + 1.2 + CELL_D / 2 + 0.1
    for u in CELL_U:
        parts.append(("cell", cyl_z(CELL_D, zu + 7.0, zu + 7.0 + CELL_L, X_EDGE - u, cy), CELL))

    # --- UPS board ---
    parts.append(("ups_pcb", ubox(0, BOARD_W, Y_UPS_TOP, Y_UPS_BOT, 0, UPS_D, zu), UPS_PCB))
    sw = ubox(BOARD_W - 4.0, BOARD_W + 1.0, Y_UPS_BOT, Y_UPS_BOT + SWITCH_DROP,
              SWITCH_V - SWITCH_LEN / 2, SWITCH_V + SWITCH_LEN / 2, zu)
    parts.append(("switch_body", sw, BLACK))
    lever = ubox(BOARD_W + 1.0, BOARD_W + SWITCH_OUT, Y_UPS_TOP + 0.7, Y_UPS_BOT + LEVER_DROP,
                 SWITCH_V - LEVER_TRAVEL, SWITCH_V + LEVER_TRAVEL, zu)   # swept range of the lever
    parts.append(("switch_lever", lever, RED))
    boot = ubox(BOARD_W - 3.0, BOARD_W + BOOT_OUT, Y_UPS_TOP, Y_UPS_BOT + BOOT_DROP, BOOT_V - 3.0, BOOT_V + 3.0, zu)
    parts.append(("boot_button", boot, WHITE))
    jack = ubox(JACK_U - JACK_W / 2, JACK_U + JACK_W / 2, Y_UPS_BOT, Y_UPS_BOT + JACK_H,
                UPS_D - JACK_D, UPS_D, zu)
    parts.append(("jack_8v4", jack, BLUE))
    for v in (46.0, 49.0, 52.0, 55.0, 58.0):                   # pogo pins under the 40-pin header
        parts.append(("pogo", cyl_y(1.6, Y_J_BOT, Y_UPS_TOP, X_EDGE - 91.5, zu + v, seg=16), BRASS))
    for x, z in hole_xz():
        parts.append(("standoff_up", cyl_y(5.0 / np.cos(np.pi / 6), Y_J_BOT, Y_UPS_TOP, x, z, seg=6), BRASS))

    # --- Jetson Nano B01 carrier (v measured from the JETSON back edge) ---
    def j(u0, u1, h0, h1, v0, v1):
        return ubox(u0, u1, jt - h1, jt - h0, v0, v1, zj)

    parts.append(("jetson_pcb", ubox(0, BOARD_W, Y_J_TOP, Y_J_BOT, 0, JETSON_D, zj), PCB))
    parts.append(("dc_jack", j(0.1, 9.1, 0, 11.0, 64.5, 79.0), BLACK))
    parts.append(("hdmi_dp", j(12.5, 31.0, 0, 18.5, 61.0, 81.0), METAL))
    parts.append(("usb_1", j(33.5, 48.0, 0, 15.8, 62.0, 81.5), METAL))
    parts.append(("usb_2", j(53.5, 68.0, 0, 15.8, 62.0, 81.5), METAL))
    parts.append(("ethernet", j(69.5, 85.5, 0, 13.6, 60.0, 81.5), METAL))
    parts.append(("micro_usb", j(86.5, 94.5, 0, 3.0, 73.5, 80.0), METAL))
    parts.append(("gpio_40pin", j(87.4, 92.6, 0, 11.0, 13.6, 64.4), BRASS))
    parts.append(("j38_header", j(92.6, 97.6, 0, 11.0, 1.0, 6.0), BRASS))
    parts.append(("sensor_plug", j(87.4, 92.6, 2.5, PLUG_H, 54.2, 64.4), BLACK))        # 4-pin plug to the top plate
    parts.append(("sensor_wires", j(88.0, 92.0, PLUG_H, WIRE_H, 46.0, 64.4), (0.85, 0.72, 0.10)))
    parts.append(("csi_0", j(1.0, 6.5, 0, 6.0, 36.0, 58.0), BLACK))
    parts.append(("csi_1", j(1.0, 6.5, 0, 6.0, 12.0, 34.0), BLACK))
    parts.append(("sodimm", j(12.5, 82.0, 0, 6.5, 44.0, 50.0), BLACK))
    parts.append(("module_pcb", j(12.5, 82.0, 6.5, 7.7, 4.0, 50.0), PCB))
    parts.append(("heatsink_base", j(17.0, 77.0, 7.7, 11.0, 7.0, 47.0), HEATSINK))
    for k in range(10):                                         # fins
        v0 = 7.0 + k * (40.0 - 2.2) / 9
        parts.append(("heatsink_fin", j(17.0, 77.0, 11.0, JETSON_TOP_H, v0, v0 + 2.2), HEATSINK))
    for x, z in hole_xz():
        parts.append(("jetson_screw", cyl_y(4.6, Y_J_TOP - 1.8, Y_J_TOP, x, z, seg=24), METAL))
    return parts


def union(parts):
    return m3.Manifold.batch_boolean([p[1] for p in parts], m3.OpType.Add)


if __name__ == "__main__":
    s = union(build_stack())
    bb = np.asarray(s.bounding_box())
    print("stack bbox  X %.2f..%.2f  Y %.2f..%.2f  Z %.2f..%.2f" % (bb[0], bb[3], bb[1], bb[4], bb[2], bb[5]))
    print("stack height (underside of the acrylic -> heatsink top): %.1f mm" % STACK_H)
