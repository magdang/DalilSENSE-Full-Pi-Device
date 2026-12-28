# Thermal Recording Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** The Pi dashboard records and shows three mux-connected thermal cameras, in the Jetson's files.

**Architecture:** `mlxget_pi` (C) links the Jetson's unchanged Melexis code and mux driver. The dashboard runs it like
`rgbget_pi`: a status file, a picture file in RAM, Ctrl-C to stop. For tests the same sources are linked with a simulated
I2C bus, mux and cameras (`mlxget_sim`).

**Tech Stack:** C (gnu11, pthread, no other library), Python 3 standard library, numpy, Pillow.

**Spec:** `docs/superpowers/specs/2026-12-28-thermal-recording-design.md`

## Global Constraints

- Mux only. `tools/mlxget/jetson/` = files of `cmu-impactlab/mlxget` at `9fb61af`, byte for byte.
- `repos/wearable` and everything in `data/` stay unchanged. No AI attribution in commits (AGENT.md).
- Existing `sync.csv` columns keep their names and order. Event and RGB recording never wait for the thermal cameras.
- Each test script finishes in about a minute.

## Review Focus

- One camera unplugged: the others record; the page names the missing one → Task 1, Task 3.
- A camera that never finishes an image: the others keep their rate within the first seconds → Task 1.
- No mux or I2C off: a sentence that says so, no crash, no empty folder → Task 1, Task 3.
- Wrong mux ports set: the status lists the ports where cameras were found → Task 1.
- Recording without thermal cameras: `sync.csv` is exactly as before → Task 2.

### Task 1: Recorder

**Files:** Create `tools/mlxget/{mlxget_pi.c,jet.h,Makefile,README.md,test_mlxget.py}`, `tools/mlxget/jetson/*`,
`tools/mlxget/sim/{sim_i2c.c,sim_redirect.h,linux/i2c.h,linux/i2c-dev.h}`

**Produces:** `mlxget_pi (-l | -o DIR) [--ports 2,5,4] [--format json|tif] [--view F] [--status F] [--min-free-gb N] [-s N]`,
`--probe`; exit 0 clean, 3 images dropped, 4 no camera. `--view` file: `THV1`, u16 cameras, u16 32, u16 24, u16 0,
u64 mono_ns, u32 number, 8 zero bytes; then per camera u8 port, u8 state (0 no camera, 1 ok, 2 no image), u16 0,
f32 min, f32 max, 32 × 24 × 3 RGB bytes. Little-endian.

- [x] Tests (fail first): files per camera ≈ 4/s; JSON same bytes as a real Jetson file's layout; temperatures within
      0.5 °C of the simulated scene; no zeros or impossible values in any file, first ones included; unplugged, returning,
      stuck camera; no mux; no bus; wrong ports; TIFF colours; clean stop on SIGINT and SIGTERM; copies equal the submodule
- [x] Implement until `make test` passes with `-Wall -Wextra` clean; commit

### Task 2: Matching

**Files:** Modify `tools/dashboard/pisync.py`; create `tools/dashboard/test_pisync.py`

**Produces:** `thermal_samples(d) -> {port: [(ts_ms - 400, name)]}`; `write_sync` adds three columns per port, sorted by port

- [x] Tests (fail first): nearest image after the 0.4 s correction; gap above 250 ms → `-1,-1,""`; no thermal → same bytes
      as the version before; both file formats
- [x] Implement; tests pass; commit

### Task 3: Dashboard

**Files:** Modify `tools/dashboard/dashboard.py`; create `tools/dashboard/test_dashboard.py`

**Consumes:** Task 1's program and view file, Task 2's `sync.csv`

- [x] Tests (fail first), against a running dashboard with stand-in cameras: thermal in `/api/status`; frames on
      `/frames/thermal`; Start/Stop writes `thermal-<group>/`, `run.json` and paired `sync.csv`; tick box off → no thermal
      folder; ports setting accepts `2,5,4`, rejects `2,2` and `9`; missing recorder → page as before
- [x] Implement; tests pass; look at the page in the browser, wide and phone size; commit

### Task 4: Docs and move

- [x] README, `docs/thermal-three-bus-test.md` and the head design say: mux, dome head
- [x] All tests once more; secrets check; commit the earlier uncommitted work separately
- [x] `origin` → `cmu-impactlab/DalilSENSE-Full-Pi-Device`; push `main`; compare local and remote commit
