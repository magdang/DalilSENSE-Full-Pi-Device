# Thermal Head Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Print-ready head for the compact Pi 5 case with event, RGB and three thermal cameras, and the mux inside the dome.

**Architecture:** One new script, `thermal_head.py`, reuses `compact_case`, `compact_head` (thermal facets) and `minimal_head`
(event and RGB mounts). It checks itself with assertions before it writes any STL, as the other case scripts do.

**Tech Stack:** Python, manifold3d, numpy, Pillow.

**Spec:** `docs/superpowers/specs/2026-12-24-thermal-head-design.md`

## Global Constraints

- `minimal_head.py`, `compact_head.py`, `compact_case.py` and every existing STL stay unchanged.
- Event mount: same shape as the current head. RGB: holes 21 × 12.5 apart, 2.4 mm, M2 × 6 screws. Corner holes: unchanged.
- Side thermal cameras at 20°. Mux 54.61 × 35.56, holes 49.53 × 30.48.
- Nothing is committed without Marco's word.

## Review Focus

- Mux plugged in: every plug has 7.5 mm to bend → plug stand-ins collide with nothing.
- Event camera screw: a spanner reaches it with the dome in place → bolt and spanner stand-ins collide with nothing.
- RGB screws: tips touch nothing behind the head → screw stand-ins against Pi + HAT.
- Cover fitted: clears the case and the frame → cover against body and frame.
- Views: no part of the device in any camera's picture → clearance per camera above half its diagonal view.

### Task 1: Head and cover

**Files:** Create `hardware/case/Compact Pi5/thermal_head.py`

**Produces:** `build() -> Manifold`, `build_cover() -> Manifold`, `parts() -> [(name, solid, rgb)]`, `check(head, cover)`

- [x] `check` asserts: head and cover are each one piece; every part against body, frame, Pi + HAT and head < 0.05 mm³;
  event wall equals `minimal_head`'s, moved up, within 0.1 mm³; RGB hole spacing (21.0, 12.5); corner holes equal `compact_head.screw_xy()`
- [x] `check` asserts coverage of the RGB view: ≥ 98 % at 1 m, ≥ 99.5 % at 2 m; and the five free views
- [x] Run `python thermal_head.py`: ends with "all checks passed" and writes the STL files

### Task 2: Fit test piece

**Files:** Modify `hardware/case/Compact Pi5/thermal_head.py`

**Produces:** `fit_test() -> Manifold`: RGB mount, centre thermal facet and mux seat, flat on the bed

- [x] Assert: three separate pieces, all touching z = 0; each STL read back has the solid's volume within 0.1 %

### Task 3: Pictures and README

**Files:** Create `hardware/case/Compact Pi5/render_thermal.py`; modify `README.md` (case line and mounting row)

- [x] Run `python render_thermal.py`: `renders/t1_as_worn.png`, `t2_front.png`, `t3_mux_inside.png`, `t4_fit_test.png`; look at each
- [x] `git status`: only new files, `README.md` and the earlier demo-video changes
