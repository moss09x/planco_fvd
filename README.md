# PlanCoFVD

**Force Vector Design (FVD) directly inside Planet Coaster 2's native coaster editor.**

PlanCoFVD repurposes Planet Coaster 2's built-in 3D track handles into time-based force and roll controls—letting you shape smooth, heartlined coasters with cubic force easing and quartic/continuous banking while baking directly into **100% vanilla-compatible** track geometry and Workshop blueprints.

---

## Features

- **Native 3D Handle Remapping:**
  - **Pitch handle → Vertical G (`#.# g`):** Cubic-eased transition from the previous section's ending vertical G to your target (`-3.0 g` to `+6.5 g`).
  - **Yaw handle → Lateral G (`#.# g`):** Cubic-eased transition to your target lateral G (`-3.0 g` to `+3.0 g`).
  - **Length handle → Time (`#.# s`):** Time-based section duration (`0.1 s` to `6.0 s`, defaulting to `1.0 s` on new sections).
  - **Roll handle → Roll (`#.#°` or `#.#°/s`):**
    - **Quartic (Default):** Smooth zero-velocity, zero-jerk world-space banking (`0°` upright, `±180°` directional left/right inversions, `±360°` directional barrel rolls, with automatic vertical-loop pole protection and near-vertical fallback).
    - **Cubic (`deg/s`):** Continuous roll-rate transitions that catch seamlessly back into Quartic without snapping to `0°/s`.
- **Vanilla-Compatible Multi-Segment Baking:**
  - Automatically subdivides each FVD section into uniform track segments (`2 m / 4 m / 6 m / 8 m` via the **Segment** slider) in a single atomic undoable preview/commit—so PC2's native Smooth tool, supports, and Workshop blueprints work normally without requiring the mod to view or ride.
- **Physics & Speed Modeling:**
  - **Automatic Entry Speed:** Walks the committed coaster behind your active build head back to the station using a 5-point distributed multi-car simulation factoring in stations, chain/cable lifts, LSM/hydraulic/holding launches (length, acceleration, target speed, slope), brakes, drive tyres, and gravity.
  - **Real Per-Train PC2 Friction:** Queries PC2's `TrackedRideCars.Trains` database via ForgeUtils for each train's exact `DynamicFriction`, `AirResistance / mass`, and ride friction multiplier.
  - **Train-Length Center-of-Mass Correction:** Automatically detects your train length and accounts for multi-car CoM height offsets across tight loops, crests, valleys, and lift crests.
  - **Heartlining:** Automatically selects a sensible default heartline offset per coaster type (sit-down, inverted/flying, stand-up, single-rail, family), with an inline **Override Heartline** slider.
- **Editor Quality of Life:**
  - **Group Delete with Preview Restore:** Pressing PC2's normal Delete button removes every segment of a baked PlanCoFVD section in one step and immediately restores the preview handles to match the deleted piece so you can tweak and re-place it right away.
  - **Smart Auto-Suspend:** Always starts OFF on new coasters and automatically suspends on non-standard track types (stations, lifts, launches, brakes, drive tyres, switch/animated tracks, and water slides), resuming seamlessly on Standard Track.
  - **Heartline Test Telemetry:** Automatically injects heartline-compensated live and peak Vertical/Lateral G-forces into Planet Coaster 2's native Live Data & Test Results panel.

---

## Requirements

- **Planet Coaster 2** (PC)
- **[ACSE](https://www.nexusmods.com/planetcoaster2/mods/1)** (0.7+)
- **[ForgeUtils](https://www.nexusmods.com/planetcoaster2/mods/18)**
- **[NoTrackLimits](https://www.nexusmods.com/planetcoaster2/mods/16)** *(Optional, recommended for tight `2 m` segments and extreme banking on all coaster models)*

---

## Installation

1. Install **ACSE** and **ForgeUtils** into your `Planet Coaster 2/Win64/ovldata/` folder.
2. Download the latest release of **PlanCoFVD** and extract the `Mod_PlanCoFVD` folder into:
   ```text
   Planet Coaster 2/Win64/ovldata/Mod_PlanCoFVD/
   ```
   The folder should contain `Manifest.xml` and `Main.ovl`.
3. Launch Planet Coaster 2 and open any coaster in the Track Editor.

---

## Usage

1. Place your station and lift hill or launch track normally (PlanCoFVD starts **OFF** by default).
2. Switch to **Standard Track** and click **Enable PlanCoFVD** in the left-hand **PlanCoFVD** panel.
3. Drag the four native 3D handles to shape each section:

   | Native Handle | PlanCoFVD Control | Readout | Easing |
   | --- | --- | --- | --- |
   | **Pitch** | Target Vertical G | `#.# g` | Cubic (`start → target`) |
   | **Yaw** | Target Lateral G | `#.# g` | Cubic (`start → target`) |
   | **Roll** | Target World Roll or Roll Rate | `#.#°` / `#.#°/s` | Quartic / Cubic |
   | **Length** | Duration | `#.# s` | — |

4. Confirm the piece to bake its segments and carry `(Vert G, Lat G, Roll Rate, Speed)` smoothly into the next section.
5. Use **Reset Continuity** at any time to start a fresh `1.0 g / 0.0 g / 0°/s` transition, or toggle **Override Speed** / **Override Heartline** inline for manual values.

---

## Building from Source

### Prerequisites
- Python 3.11+ (or [`uv`](https://docs.astral.sh/uv/))
- [OpenNaja/cobra-tools](https://github.com/OpenNaja/cobra-tools) cloned at `.tools/cobra-tools` with its virtualenv at `.tools/cobra-tools/.venv`

### Build & Deploy
```bash
# Pack ForceEditUI.ppuipkg + Main.ovl
python3 Build/build.py

# Build and deploy directly to Planet Coaster 2/Win64/ovldata/Mod_PlanCoFVD
python3 Build/build.py --deploy --ovldata "/path/to/Planet Coaster 2/Win64/ovldata"
```

### Run Unit Tests
The FVD math, easing, world-roll solver, sampler, multi-car speed simulator, and heartline telemetry have a standalone Lua test suite (`tests/test_math.lua`):
```bash
uv run --with lupa python3 -c 'import lupa; lupa.LuaRuntime().execute(open("tests/test_math.lua").read())'
```

---

## Credits & Acknowledgments

- **[OpenNaja / ACSE & Cobra Tools](https://github.com/OpenNaja)** for Cobra Engine scripting and OVL tooling.
- **[Distantz / ForgeUtils & ProTrack](https://github.com/Distantz)** for ForgeUtils (Lua & Gameface UI hooking, database bindings) and pioneering PC2 track-editor modding.
- **OpenFVD / FVD++ / KexEdit** for open Force Vector Design kinematics references.
