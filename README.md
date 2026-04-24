# 🚗 Dr. Parking DELUXE

> A real-time 3D parking simulation game built with **OpenGL + GLUT** in a single C++ source file.

---

## 📋 Table of Contents

- [About](#about)
- [Features](#features)
- [Prerequisites](#prerequisites)
- [Building & Running](#building--running)
- [Controls](#controls)
- [Gameplay](#gameplay)
- [Levels](#levels)
- [Project Structure](#project-structure)
- [Technical Details](#technical-details)
- [Known Issues & Notes](#known-issues--notes)

---

## About

**Dr. Parking ** is a CS302N Computer Graphics & Visualization Lab project that demonstrates core OpenGL concepts through an interactive parking game. The player steers a red car into a highlighted green target slot across four levels of increasing difficulty — all rendered in real-time with lighting, textures, cameras, and physics.

---

## Features

- 🎮 **4 Progressive Levels** — straight-in, tight corridor, parallel parking, S-curve approach
- 📷 **5 Camera Modes** — third-person follow, top-down, first-person driver, side view, orbit
- 🌙 **Day / Night Toggle** — near-zero ambient at night with attenuated street-lamp spotlights
- 💡 **8-Light OpenGL Model** — 1 sun/moon + 6 street lamps + 1 car headlight spotlight
- 🧱 **OBB Collision Detection** — Separating Axis Theorem for precise rotated-box collision
- 🎨 **Procedural Textures** — asphalt, concrete/brick, and sky gradient generated at runtime
- 🚘 **Smooth Car Physics** — speed-proportional steering, friction, boundary enforcement
- 📸 **Camera Shake** — screen-shake effect on collision impact
- 🖥️ **HUD Overlay** — level, camera mode, speed, FOV, day/night status displayed on screen

---

## Prerequisites

| Platform       | Required Packages                              |
|----------------|------------------------------------------------|
| Linux (Ubuntu/Debian) | `sudo apt install freeglut3-dev libglu1-mesa-dev` |
| macOS          | Xcode Command Line Tools (GLUT included)       |
| Windows (MinGW)| FreeGLUT: [freeglut.sourceforge.net](https://freeglut.sourceforge.net/) |

A C++11 (or later) compiler is required (`g++` recommended).

---

## Building & Running

### Linux / macOS

```bash
g++ parking.cpp -o parking -lGL -lGLU -lglut -lm
./parking
```

### Windows (MinGW + FreeGLUT)

```bash
g++ parking.cpp -o parking.exe -lopengl32 -lglu32 -lfreeglut -lm
parking.exe
```

> **No external assets needed.** All textures are generated procedurally at runtime.

The application opens a **1100 × 700** window. The game starts immediately on Level 1.

---

## Controls

| Key             | Action                                                       |
|-----------------|--------------------------------------------------------------|
| `W` / `S`       | Accelerate forward / backward                                |
| `A` / `D`       | Steer left / right (speed-proportional)                      |
| `1`             | Camera: Third-person follow *(default)*                      |
| `2`             | Camera: Top-down overhead                                    |
| `3`             | Camera: First-person driver                                  |
| `4`             | Camera: Side view                                            |
| `5`             | Camera: Orbit (use ← → arrow keys to rotate)                 |
| `P`             | Toggle Perspective ↔ Orthographic projection                 |
| `N`             | Toggle Day ↔ Night                                           |
| `+` / `=`       | Zoom in (decrease FOV)                                       |
| `-` / `_`       | Zoom out (increase FOV)                                      |
| `R`             | Restart level *(after crash)* / Next level *(after parking)* |
| `ESC`           | Quit                                                         |

---

## Gameplay

1. **Park in the GREEN slot** — the target slot is highlighted in green; all other slots are white.
2. Drive carefully — collision with any obstacle or boundary **crashes** your car.
3. To park successfully, your car must come to a near-stop **fully inside** the target slot (OBB containment check).
4. After parking, press **R** to advance to the next level. After the last level, pressing R restarts from Level 1.
5. After a crash, press **R** to retry the current level.

---

## Levels

| Level | Style            | Difficulty | Description                                                                 |
|-------|------------------|------------|-----------------------------------------------------------------------------|
| 1     | Straight-in Row  | Easy       | 5 forward-facing slots in a row; target is the middle slot. Open approach.  |
| 2     | Tight Corridor   | Medium     | Single slot at the end of a narrow lane flanked by 3 parked cars.           |
| 3     | Parallel Parking | Hard       | 4 parallel slots against a wall; 3 adjacent parked cars increase difficulty.|
| 4     | S-Curve Approach | Hard       | 5 slots; target in the corner, accessible only through a zigzag bottleneck. |
---

## Project Structure

```
park_final.cpp          — entire project (single file)
│
├── Math & Helpers      — Vec2, clamp(), lerp(), D2R constant
├── OBB / SAT           — obbOverlap(), obbContains()
├── Level Data          — Slot, Obstacle, Level structs + buildLevels()
├── Game State          — CarState, GameStatus enum, physics constants
├── Camera System       — CamPos, 5 camera modes, smooth blending
├── Textures            — loadTextures() — asphalt, concrete, sky (procedural)
├── Lighting            — setupLighting(), updateDynamicLights(), setupStreetLights()
├── Drawing             — drawCar(), drawWheel(), drawGround(), drawParkingSlots(),
│                         drawObstacles(), drawStreetLightPoles(), drawSkybox(),
│                         drawShadow(), setupHeadlights(), drawHUD()
├── Physics Update      — updateGameState() — steering, movement, collision checks
└── GLUT Callbacks      — display(), reshape(), keyDown(), keyUp(), specialDown(), timerCB()
```

---

## Technical Details

### Collision Detection
- Uses **Oriented Bounding Boxes (OBB)** with the **Separating Axis Theorem (SAT)**
- Car half-extents: `CAR_HW = 0.95f` (width), `CAR_HH = 2.22f` (length) — tuned to match drawn geometry
- Parking detection uses `obbContains()` — all four car corners must lie inside the target slot

### Lighting (Fixed-Function OpenGL)
```
GL_LIGHT0      → Directional sun (day) / dim moon (night)
GL_LIGHT1–6    → 6 street-lamp spotlights (cutoff 15°, warm yellow, attenuation: 1.0 / 0.09 / 0.032)
GL_LIGHT7      → Car headlight spotlight (cutoff 22°, tracks car angle dynamically)
```

### Car Physics
```
MAX_SPEED   = 0.18 units/frame
ACCEL       = 0.010 units/frame²
FRICTION    = 0.88 (multiplied each frame when no key held)
TURN_RATE   = 2.8° per frame at full speed
Timer       = 16 ms (~62.5 fps)
```

### Procedural Textures (128×128, generated at runtime)
| Texture    | Method                                                         |
|------------|----------------------------------------------------------------|
| Asphalt    | XOR-shift noise with periodic light stripes every 8 rows       |
| Concrete   | Brick-bond pattern with grout lines and alternating row offset |
| Sky        | Linear colour gradient from horizon blue to zenith deep blue   |

All textures use `gluBuild2DMipmaps` with `GL_LINEAR_MIPMAP_LINEAR` for anti-aliasing at distance.

---

## Known Issues & Notes

- **Standard OpenGL only guarantees 8 lights (LIGHT0–LIGHT7).** All 8 are used; no additional lights can be added without switching to a shader-based renderer.
- On some Linux systems with integrated graphics, FreeGLUT may require `MESA_GL_VERSION_OVERRIDE=2.1` if OpenGL version detection fails.
- The game window is fixed at 1100×700 on startup but is fully resizable via the `reshape()` callback.

---

## Course Information

| Field              | Details                                        |
|--------------------|------------------------------------------------|
| Course             | CS302N — Computer Graphics & Visualization Lab |
| Instructor         | Prof. Somnath Dey                              |
| Framework          | OpenGL + GLUT (legacy fixed-function)          |
| Language           | C++11                                          |