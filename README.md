<div align="center">

# Compi's Flyby Planner

**In-game multi-gravity-assist, launch-to-asymptote, and finite-SOI maneuver planner for Kerbal Space Program 1.12**

![KSP 1.12.x](https://img.shields.io/badge/KSP-1.12.x-blue?style=flat-square)
![RSS / RO / RP-1 & Stock](https://img.shields.io/badge/Systems-RSS%20%2F%20RP--1%20%2F%20Stock%20%2F%20OPM-orange?style=flat-square)
![Dependencies: None](https://img.shields.io/badge/Dependencies-None-brightgreen?style=flat-square)
![License: MIT](https://img.shields.io/badge/License-MIT-lightgrey?style=flat-square)

*Built for **RSS / RO / RP-1 + MechJeb 2 PVG** — works out of the box on Stock KSP, OPM, and any Kopernicus solar system.*  
*Created by **Compi** with **Google Antigravity**.*

<br />

<img width="100%" alt="Compi's Flyby Planner — Earth to Mars to Jupiter to Uranus (EMJU)" src="https://github.com/user-attachments/assets/261e9fe0-de51-4469-adea-008b3289f571" />

</div>

---

## Why I Made This

After playing **KSP RSS/RO/RP-1** for years, multi-planet flybys and gravity assists were always one of the most painful parts of the game — not because the physics is unsolvable, but because existing tools leave a huge gap between a theoretical transfer and actually flying a rocket:

* **Online calculators stop halfway** — They tell you *roughly when* to leave, but not **which launch site** to use, **what exact time of day** to launch, or **which inclination and LAN** to target around RSS's 23.44°-tilted Earth.
* **No help building the real maneuver** — Real rockets take anywhere from 7 to 14 minutes to reach orbit and end up in slightly different parking orbits. Calculators don't adapt to the orbit your rocket *actually* reached or drop a flyable maneuver node in-game.
* **Huge SOIs vs. tiny SOIs** — Around giants like Jupiter, you can eyeball an encounter across a span of weeks, yet only a razor-thin slice actually slingshots you to the next planet. Around small bodies like Mercury or Mars, the SOI is so tiny that dragging handles blindly in map view gives zero feedback.
* **Heavy external suites** — Tools like KSPTOT are very powerful, but require external desktop apps, MATLAB Runtime, config exports, and a steep learning curve rather than a fast in-game workflow.

Knowing firsthand what KSP and existing mods were missing, I built **Compi's Flyby Planner** with **Google Antigravity** to close the entire loop inside KSP:

> **Auto-discover ballistic flybys → Launch into the exact plane (1-click MechJeb PVG sync) → Compute the ejection node from your real LEO orbit → Thread each flyby SOI with 1-click deep-space MCCs.**

---

## What It Does

| Tab | What You Get |
| :--- | :--- |
| **1. Mission Search** | **Auto-Find Best Flybys** (1–3 gravity assists ranked in parallel vs. Direct, plus **Free-Return** mode when `Origin == Target`, **Ballistic** 0 m/s flyby mode, **Re-entry** mode with entry speed readout & **Max TOF** cap), manual sequence builder, optional DSMs (Juno ΔV-EGA / Cassini), **clickable Porkchop Plot**, top-down **Trajectory Map**, and **Saved Mission Bookmarks** across scenes & KCT simulations. |
| **2. Launch & PVG** | Automatically reads your **KSCSwitcher / RP-1** launch sites, ranks pads & daily windows by Earth-rotation bonus and short boiloff-friendly LEO coast time, and gives exact **Launch UT**, **Target Inclination**, **Target LAN**, **Launch Azimuth**, **Warp to Launch**, and **1-click Send Inc & LAN to MechJeb PVG**. |
| **3. LEO Ejection** | Reads your vessel's **actual live parking orbit** after SECO (absorbing ascent duration, eccentricity, and minor plane errors), refines the burn through KSP's **finite-SOI patched conics** (including DSM-aware ejection for Juno-style routes), warns if you clip the **Moon's SOI** (with a 1-click **Shift +1 Orbit** dodge), and creates the **Maneuver Node** directly in KSP. |
| **4. Live MCC** | Auto-detects your active interplanetary leg in solar orbit, includes **Find Cheapest MCC Time** and 1-click **At Planned DSM**, supports multi-rev resonant orbits, enforces safe flyby periapsis margins, targets atmospheric re-entry corridors in **Re-entry** mode, and drops the MCC node in one click. |

---

## Dependencies & Compatibility

* **Required Dependencies**: **None.** Zero external mods or runtimes required (no MATLAB Runtime, no Precise Node, no ClickThroughBlocker, no ToolbarControl).
* **KSP Version**: **1.12.x** (tested on 1.12.5).
* **Physics**: Built for **standard KSP patched conics** (RSS, RO, RP-1, Stock KSP, OPM, JNSQ, or any Kopernicus planet pack). *Not intended for Principia N-body trajectories.*
* **Optional Integrations** *(auto-detected at runtime — never required)*:
  * **MechJeb 2 (PVG)** — Enables one-click **Send Inc & LAN to MechJeb PVG** on the launchpad.
  * **KSCSwitcher / RSS / RP-1** — Automatically loads your configured Earth launch sites (Cape Canaveral, Kourou, Baikonur, Vandenberg, etc.) and formats dates using the 1951-01-01 UTC calendar.

---

## Installation

1. Download the latest `CompisFlybyPlanner-vX.Y.Z.zip` from the [**Releases**](../../releases) page (or install via **CKAN**).
2. Extract `GameData\CompisFlybyPlanner` into your KSP `GameData` folder:

```text
<Your KSP Folder>\GameData\CompisFlybyPlanner\
├── CompisFlybyPlanner.version
├── LICENSE
└── Plugins\
    ├── FlybyPlanner.Core.dll
    └── CompisFlybyPlanner.dll
```

3. Open in-game via the green slingshot **toolbar icon** or press **`Alt + F`** in the Space Center, Tracking Station, VAB/SPH, or Flight.

---

## Quick Flight Guide (RSS / RP-1 + MechJeb PVG)

1. **Plan (`Tab 1`)**: Pick your **Origin** and **Target** (e.g., `Earth` → `Uranus` or `Pluto`), set `Max TOF`, keep **Ballistic Only** checked, and click **Auto-Find Best Flybys**. Click **Bookmark** to save the mission to your savegame.
2. **Launch (`Tab 2`)**: On the pad (or in a KCT simulation), pick your launch site/window, click **Send Inc & LAN to MechJeb PVG**, then use **Warp to Launch** or MechJeb's **Launch to LAN**.
3. **Eject (`Tab 3`)**: Once in LEO after SECO, click **Compute Exact Ejection from Live LEO Orbit** (use **Shift +1 Orbit** if a Moon SOI warning appears), then click **Create Maneuver Node in KSP**.
4. **Fine-Tune (`Tab 4`)**: After leaving Earth's SOI (and after each intermediate flyby), open **Tab 4**, click **Compute MCC Through Finite-SOI Gravity Assist**, and click **Create MCC Maneuver Node**.

---

## Building From Source

Requires Visual Studio 2022 / MSBuild (.NET Framework 4.7.1 targeting pack) and a KSP 1.12 installation:

```powershell
# Build, run the 25-test RSS astrodynamics suite, and package GameData + release zip
.\build.ps1 -PackageZip
```

Pass `-KspManagedDir "D:\Path\To\KSP_x64_Data\Managed"` if KSP is installed in a custom directory.

---

## License

Released under the [MIT License](LICENSE) — Copyright (c) 2026 Compi.
