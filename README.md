# Compi's Flyby Planner (v1.0)

An in-game gravity-assist & interplanetary mission planner for **Kerbal Space Program 1.12**, built specifically for **RSS / RO / RP-1 + MechJeb2 PVG** (and compatible with Stock KSP, OPM, and any Kopernicus solar system).

> Built with **Google Antigravity**.

## Why I Made This

After playing **KSP RSS/RO/RP-1** for years, gravity assists and multi-planet flybys were always one of the most frustrating parts of the game — not because the orbital mechanics are impossible, but because of the gap between what existing tools calculate and what you actually need to fly a rocket in KSP:

* **Online flyby calculators stop halfway**: They tell you *roughly when* to depart, but they don't tell you **which launch site** to use, **what exact time of day** to launch, or **which inclination and LAN** to target around RSS's 23.44°-tilted Earth.
* **No help building the actual maneuver**: Rockets take different amounts of time to reach orbit (7–14 minutes) and end up in slightly different parking orbits. Existing tools don't adapt to the orbit your rocket *actually* reached or drop a ready-to-fly maneuver node in-game.
* **Huge SOIs vs. tiny SOIs in map view**: Around massive bodies like Jupiter, you can eyeball an encounter across a span of weeks, yet only a tiny slice of that actually flings you to the next planet. Around small bodies like Mercury or Mars, the SOI is so tiny that dragging maneuver handles blindly in map view gives no encounter at all.
* **Heavy external suites**: Tools like KSPTOT are incredibly capable, but require external apps, MATLAB Runtime, config exports, and a steep learning curve instead of a clean in-game workflow.

Knowing firsthand what KSP and existing mods were missing, I built **Compi's Flyby Planner** with Antigravity to close the entire loop directly inside the game: **auto-discover ballistic flybys → pick launch site, time, inclination & LAN (sent straight to MechJeb PVG) → compute the ejection node from your live LEO orbit → fine-tune with finite-SOI deep-space MCCs.**

## Features

1. **Auto-Find Ballistic Flybys & Manual Multi-Flyby Search (Tab 1)**
   * Pick an **Origin** and **Target** (e.g., `Earth -> Pluto`, `Earth -> Uranus`, `Earth -> Mercury`, `Kerbin -> Jool`) and click **`Auto-Find Best Flybys`** — evaluates 1–3 flyby gravity-assist routes in parallel alongside the Direct baseline and ranks them by total $\Delta v$, $\Delta v$ saved, and ballistic cleanliness (`0 m/s` unpowered flybys).
   * Interactive **clickable Porkchop Plot** (click anywhere to slide departure date / TOF to fit your RP-1 rollout schedule) + top-down **Trajectory Map**.
   * **Multiple Saved Mission Bookmarks**: Save, name, and switch between multiple concurrent probe plans per savegame (`saves/<Save>/compis_flyby_planner.cfg` + `persistent.sfs`), surviving every scene switch and KCT/KRASH simulation.
2. **Launch Site Ranking, Launch Clock & MechJeb PVG Alignment (Tab 2)**
   * Solves Earth's 23.44° axial tilt and reads your active `KSCSwitcher` / RP-1 launch sites automatically.
   * Ranks launch sites and daily windows by rotation boost and short boiloff-friendly LEO coast time.
   * Exact **Launch UT** (calibrated directly to KSP's inertial `Planetarium.Zup` frame), **Target Inclination**, **Target LAN**, **Launch Azimuth**, one-click **Warp to Launch**, and one-click **Send Inc & LAN to MechJeb PVG**.
3. **Live-Orbit LEO Ejection & Moon SOI Check (Tab 3)**
   * Reads your vessel's *actual* parking orbit after SECO — absorbing ascent duration differences, slight eccentricity, or small plane errors.
   * Refines the burn through KSP's **finite-SOI patched conics** (including 2-stage targeting through huge SOIs like Jupiter) and drops the **Maneuver Node** directly in KSP with one click (no Precise Node needed).
   * Automatically warns if your escape hyperbola clips the **Moon's SOI** and provides a 1-click **`Shift +1 Orbit (Avoid Moon)`** button.
4. **Live Deep-Space MCC Through Flyby SOIs (Tab 4)**
   * Auto-detects your active transfer leg in heliocentric space and computes a small 3D Mid-Course Correction that threads the flyby planet's finite SOI straight into the next planet.

## Dependencies & Compatibility

* **Required Dependencies**: **None!** Zero external mod or runtime dependencies (no MATLAB Runtime, no ClickThroughBlocker, no ToolbarControl, no Precise Node required).
* **KSP Version**: KSP **1.12.x** (tested on 1.12.5).
* **Physics**: Built for **standard KSP patched conics** (RSS, RO, RP-1, Stock KSP, OPM, JNSQ, or any Kopernicus planet pack). *Not intended for Principia N-body trajectories.*
* **Optional Integrations** (auto-detected at runtime — never required):
  * **MechJeb 2 (PVG)**: Enables one-click **Send Inc & LAN to MechJeb PVG** on the launchpad.
  * **KSCSwitcher / RP-1 / RSS**: Automatically loads all configured Earth launch sites (Cape Canaveral, Kourou, Baikonur, Vandenberg, etc.) and uses the 1951-01-01 UTC calendar.

## Installation

1. If upgrading from an earlier prototype, **delete** any old `GameData\FlybyPlanner` folder first.
2. Copy `GameData\CompisFlybyPlanner` into your KSP `GameData` directory:

```text
<Your KSP Folder>\GameData\CompisFlybyPlanner\
├── CompisFlybyPlanner.version
├── LICENSE
└── Plugins\
    ├── FlybyPlanner.Core.dll
    └── CompisFlybyPlanner.dll
```

Open in-game via the green slingshot **toolbar button** or press **`Alt + F`** in Space Center, Tracking Station, VAB/SPH, or Flight.

## Recommended RSS / RP-1 + MechJeb PVG Workflow

1. **Plan (Tab 1)**: Pick Origin & Target, set `Max TOF`, enable `Ballistic Only`, and click **Auto-Find Best Flybys** (or build a custom sequence). Click **Bookmark** to save it.
2. **Launch (Tab 2)**: On the pad (or in KCT simulation), pick your site/window, click **Send Inc & LAN to MechJeb PVG**, then use **Warp to Launch** or MechJeb's **Launch to LAN** button.
3. **Eject from LEO (Tab 3)**: After SECO, click **Compute Exact Ejection from Live LEO Orbit** (shift +1 orbit if Moon warning appears), then **Create Maneuver Node in KSP**.
4. **Fine-Tune (Tab 4)**: After exiting Earth's SOI (and after each intermediate flyby), open Tab 4, click **Compute MCC Through Finite-SOI Gravity Assist**, and click **Create MCC Maneuver Node**.

## Building From Source

```powershell
.\build.ps1
```

## License

MIT License — see [LICENSE](LICENSE).
