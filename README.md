# 2D Navigation System (Godot C++)

This project contains implementation of the 2D navigation system which can be used for games or other visual 2D simulations. The system includes pathfinding, agents movement along their paths, agents local avoidance and obstacles of any shapes. The navigation system is navigation mesh based. The system benefits from fast constrained triangulation calculations when using derived and adapted Delaunator and Constrainautor libraries (see ThirdPartyNotices.md).

Note that this project used GDExtension and needs appropriate setup. So it is recommended for more advanced users who are looking for C++ performance. For beginners, it is recommended to start with Unity C# version of the project which can be found in https://github.com/rom8smi/NavigationSystemUnityCs2D.

There are various example scenes set in the project to cover different kind of scenarios. Here are some examples of these.

<summary>Spiral - two streams of agents move around obstacles as these are alligned in a spiral pattern.</summary>
<br>
<p align="center">
  <img src="gifs/Spiral.gif" alt="Spiral" width="100%">
</p>

<summary>RandomDynamicObstacles - generates dynamic obstacles, rebuilds navigation mesh and moves agents all at once.</summary>
<br>
<p align="center">
  <img src="gifs/RandomDynamicObstacles.gif" alt="RandomDynamicObstacles" width="100%">
</p>

## More demos

<details>
  <summary>BlockedDestination - two flows of agents blocked by a large obstacle in a middle.</summary>
  <br>
  <p align="center">
    <img src="gifs/BlockedDestination.gif" alt="BlockedDestination" width="100%">
  </p>
</details>

<details>
  <summary>BlockedDestinationWithBridge - similar to BlockedDestination but there is a bridge in a middle.</summary>
  <br>
  <p align="center">
    <img src="gifs/BlockedDestinationWithBridge.gif" alt="BlockedDestinationWithBridge" width="100%">
  </p>
</details>

<details>
  <summary>CentralPassage - agents distributed randomly in a circle tries to move to the corresponding position in the opposite side of the circle.</summary>
  <br>
  <p align="center">
    <img src="gifs/CentralPassage.gif" alt="CentralPassage" width="100%">
  </p>
</details>

<details>
  <summary>Circles - 3 layers of navmesh where each ring blocks navmesh areas completely.</summary>
  <br>
  <p align="center">
    <img src="gifs/Circles.gif" alt="Circles" width="100%">
  </p>
</details>

<details>
  <summary>RectangleSpawnersWithObstacles - two rectangular obstacles and agents moving around them.</summary>
  <br>
  <p align="center">
    <img src="gifs/RectangleSpawnersWithObstacles.gif" alt="RectangleSpawnersWithObstacles" width="100%">
  </p>
</details>

<details>
  <summary>RandomObstacles - similar to RandomDynamicObstacles but obstacles are static through simulation lifetime.</summary>
  <br>
  <p align="center">
    <img src="gifs/RandomObstacles.gif" alt="RandomObstacles" width="100%">
  </p>
</details>

<details>
  <summary>RandomRotatedObstacles - similar to RandomObstacles but obstacles randomly rotated.</summary>
  <br>
  <p align="center">
    <img src="gifs/RandomRotatedObstacles.gif" alt="RandomRotatedObstacles" width="100%">
  </p>
</details>

<details>
  <summary>Maze - procedurally generated maze where agents continuously solve long winding corridors to reach the sides and respawn.</summary>
  <br>
  <p align="center">
    <img src="gifs/Maze.gif" alt="Maze" width="100%">
  </p>
</details>

<details>
  <summary>LargeScaleBattlefield - four opposing armies navigating across an obstacle-filled battlefield with live scene scaling.</summary>
  <br>
  <p align="center">
    <img src="gifs/LargeScaleBattlefield.gif" alt="LargeScaleBattlefield" width="100%">
  </p>
</details>

## Demo Scene & Menu

Run the Godot project to open the interactive demo driven dynamically by `MainComponent` (`project/src/main_component.cpp`) with a two-sided menu layout and live FPS/stats HUD:

- **Left-hand panel**:
  - `Scale` slider (`0.1x` to `10.0x` live scene scaling with spatial particle splitting/merging)
  - Flat scene selector list featuring scenes such as `BlockedDestination`, `CentralPassage`, `RandomDynamicObstacles`, `Spiral`, `Maze`, `StreamingTerrainWindow`, and `LargeScaleBattlefield`
- **Right-hand panel**:
  - `Pause` / `Resume`, `Step 1 Frame`, and `Reset Scene`
  - `Speed` slider (`0.1x` to `10.0x` across discrete logarithmic steps)
  - `Control: Camera` / `Control: Agents` keyboard control mode toggle
  - `Solver` mode switcher (`Groups` default, `Flow`, `PBD`, `Damped`, `Legacy`)
  - `NavMesh` builder switcher (`Tiled` default, `FixedPoint`, `Legacy`)
  - `Show Paths` / `Hide Paths`, `Hide NavMesh` / `Show NavMesh`, and `Hide Obstacles` / `Show Obstacles` toggles
  - `FileSave` / `FileLoad` scene serialization

## Interactive Controls

- **Select agents**: Left-click or left-drag a selection box
- **Move selected agents**: Right-click (multiple selected agents arrange into a spread formation)
- **Camera pan**: Right-drag, middle-drag, or `WASD` / Arrow keys when in `Control: Camera` mode
- **Camera zoom**: Mouse scroll wheel (anchored to the cursor)
- **Agent & destination keyboard control**: Switch to `Control: Agents` in any scene (enabled by default in `ManualAgentController`) — Arrow keys move the selected/first agent, and `Shift+Arrows` or `WASD` move the manual target or selected agents' destinations (commands and pathfinding also update while paused)

## Headless Simulation & Cross-Engine Parity

Build and run the headless simulation and cross-engine parity suite (from `project/headless_simulation/`):

```bash
./build_headless_debug.sh && ./build_headless.sh
./run_headless_simulation.sh --config configs/all_scenes.json
python3 verify_parity.py --config configs/all_scenes.json
```

## AI Assistance

Portions of this repository (such as refactorings, performance optimizations, tests, and tooling) are developed with AI assistance. All contributions are reviewed and tested by the maintainer and remain licensed under the project's [MIT License](LICENSE).
