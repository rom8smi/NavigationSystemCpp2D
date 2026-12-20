# Coding Conventions & Portability Guidelines

## C++ Conventions

- Do not define file-local functions with `static` in `.cpp` and `.hpp` files. Declare helper methods as `static` in the corresponding `.hpp`.
- Do not cache local references such as `const vector<Value> &values = system.values;`. Access array elements directly.
- Use `Definition` instead of the abbreviation `Def` in type and variable names.
- Store each `struct` in its own header file. Do not define multiple structs in one header.
- Do not initialize data members in headers. Initialize them in constructors or `start()`.
- Use full names instead of abbreviations, for example `notification_type` instead of `notif_type`.
- Compare vector sizes directly instead of using `.empty()`, for example `values.size() == 0` or `values.size() > 0`.
- Prefer nested `if` statements over `continue` statements.
- Do not use multiple conditions in a `for` loop declaration. Move additional checks inside the loop.
- Use consistent namings such as `dialog` instead of both `dialog` and `dialogue`.
- Cache collection counts before loops instead of repeatedly calling `.size()` in loop conditions.
- Use `MathUtils` functions for `sqrt`, `sin`, `cos`, `pow`, `atan2`, `fmod`, `abs`, `floor`, `round_to_int`, etc. instead of calling `std::` directly outside `MathUtils`.
- Do not use `private:` for variables in `.hpp` files.
- Do not use default arguments in functions (use explicit parameters or matching overloads).
- Do not use forward declarations so circular dependencies are not introduced.
- No inheritance in this project; all structs must remain linear.
- Do not use raw pointers; pass values or references (`&` / `const &`) instead (e.g., `array<T, N> &` or `vector<T> &` instead of `T *`).

## Infinite-Loop Prevention

- Never introduce unbounded `while`, `do ... while`, or `while (true)` loops unless termination is trivially guaranteed by a single monotonic index strictly advancing toward a fixed bound every iteration.
- Every `while` or `do ... while` loop traversing graphs, heaps, trees, linked lists, spatial hash chains, mesh/geometry structures, or convergence/search steps must track an explicit iteration counter capped by a relaxed, problem-size-derived upper bound (e.g., `agents_count`, `nodes_count * 4 + 64`, `halfedges_count * 4 + 64`) and break/return early with a `Debug::log` warning if exceeded.
- Never double or square signed `int` values in loop conditions (e.g., `target_buckets *= 2` or `grid_cols * grid_cols < count`) without an explicit upper cap to prevent signed integer overflow from causing an infinite loop.
- Explicitly bound fixed-size traversal stacks and recursion depth (e.g., cap tree build depth to match stack capacity and check `stack_size < capacity` before pushing).

## Code Hygiene & Simplicity

- **Reuse before duplicating:** Extract shared helpers for non-trivial logic reused across multiple files, solvers, or UI components instead of copy-pasting blocks.
- **No dead code or generated artifacts:** Remove unused structs, fields, methods, debug scaffolding, and obsolete files rather than leaving them unreferenced or commented out; never commit generated logs or benchmark outputs (`debug.log`, `*.dat`).
- **Avoid overengineering:** Favor flat, straightforward code and direct data structures over speculative abstractions, redundant scratch buffers, or extra indirection layers that do not address a concrete need.
- **Strict isolation of profiling & measurements (exception to deduplication):** Production systems must remain completely free of profiling hooks, timing flags (such as `collect_profile_timings`), `ProfileTimer` calls, `*ProfileTimings` members, and debug-wrapper dispatch checks (`use_debug_*`)—not even inexpensive boolean checks. Profiling is an explicit exception to the code-duplication rule: place all profiling traces, timing structs, sampling cadence, and file I/O exclusively inside `Debug*` (or `VisualTesting*`) systems, copying the necessary orchestration/update/build sections there to call the actual production systems and helpers.

## Copy-Paste Portability with `NavigationSystemUnityCs2D`

- Keep `core/src/rts/navigation/` 100% engine-agnostic (zero `<godot_cpp/...>` includes).
- Keep shared navigation demo scenes, controls, and menu in `demo/src/rts/navigation_demo/` referencing host-local `rts/ui/`, `rts/godot_wrapper/`, `rts/input/`, `rts/rendering/`, and `rts/scene/` headers so both `NavigationSystemCpp2D` and downstream hosts (e.g., `TalesOfEightrivers`) compile the exact same demo code directly from the submodule.
- Maintain a 1-to-1 file, method, parameter order, and control-flow structure with `NavigationSystemUnityCs2D` so changes can be ported between C++ and C# with minimal mechanical edits.
- Never rely on mutating caller `Float2` arguments via non-const reference (`Float2 &`), because `Float2` is a value `struct` in C#. Use value or `const Float2 &` parameters when mutation is not intended.
- Keep `Random` seed state 64-bit (`uint64_t`) for identical cross-platform PRNG output.

## Licensing & Attribution

- Preserve all `// Based on https://...` and `// Ported and based on https://...` attribution comments above adapted methods.
- Update `ThirdPartyNotices.md` whenever any third-party code or library is added, replaced, or removed.

## Build & Verification Commands

- **Godot GDExtension macOS debug build** (from `project/`):
  `scons platform=macos target=template_debug debug_symbols=yes -j8`
- **Headless simulation builds** (from `project/headless_simulation/`):
  `./build_headless_debug.sh` and `./build_headless.sh`
- **Run all headless scenes**:
  `./run_headless_simulation.sh --config configs/all_scenes.json`
