# Project Progress — Distributed Edge AI Autonomous Vehicle Navigation

**Repositories:**
* **Node 2 (Edge Navigation Server):** `C:\Users\hijbu\Desktop\Node2`
* **Node 1 (Vehicle Onboard AI):** `C:\Users\hijbu\Desktop\Node1`

---

## Latest Development (`git status` — Uncommitted Working Tree)

The current working tree adds critical map-rendering and graph-connectivity fixes on top of the last committed snapshot (`cd601c5` in Node 2 / `041a5a0` in Node 1):

1. **Healed 27 Broken `Town04` Road Endpoints ([`navigation/offline_router.py`](navigation/offline_router.py)):**
   * Diagnosed `27` `degree == 1` dead-end nodes in the `2.0 m` snapped `Town04` graph caused by road-to-junction endpoints straddling `2.0 m` rounding boundaries (e.g., `242.9` $\rightarrow$ `242.0` vs. `243.1` $\rightarrow$ `244.0`).
   * Added `_heal_broken_endpoints(graph, max_gap_m=3.0)` using spatial bucketing to bridge all `2.0 m` gaps without merging `4.0 m` parallel opposite lanes, eliminating unnecessary city-loop detours.
   * Increased `get_map_roads_payload(max_segments=20000)` so all `17,017` `Town04` road segments render solidly on `/dashboard` without visual gaps.
   * Synced `offline_router.py` to `Node1/navigation/offline_router.py`.
2. **Fixed Dashboard Map Rendering & UX ([`dashboard.html`](dashboard.html)):**
   * Fixed `getTransform()` missing `minY` (which caused `wy - t.minY` $\rightarrow$ `NaN` on canvas rendering).
   * Pre-loaded `Town04` road geometry at page load (`loadMapRoads("Town04").then(drawMap)`).
   * Renamed the **`Maneuver`** stat card label to **`Direction`**.
3. **Regression Tests Added ([`tests/test_physarum_solver.py`](tests/test_physarum_solver.py), [`tests/test_edge_server.py`](tests/test_edge_server.py)):**
   * Added `test_town04_broken_endpoints_healed` verifying `0` remaining `degree == 1` endpoints in `Town04`.
   * Added assertion for `minY` in `getTransform()`.

### Current Verification Status
* **Node 2 (`python -m unittest discover -s tests -v`):** `Ran 22 tests in 2.452s — OK`
* **Node 1 (`python -m unittest tests.test_edge_client tests.test_router_and_follower tests.test_live_demo_safety tests.test_model_navigation -v`):** `Ran 16 tests in 1.365s — OK`

---

## Project Iteration History (From `git log` & `git status`)

| Iteration | Date | Node 2 Commit | Node 1 Commit | Key Changes & Milestones |
| :--- | :--- | :--- | :--- | :--- |
| **1. Initial Extraction & Edge Setup** | 2026-11-27 | `726d77a` (`Initial Commit : standalone navigation systemm for CARLA`) | `98cd2c1` (PR #1: `.gitignore`, `frozen_reqs.txt`, `__pycache__` cleanup) | Extracted standalone CARLA navigation stack (`router.py`, `route_follower.py`, `gps_tracker.py`, `arrival_manager.py`, `config/*_roads_cache.json`). |
| **2. Distributed Edge Phase 1 & 2** | 2026-11-27 | `b477498` (`Phase 2`) | `b477498` / `631e629` | Built FastAPI `edge_server.py`, `schemas.py`, `OfflineCacheRouter` (single-map lazy loading), and Node 1 `EdgeNavClient` (60 ms timeout + local `RouteFollower` failsafe). |
| **3. Dynamic Destination & Mobile Dashboard** | 2026-11-29 | `813b4be` (`Dynamic desstination and mobile dahboard implementation`) | `631e629` (`Location selection and mobile web view implementation`) | Added `/dashboard` HTML5 Canvas UI, `/map_roads/{map_name}`, `/telemetry/latest`, and `POST /set_destination` for tap-anywhere road snapping & live rerouting. |
| **4. Documentation & Manuals** | 2026-11-29 – 2026-12-10 | `01798c4` (`Added README`) | `193c8e6` (`Added README`), `2617286` (PR #2), `5bdcee0` (PR #3: Scientific Report) | Added `README.md` for both nodes, user/technical manuals, and Scientific Report documentation. |
| **5. `Town04`-Only Configuration** | 2026-12-09 | `6ebfc10` (`Town 4 as default`) | `e1812a8` (`Town 4 as default`) | Set `Town04` as the default and sole supported map across Node 1 & Node 2; removed unused map caches. |
| **6. Arrival, Fixed Start & Confirmation Flow** | 2026-12-09 | `796083d` (`Stop Condition updation`) | `cb601f4` (`Stop Condition updation`) | Enforced fixed start (`spawn_points[0]`), `AWAITING_DESTINATION` hold until dashboard confirmation, removed random destination button, increased multi-lane `arrival_radius_m` to `5.0 m`, and added `hand_brake=True` lock on `ARRIVED`. |
| **7. Dynamic Physarum Solver (Slime Mold)** | 2026-12-10 | `4c8cd69` (`Slime Mold Algo implementation`) | `b5a0771` (`Slime Mold Algo implementation`) | Replaced `nx.shortest_path` with `DynamicPhysarumSolver` (macro-edge contraction, SciPy sparse Kirchhoff solver, warm-started conductivity memory, and `GET/POST/DELETE /obstacles` detouring). |
| **8. Traffic Rule Compliance** | 2026-12-10 | `c5fba20` (`Traffic Rules Implementation`) | `8c09436` (`Traffic Rules Implementation`) | Added red/yellow traffic light stopping, posted speed limit clamping (`max_speed_kmh`), 2-second stop-sign hold (`StopSignMonitor`), and heading-aligned origin lane snapping. |
| **9. Dashboard UI Redesign** | 2026-12-10 | `69e2131` (`Dashboard Customization`) | — | Redesigned `dashboard.html` with a minimalistic light paper palette, `tabular-nums`, and single-viewport sizing so the Confirm button fits without scrolling. |
| **10. Pure Pursuit & Coordinate Mirror Fix** | 2026-12-10 | `cd601c5` (`Map fix`) | `041a5a0` (`Map fix`) | Removed CARLA left-handed Y-axis mirroring in `dashboard.html` & `minimap.py`, switched `RouteFollower` to smooth Pure Pursuit lookahead steering, and defaulted `--edge-steer-mode` to `nav_only`. |
| **11. Broken Endpoint Healing & Canvas Fix** | 2026-12-11 *(working tree)* | *Uncommitted (`M offline_router.py`, `M dashboard.html`, `M tests/...`, `A progress.md`)* | *Uncommitted (`M navigation/offline_router.py`)* | Healed 27 `2.0 m` broken endpoints in `Town04`, increased `max_segments=20000`, fixed missing `minY` in `getTransform()`, and renamed `Maneuver` to `Direction`. |
