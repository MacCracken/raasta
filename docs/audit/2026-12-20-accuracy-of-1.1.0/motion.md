# raasta 1.1.0 audit: steering, agents, RVO/ORCA, crowd, formation, blend, bridge, debug draw, soorat, logging

> Read-only audit of Rust 1.1.0's text, 2026-12-20, for the [port plan](../../development/raasta-port-plan.md) §3.3. No Rust was
> compiled or run: "Rust" means a Python or C transcription of the text. The probes named here were scratch programs and are not
> kept; M0's truth gate writes them again. Rates describe the audit's own random scenes, not a consumer's maps.

Read-only. No Rust was run. "Rust's value" below always means **a model of the Rust text**, not the crate:

| Probe (in `audit/steer/`) | Models | Truth |
|---|---|---|
| `rvo_core.h`, `rvo.h` | `rvo.rs` and the glam 0.29.3 operations it calls, in the text's operation order; C `float`, `-O2 -ffp-contract=off`, SSE. Also the same text in `double` ("same-form f64") | LP: KKT candidate enumeration in `__float128` (preferred, disc, line, line-line, line-circle; and all 2- and 3-way ties for the infeasible case). Half-plane: the RVO2 definition in `__float128` |
| `acc.h` | the form proposed below, in `double` | the same |
| `lpcases lprand over worst sim orca order last tau` (.c) | drivers | — |
| `steer.py st.py agent.py misc.py` | the other files, numpy `float32`, text order | exact rationals or binary64 of the definition |
| `verify.py` | the proposed ray form against the tests that pin S6; pi/4 under D1 | — |
| `d1.py` | the plan's D1 (f32 records, f64 evaluation, one rounding on store) | — |

glibc/numpy `sinf`/`cosf` stand in for Rust's `f32::sin/cos`. "D1" = the decision of that name in `docs/development/raasta-port-plan.md`.

---

## 1. Conflicts

### Confirmed, and D1's f64 evaluation alone does NOT repair them

**S1. [`src/rvo.rs:241-247`] `rvo.rs` `linear_program1`, `RVO_EPSILON = 1e-5`, the parallel test: near-parallel constraints in the SAME direction are called infeasible, and the agent is thrown to full speed.** Confidence: high.
- Documented: "Finds the velocity closest to `preferred` that satisfies all half-plane constraints and has magnitude ≤ `max_speed`."
- When `|denominator| <= 1e-5` and `numerator < 0` the line returns `false`. For two almost identical planes that are both satisfiable, LP3 then skips the other one as "same direction", so it maximises along the normal with nothing to stop it.
- Input: planes `p=(0,0) n=(0,1)` and `p=(1,-1e-6) n=(5e-6,1)`, preferred `(-1,-1)`, max 2.
  - Rust: **(0.00001, 2.0)**. Same-form f64: the same. Truth: **(-0.999995, 0.000009)**. Error 2.24 m/s.
  - The same two planes in the other order give the right answer.
- RVO2 has the same test, so it has this defect too: "faithful to RVO2" and "accurate" part here.

**S2. [`src/rvo.rs:215-271, 318-362`] `rvo.rs` `linear_program3` + `linear_program1`: the fallback is not the least violation, for near-parallel sets.** Confidence: high.
- Documented: "returns the velocity within `max_speed` that minimizes the maximum constraint violation".
- Input (n=3, max 2, preferred (1.85089421, 1.54508984)):
  `p=(-0.402561635,0.371823698) n=(0.999766529,0.0216070451)`; `p=(-0.293127686,0.346087962) n=(0.999766648,0.0216024686)`; `p=(-0.598035812,-0.0261526871) n=(-0.99976635,-0.0216149148)`.
  - Rust, and same-form f64: (1.53535, 1.28168), max violation **2.161**. Truth: (-0.39977, -1.95964), max violation **0.1564**.
- Random sets, 20,000 each, 2 to 8 planes, max 2, excess of the max violation over the optimum on infeasible sets:

| normals | f32 max (count > 1e-3) | same-form f64 | proposed f64 |
|---|---|---|---|
| uniform | 0.264 (1 of 3,974) | 2.7e-8 | 6.3e-16 |
| 60 % within 1e-4 rad of one axis, either way | 27.8 (509 of 4,216) | **1.82 (26)** | 7.4e-16 |
| 60 % within 1e-2 rad of one axis, either way | 1.38 (10 of 4,210) | 1.4e-6 | 6.8e-16 |

**Accurate form for S1, S2, S3, S4** (implemented in `acc.h`, measured above; feasible error at most 1.1e-12 in every run):
1. Hold a plane as `(n, c)` with `n` normalised and `c = p·n`.
2. LP1: base point `c·n`; discriminant `(R - c)(R + c)`, not `dot² + R² - |p|²`; bound `t = (c_j - n_j·base) / (d·n_j)`, treated as parallel only when the denominator is exactly 0.
3. LP3: the bisector of planes i and j is `n = (n_j - n_i)/|·|`, `c = (c_j - c_i)/|·|`. No intersection point, no determinant, no epsilon.

**S3. [`src/rvo.rs:318-362`] Non-unique least violation: an agent squeezed symmetrically bolts sideways, the side set by list order.** `rvo.rs` LP3. Confidence: high on the numbers; the repair is a choice.
- Still agent at the origin, preferred 0, max 2, r 0.5; neighbours at (0, ±0.9) moving in at 1 m/s; tau 2, dt 0.05.
- Rust: **(2, 0)**; with the two neighbours listed the other way round, **(-2, 0)**. The minimum max-violation is 1.5, and standing still also has exactly 1.5.
- The documentation's "minimizes" holds, so this is an under-specified answer, not a wrong one. LP3 ignores `preferred` altogether.
- Proposed: among minimisers, the closest to `preferred`. That is unique, so order-free. It needs a last step: LP2 over the planes shifted by the optimal violation (with a small outward slack). Not prototyped; `acc.h` still returns an end point here.

**S4. [`src/rvo.rs:167-172, 335-341`] `rvo.rs` `solve_velocity`: zero normals.** Confidence: high; low severity (user input only).
- A plane with a zero normal has violation 0 everywhere, but in LP3 it goes down the "opposite direction" branch and caps the answer.
- Planes `p=(0,0) n=(0,0)` and `p=(0,6) n=(0,1)`, preferred 0, max 5. Rust **(4, 3)**, violation 3. Truth **(0, 5)**, violation 1. Drop the zero plane and Rust gives (0, 5).
- Proposed: skip planes whose normal is zero or not finite.

**S5. [`src/agent.rs:126 (and rvo.rs:658)`] `agent.rs` `Agent::update`, `self.position += self.velocity * dt`: the agent stops short for ever, and time drifts.** Confidence: high. **D1 does not repair this**, because the position is still an f32 record.
- `Arrive` slows in proportion to distance, so steps shrink below half an ulp of the position before the arrival threshold is reached.
- Agent from x-10 to x, max_speed 1, slow_radius 10, threshold 0.1, dt 1/60:

| target x | f32 | f64 evaluation, f32 store (D1) | D1 + carried residual | f64 state |
|---|---|---|---|---|
| 100 | finishes, 2,762 updates | 2,762 | 2,762 | 2,762 |
| 1,000 | 2,765 | 2,765 | 2,762 | 2,762 |
| 10,000 | **stuck 0.293 m short** | **stuck 0.292 m short** | 2,762 | 2,762 |
| 100,000 | **stuck 2.34 m short** | **stuck 2.34 m short** | 2,762 | 2,762 |

- `has_path()` then stays true for ever. At max 5, slow 5, x=10,000, dt 1/60 it does finish; the failure needs `(d·max/slow)·dt < ulp(x)/2` with `d > threshold`.
- Plain drift, same cause: 1 m/s for an hour at dt 1/60 gives **3597.21** against 3600.0002. The same statement is in `RvoSimulation::step`.
- Proposed: keep the stepped position in f64, or carry the rounding residual, as private state beside the f32 field. `position` is a public mutable field, so a caller's write must reset the residual (compare the field with the value last stored). Decision for the maintainer: 1.x JSON has nowhere to put it.

**S6. [`src/steer.rs:258-316`] `steer.rs` `avoid_obstacles`: not a ray cast.** Confidence: high.
Documented: "Casts a ray from `position` along `velocity` up to `look_ahead`. If any obstacle intersects that ray, returns a lateral steering force that pushes the agent away from the nearest one. … stronger for closer obstacles". The code tests a box and measures to centres. Velocity (1,0), look-ahead 10, max 5:

| Obstacles | Exact: ray enters at | Rust | |
|---|---|---|---|
| c(-0.9, 0.9) r 1, behind and to the side, no contact | never (the disc is 1.27 m away) | (0, **-5**), full force | false positive |
| c(10.5, 0) r 1 | 9.5 | (0, **0**) | a hit inside the range, no force |
| c(8,-1) r 6 and c(5,0.3) r 0.5 | 2.08 and 4.6 | (0, **-2.5**): reacts to the far one, and turns towards the near one | wrong nearest |

- Proposed: entry `t = f - sqrt((r-|l|)(r+|l|))`, hit when the exit `f + sqrt(..) >= 0` and `t <= look_ahead`; `t` clamped to 0 when inside; nearest by `t`; urgency `1 - t/look_ahead` (drop the `+ EPSILON`, define look_ahead <= 0).
- This changes force sizes everywhere (a hit is nearer than its centre), so it needs a register row. The tests pin only signs, zero and ordering. Modelled with the ray form (`verify.py`), the cases of `avoid_*` hold, and `agent_avoids_obstacle` ends at x = 19.5 (it needs > 5).

**S7. [`src/steer.rs:187-210`] `steer.rs` `separation`: "Closer neighbors produce stronger repulsion" is false for the result.** Confidence: high.
- The sum is normalised to `max_force`, so one neighbour at 0.1, 1 or 4.9 m (radius 5, max 10) gives **|F| = 10, 10, 10**. The 1/d weight only affects direction among several.
- Also, a neighbour at exactly the agent's position is ignored: zero force at zero distance.
- Proposed: the maintainer chooses. (a) Keep the size and correct the sentence, or (b) scale by nearness. Under D4 "misses what its documentation promises" points to (b), but no document gives the formula, so (b) is invention. I suggest (a).

**S8. [`src/steer.rs:133-148`] `steer.rs` `evade`: steers at the threat, or freezes.** Confidence: high on the numbers; whether to repair is a decision.
- It flees the predicted point. When the prediction passes the agent, "away" is towards the threat. Agent at 0, max 5, threat at (5,0):
  - threat velocity (-5,0): the predicted point is the agent: **(0, 0)**.
  - threat velocity (-10,0): **(+5, 0)**, straight at it.
- The text does what its one-line doc says ("flee from a moving target's predicted future position"), so this is not a broken promise but a broken purpose. D4 says "first-order pursuit: ported as it is".
- Possible form: cap the prediction at the time of closest approach `-d·v/|v|²`, and flee the present position when the predicted point coincides with the agent.

**S9. [`src/blend.rs:41`] `blend.rs` `blend_weighted`: small, negative and huge weights.** Confidence: high.
- Documented: "Returns zero velocity if inputs are empty or all weights are zero"; weights "are relative". The code tests `weight_sum < 1.19e-7`.
  - one input (3,4), weight 1e-8: **(0,0)**; truth (3,4).
  - (4,0) at 0.001 and (0,4) at -0.002: **(0,0)**; the weighted mean is (-4, 8).
  - weights 3e38 twice: **(NaN, NaN)** in f32 (f64 evaluation repairs this one).
- The doc also says "the sum is clamped", but the code divides by the total weight first; the tests pin the mean.
- Proposed: zero only when the total is exactly 0; document what a negative weight means, or refuse it.

**S10. [`src/blend.rs:103-108`] `blend.rs` `blend_priority`: the threshold is compared after the clamp.** Confidence: high.
- "The highest-priority group whose weighted blend exceeds `threshold` speed". With threshold = max_speed = 3, priority 0 holding (9,1) clamps to speed 3, `3 > 3` fails, and the lowest priority wins. With any threshold >= max_speed the top group never reliably wins; at equality the last bit decides (over 5,000 blends with max 3 the clamped speed was above 3 in 1,183).
- Proposed: compare the unclamped blend, then clamp.

**S11. Absolute thresholds and squared lengths on directions.** Confidence: high; severity low except where noted.

| Where | Input | Rust | Truth |
|---|---|---|---|
| `formation.rs` `update_leader` | forward (0, 1e-8) | (1, 0), 90° off | (0, 1) |
| same | forward (0, 2e19) | **(0, 0)**: every slot falls on the leader | (0, 1) |
| `steer.rs` seek/flee/arrive, and 3D | target 2e19 away | (0,0) | full speed |
| same | target 1e-7 away, near the origin | (0,0) | full speed |
| `rvo.rs` `linear_program2` | preferred (1e20, 0), max 2 | **(0,0)** | (2, 0) |
| `bridge.rs` `flee_point_to_repulsion` | d 2e19, range 1e20 | 0 | 0.8 |

f64 evaluation of f32 inputs repairs every overflow row. The small-length rows need a decision: for a direction, test `== 0`; for "at the target", keep 1.19e-7.

**S12. [`src/crowd.rs:133-138`] `crowd.rs` `density_cell`: cells saturate at i32.** Confidence: high; low severity.
- `density_cell_size` 0 is clamped to 1.19e-7; agents at x = 1,000 and x = 5,000 both land in cell 2147483647 and count as one crowd of 2. At cell 0.001 the same happens past x = 2.1e6.
- `rvo.rs`'s hash saturates in the same way, harmlessly, since it checks the distance afterwards.
- Proposed: i64 cell keys.
- Negative `max_density` (not validated): damping = max/local is negative, so agents **walk backwards** (-1 with one agent: factor -1). Define `max_density <= 0` as a full stop, or refuse it.

**S13. [`src/rvo.rs:63, 608`] `rvo.rs` `time_horizon` <= 0 means an infinite horizon.** Confidence: high; low severity.
- tau = 0 makes `inv_tau` infinite, w infinite or NaN, and both tests fail through to the cone legs. A and B 40 m apart, closing at 2 m/s, preferred (1, 0.3): tau 1e-6 to 2 gives (1, 0.3); tau **0 and -1** give **(0.992, -0.0248)**, the same as tau = infinity.
- `RvoSimulation::new(0)` also has neighbour distance 0, so it avoids nothing. Proposed: define tau <= 0 (no look-ahead, or refuse).

**S14. [`src/rvo.rs:63-66`] `rvo.rs` `compute_orca_half_plane` on coincident agents with equal velocities.** Confidence: high.
- The private helper requires the pair to pass opposite tie-breaks; the public function always passes +1, so `f(a,b)` and `f(b,a)` both return n = (1,0): both agents are pushed the same way and never separate. `step` is right.
- It cannot be solved without an identity for each agent. Document it, or add a tie-break parameter.

**S15. [`src/rvo.rs:637`] `rvo.rs` `step`: an agent whose position is NaN is a ghost obstacle.** Confidence: high.
- Its hash cell is (0,0); `NaN > nd²` is false, so it is not skipped; the overlap branch then gives a finite plane. Agent at (1,1) wanting (1,0), dt 0.05: forced to **(2, 0)** or **(-2, 0)** by index order.
- A NaN `preferred_velocity` returns NaN and destroys the position. Proposed: skip neighbours that are not finite; treat a preferred velocity that is not finite as 0. Register row.

**S17. [`src/rvo.rs:159-175`] `rvo.rs` `solve_velocity`: normals within 1e-4 of unit are used as they are**, though documented "normalizes any that are not". n=(1.00004,0), p=(3,0), preferred (0,100), max 5: speed **5.000128**. f64 does not help; normalising always does. And one non-unit plane re-normalises all of them, so it changes the bits of the others.

### Confirmed in f32, repaired by f64 evaluation as D1 proposes (keep the stated threshold)

**S16. [`src/rvo.rs:226, 341`] `rvo.rs`: speed far past `max_speed`.** Documented: "has magnitude ≤ `max_speed`". Confidence: high. **This is the worst f32 result in these files.**
- LP3's intersection point lies about `gap/angle` away; `dot² + R² - |p|²` then cancels to a positive remainder, which becomes the half-chord.
- Two planes: `p=(0,0.06) n=(0,1)`, `p=(0,-0.06) n=(-1.1e-5,-1)`, preferred (0.5,0), max 2: **v = (-2.828, 0)**, 41 % over.
- Three planes, preferred (-2.13265014,-2.39644384), max 2: `p=(0.17344138,0.585950971) n=(-0.256269336,0.966605425)`; `p=(0.82062155,-1.24039757) n=(-0.256302148,0.966596723)`; `p=(0.403442293,-0.46978268) n=(0.256258339,-0.966608346)`: **v = (-53.5, -14.2)**; truth (-1.929, -0.530).
- It is reached inside `step`: 200 agents crushing to a centre (max 2, tau 2, neighbour distance 3, dt 1/60, 200 steps) exceeded the limit by **0.534 m/s**; 200 random overlapping agents by 0.024.
- Same-form f64, 400,000 adversarial sets: at most 1.1e-6 over. The S2 form has no such cancellation.
- Related: `solve_velocity([p=(1e4,0.5) n=(0,1)], (0.8,0), 1)` gives **(0, 0.5)**; truth (0.8, 0.5).

**S18. [`src/steer.rs:215-227`] `steer.rs` `alignment`: full force in a flock already aligned.** Confidence: high.
- `sum/n - velocity` leaves an ulp, over the 1.19e-7 test, and normalising makes it `max_force`. Velocity (5.3,0), 7 neighbours all (5.3,0), max 5: **(-5, 0)**; truth 0. Random velocities within ±10, 3 to 19 equal neighbours: full force in **3,417 of 5,000**.
- In f64 with 1.19e-7 kept: 0 of 5,000. **In f64 with `f64::EPSILON`: 3,204 of 5,000.** So the port must not "translate" `f32::EPSILON` to the f64 one.
- Better: sum the differences `v_j - v`; equal velocities then give exactly 0.

**S19. [`src/steer.rs:203-206`] `steer.rs` `separation`: rounding blown up to full force.** Neighbours at exactly ±a, ±b, ±c: force 10 of 10 in 49 of 20,000 (truth 0). f64 with 1.19e-7 kept: 0 of 20,000.

**S20. [`src/steer.rs:238, 174-178`] `steer.rs` `cohesion`, `wander`: the answer depends on where the map lies.** Confidence: high.
- `cohesion`, 50 neighbours within 3 m: heading wrong by up to 0.15° at 1e3, **3.9° at 1e4, 30° at 1e5**. Accurate: the mean of `neighbour - position`.
- `wander` adds `position` and `seek` subtracts it again. True heading 9.4590°: 9.866° at 1e6, 0° at 1e7, **zero output at 1e8**. Accurate: `forward·distance + displacement`, position unused. `pursuit` and `evade` have the same shape (by reading, not measured): use `to_target + v·T`.

**S21. [`src/formation.rs:144, 165; integration/soorat.rs:78`] Small ones.**
- `formation.rs` `Circle`: slot 2 at radius 1,000 is (-1000, -8.74e-5), and the worst of slots 1 to 8 is 3.5e-4 off. Evaluate `cos(2*pi*x)` with the quadrant reduced exactly from the van der Corput bits. `TAU` must be the f64 constant under D1.
- `formation.rs` `van_der_corput(2^25-1)` is **1.0**, outside its documented [0, 1). f64 and a single rounding repair it.
- `formation.rs` `Wedge` at angle f32(pi/2), rank 10, spacing 2: y = 8.7e-7, not 0. Inside the input's own spread; not a conflict.
- `soorat.rs` `PathVisualization` cumulative cost: 100,000 steps of 0.1 give 9998.56 against 10000.0; 2,000 diagonals are 0.0204 off. Keep the running sum in f64 and round each stored cost.

### Looked at, and not conflicts
- **`pursuit`** is first-order and says so. Target (10,0) at (0,4), max 5: heading 38.66°, the exact intercept 53.13°; re-aimed each tick it catches in 3.78 s against 3.33. Port as is (D4).
- **Near tangency** (`dist_sq - combined_radius_sq`): f32 angle error 2.2e-7 rad at d = R(1+1e-2), 3.4e-5 at 1e-6. The inputs' own half ulps move the exact answer about 2e-5 there. Same-form f64: 2.5e-17. No factored form needed.
- **Overlap or not** at d = R: radii 0.1+0.2 with d = 0.3 takes the overlap branch, where exact f32 inputs are apart by 7.5e-9; normal 0.24 rad off. Ill-conditioned; f64 evaluation decides it exactly.
- **`w_len > EPSILON`** in the overlap branch: the true direction is arbitrary there.
- **Exact head-on** pairs stop at contact and never pass (A 2.5, B 3.5 after 600 steps). ORCA's own deadlock, correct by its definition.
- **`slope_to_speed_scale`**: f32(pi/4) is 1.25e-6° above 45°, but its f32 arithmetic says exactly 45, scale 0.25. **Under D1, f64 evaluation of that f32 gives 45.00000125 and returns 0.0.** Compare `|slope| > f32(pi/4)` instead. (Bridges are held, D19.)

---

## 2. Order dependence

| Where | What the result depends on | Seen in | Specify |
|---|---|---|---|
| `RvoSimulation::step`, constraint order | neighbour list: cells by y, then x, ascending; agent index within a cell. **`HashMap` iteration is never used for results** (only in `clear`), so 1.1.0 is deterministic | velocities. Feasible optimum is unique: order moves ulps only. S1, S2, S3: whole velocities. Reversing 20,000 dense lists (3 to 7 neighbours): differs in 6,574, by > 1e-3 in 58, max **2.99 m/s**. Proposed form: max 7.5e-15 | port this order exactly, and write it down. Cell size = `neighbor_dist`, so the order also depends on where cell edges fall; sorting by index would remove that (a change, register row) |
| `step`, coincident pair | index: lower goes +x, higher goes -x | positions | keep |
| `step`, update order | none: all new velocities come from the old state, then all move | — | keep two passes |
| LP2/LP3 | first violated line starts LP3; end point chosen by `opt·dir > 0`, else left | S3 | closest to `preferred`, or keep and state it |
| ORCA leg choice | `perp_dot > 0` left, **tie goes right**, so both agents of a head-on pair pass on the same side | velocities | keep |
| `avoid_obstacles` | nearest by forward projection, then squared distance, then **first in the slice**. c(3,±0.5) r 1: -3.5 or **+3.5** by order | force sign | keep "first in the slice", or prefer the smaller offset; state it |
| same, obstacle dead ahead | `lateral_dot >= 0`, also -0.0, turns right | force | keep |
| `separation`, `alignment`, `cohesion`, `blend_weighted` | f32 summation order. Reversing 5 random inputs changes bits in 3,925 of 5,000 `blend_weighted` calls; (1e8, 1, -1e8) gives 0 or 1/3 | ulps, or S18, S19 | f64, in slice order, one rounding |
| `blend_priority` | `sort_by_key`, **stable**: equal priorities keep input order | ulps | a stable sort (insertion) |
| `PathFollower::steer` | skips waypoints in path order while `distance < threshold` | index | keep |
| `CrowdSimulation` density map | counts only; iteration order has no effect | — | any map; i64 keys |
| `HpaOverlay.connections` | order of `clusters.entrances()`, first occurrence; the `HashSet` is membership only | `Vec` order | keep; `(min, max)` index pairs |
| `HpaOverlay.clusters` | row-major, cy then cx | `Vec` order | keep |
| `DebugDraw` | polygon order, edge i to i+1, then the centroid; grids by y then x; corners (-,-) (+,-) (+,+) (-,+) | `Vec` order | keep |

---

## 3. Surface

Serde: every derive is the plain one. No `skip`, `default`, `try_from`, `with` or rename in these files, so **nothing is validated on read**: `Formation.leader_forward` may be non-unit, `PathFollower.current` may be past the end (handled: finished), radii may be negative. Private fields are in the JSON. Enums are externally tagged: `{"Seek":{"target":[x,y]}}`; glam's `Vec2` is an array. `EmptyMesh` is a bare string.
S = Serialize + Deserialize, E = PartialEq, C = Copy, D = Default. All are Debug + Clone.

**rvo** — holds scratch
- `HalfPlane { point: Vec2, normal: Vec2 }` S C
- `RvoAgent { position, velocity, preferred_velocity: Vec2, radius, max_speed: f32 }` S C. `new(position, radius, max_speed)`: zero velocities
- `RvoSimulation` **no serde**, private fields: agents, time_horizon, neighbor_dist, spatial_hash, soa (8 arrays), new_velocities, constraint_buf, neighbor_buf, lp_scratch
  - `new(time_horizon)` (neighbor_dist = 20·tau); `with_neighbor_dist(time_horizon, neighbor_dist)`
  - `add_agent(&mut self, RvoAgent) -> usize`; `agent_count(&self) -> usize`
  - `agent(&self, usize) -> &RvoAgent`; `agent_mut(&mut self, usize) -> &mut RvoAgent`; `set_preferred_velocity(&mut self, usize, Vec2)`: these three **panic** past the end
  - `step(&mut self, dt: f32)`. There is no way to remove an agent
- `compute_orca_half_plane(a: &RvoAgent, b: &RvoAgent, time_horizon: f32) -> HalfPlane`
- `solve_velocity(constraints: &[HalfPlane], preferred: Vec2, max_speed: f32) -> Vec2`

**crowd** — `CrowdSimulation` no serde; private rvo, density_cell_size, max_density, density_cache, saved_preferred
- `new(time_horizon, density_cell_size, max_density)`; `add_agent`, `agent_count`, `agent`, `agent_mut`, `set_preferred_velocity` as above; `step(&mut self, dt)`; `density_at(&self, Vec2) -> f32`

**steer**
- `Obstacle { center: Vec2, radius: f32 }` S E C
- `SteerBehavior` (non_exhaustive) `Seek { target } | Flee { target } | Arrive { target, slow_radius }` S E C
- `SteerOutput { velocity: Vec2 }` S C D: `new(vx, vy)`, `from_vec2(Vec2)`, `speed() -> f32`
- `compute_steer(&SteerBehavior, position, max_speed)`, `pursuit` and `evade(position, target_pos, target_vel, max_speed)`, `wander(position, velocity, max_speed, wander_distance, wander_radius, wander_angle)`, `separation(position, &[Vec2], radius, max_force)`, `alignment(velocity, &[Vec2], max_force)`, `cohesion(position, &[Vec2], max_speed)`, `avoid_obstacles(position, velocity, &[Obstacle], look_ahead, max_force)`: all `-> SteerOutput`

**steer3d** — `SteerBehavior3D` S E C and `SteerOutput3D { velocity: Vec3 }` S C D (`new`, `from_vec3`, `speed`); `compute_steer_3d(&SteerBehavior3D, Vec3, f32) -> SteerOutput3D`

**follow** — `PathFollower` S, private waypoints, current, arrival_threshold, slow_radius
- `new(Vec<Vec2>, arrival_threshold, slow_radius)`, `is_finished`, `current_target -> Option<Vec2>`, `current_index`, `waypoint_count`, `reset`, `steer(&mut self, position, max_speed) -> SteerOutput`

**agent** — `Agent { pub position, velocity: Vec2, max_speed, max_force: f32; follower: Option<PathFollower> (private) }` S
- `new(position, max_speed, max_force)`, `set_path(PathFollower)`, `clear_path`, `has_path`, `follower -> Option<&PathFollower>`, `update(&mut self, dt, &[Obstacle]) -> SteerOutput`

**formation** — `FormationShape` (non_exhaustive) `Line { spacing } | Wedge { spacing, angle } | Circle { radius } | Grid { spacing, columns: usize } | Custom { offsets: Vec<Vec2> }` S; `Formation` S, private shape, leader_position, leader_forward
- `new(shape)` (leader at 0 facing +x), `update_leader(position, forward)`, `slot_position(usize) -> Vec2`, `slot_count(usize) -> usize` (identity), `steer_to_slot(agent_position, slot_index, max_speed) -> SteerOutput`, `leader_position`, `leader_forward`

**blend** — `WeightedSteer { output: SteerOutput, weight: f32 }` S C; `PrioritizedSteer { output, priority: u32, weight: f32 }` S C
- `blend_weighted(&[WeightedSteer], max_speed)`, `blend_priority(&[PrioritizedSteer], max_speed, threshold)`, both `-> SteerOutput`

**debug_draw** — `DebugLine { start, end: Vec2, color: [f32;4] }` S C; `DebugPoint { position, color }` S C; `DebugDraw { lines: Vec<_>, points: Vec<_> }` S D
- `new`, `clear`, `draw_navmesh(&NavMesh, color)`, `draw_path(&[Vec2], color)`, `draw_grid_path(&NavGrid, &[GridPos], color)`, `draw_flow_field(&NavGrid, &[(i32,i32)], color)`, `draw_grid_walkability(&NavGrid, walkable_color, blocked_color)`

**error** — `NavError` (non_exhaustive) S E. Display:
- `GridOverflow { width, height: usize }`: `grid dimensions overflow: {width} x {height}`
- `EmptyMesh`: `operation requires a non-empty mesh`
- `InvalidCellSize { value: f32 }`: `invalid cell size: {value} (must be positive)`. Rust prints -1.0 as `-1`, not `-1.0`: shortest digits, no exponent

**bridge** (held by D19). Primitives in, so no dependency on the siblings:

| Function | For | Computes |
|---|---|---|
| `collider_to_obstacle([f32;3], radius) -> Obstacle` | impetus | centre (x, z) |
| `velocity_3d_to_2d([f32;3]) -> Vec2` | impetus | (vx, vz) |
| `group_target_to_destination([f32;3]) -> Vec2` | jantu | (x, z) |
| `flee_point_to_repulsion(flee_from, agent_pos, max_range) -> (Vec2, f32)` | jantu | (x, z) of the point; `clamp(1 - d/range, 0, 1)` with d in XZ; 0 if range <= 0 or NaN |
| `wind_to_movement_cost([f32;2], [f32;2]) -> f32` | pavan | `clamp(1 - w·d/10, 0.5, 2)`. The cap of 2 is in no doc comment; the direction is not normalised |
| `slope_to_speed_scale(rad) -> f32` | (terrain) | 0 above 45°, else `clamp(1 - deg/60, 0.1, 1)`; 0.1 is unreachable (0.25 at 45°) |

**integration/soorat** (`soorat-compat`), plain data, all S E:
- `NavMeshWireframe { edges: Vec<([f32;3],[f32;3])>, poly_count }`: `from_navmesh(&NavMesh)`, y = 0. A shared edge appears twice
- `PathVisualization { waypoints: Vec<[f32;3]>, costs: Vec<f32>, total_cost }`: `from_path_result(&PathResult)`. Costs are cumulative Euclidean length, not terrain cost; empty in, empty out
- `FlowFieldVisualization { directions: Vec<[f32;2]>, dimensions: [usize;2], cell_size, origin }`: `from_flow_field(&[(i32,i32)], &NavGrid)`. Uses `hypot`; origin always [0,0]
- `CrowdVisualization { positions: Vec<[f32;3]>, velocities: Vec<[f32;2]>, radii }`: `from_crowd(&CrowdSimulation)`
- `HpaOverlay { clusters: Vec<[f32;4]>, connections: Vec<(usize,usize)> }`: `from_clusters(&GridClusters, &NavGrid)`, rectangles `[min_x, min_z, max_x, max_z]` out to the cell edges

---

## 4. Notes for the porter

**Constants.** `f32::EPSILON` = 1.1920929e-7 is used everywhere as an absolute "zero length" or "zero speed". `RVO_EPSILON` 1e-5. Unit test on normals `|n²-1| <= 1e-4`. Overlap time `max(0.001, tau/2)` in the public function, and in `step` when `dt <= EPSILON`. Default neighbour distance 20·tau. Formation slow radius `max_speed/2`. Agent look-ahead `2·max_speed`. Arrow and cell half-size 0.4·cell (so a "cell outline" is 80 % of the cell).

**glam.** `length = sqrt(x²+y²)`, no scaling. `normalize_or_zero` and `try_normalize` multiply by `1/length` and give zero/None when that is not finite or not positive; `steer` divides instead. `perp = (-y, x)`; `perp_dot = ax·by - ay·bx`.

**ORCA and the LPs match RVO2 line for line** (against the published `Agent.cpp` as I know it; the source was not fetched, so check it once at the port): w, the cut-off test `dot<0 && dot² > R²|w|²`, both legs, `u`, the half responsibility, the time-step circle on overlap, LP1, LP2, LP3. The normal is RVO2's direction turned left. Over RVO2 it adds the `w = 0` overlap case. It lacks obstacle lines, `maxNeighbors` and nearest-first neighbours.

**`Agent::update`, in order:** follower steer if not finished; avoidance if there are obstacles and |v|² > EPSILON, using last tick's velocity; sum; cut to `max_force`; that **is** the velocity (zero if its length <= EPSILON); cut to `max_speed`; if dt > 0, cut to land on the current waypoint; move. So:
- It returns the force before the last two cuts, not the velocity applied.
- `max_force` is in practice a second speed limit: max_speed 5 with max_force 2 moves at 2.0.
- **At most one waypoint is reached per tick.** 100 waypoints 0.1 m apart, max 10, dt 0.1, threshold 0.05: 101 ticks for 10 m, 1 m/s rather than 10. No document promises otherwise; carrying the rest of the step along the polyline would be the accurate form. For the maintainer.
- The follower sees the new position only on the next tick, so `has_path` clears one tick after arrival.
- Without a path, a caller's `velocity` is zeroed.

**`PathFollower`.** Arrival is strict `distance < threshold`. Threshold 0: never arrives, stuck at waypoint 0 for ever (probed). Threshold NaN: finished on the first call (probed). The last waypoint uses Arrive, the others Seek.

**`Formation`.** Slot 0 is the leader. Odd slots right, even left, rank `ceil(k/2)`. right = (fy, -fx). World = leader + forward·y + right·x. `Custom` past the end gives the leader's position. Grid columns at least 1; a short last row is not centred. `van_der_corput(index-1)`: u64 bit reversal, to f64, to f32, over 2^64.

**`CrowdSimulation::step`.** Counts agents per cell (the agent itself included) from positions **before** the move, so `density_at` afterwards is one step old. Damping max/local when local > max, for that step only; preferred velocities are restored. n = 0 returns early and leaves the old density.

**Spatial hash.** Key `floor(p·(1/nd))` as i32, saturating, NaN to 0. The query covers 3 cells an axis (4 if rounding pushes an edge). `clear` drops cells empty last frame.

**Allocation.** `step`: none once warm (LP scratch reused), except new hash cells. `solve_velocity`: a scratch `Vec` (only filled on LP3) and a normalised copy if any normal is off. `blend_priority`: an index `Vec` and one `Vec` per group. `draw_grid_path`: one `Vec`. The other steering functions allocate nothing.

**Closures, generics, callbacks.** None in the public API. Iterator use is local: `sum`, `windows(2)`, `map/collect`, `sort_by_key`, `retain`.

**Logging.** Feature `logging`. `logging::init()` is `init_with_level("info")`. `init_with_level(&str)` reads `RAASTA_LOG` as an `EnvFilter` directive string; if it is unset **or does not parse**, it silently uses the default. Output through `tracing_subscriber::fmt` with target and thread ids. `try_init`'s error is dropped, so a second call does nothing. The level argument is itself a directive string.
- Spans in these files: `#[instrument]` at the default **info**, except `compute_orca_half_plane` and `solve_velocity` at **trace**. No events; the crate's only one is `heightfield.rs:357`, a warning.
- Not instrumented: steer3d, follow, `Agent::update` and `Agent::follower`, every steering function but `compute_steer`, all of `CrowdSimulation` but `step`, the `draw_*` functions.

---

## 5. Suspected, not measured
- S3's repair (closest to preferred among minimisers) is proposed but not prototyped. The slack in its last LP needs care.
- A neighbour's radius is not part of the neighbour test (centre to centre, as documented). Agents whose combined radius exceeds `neighbor_dist` can overlap without a constraint. By reading.
- Negative radii, negative `max_speed` in `steer` (reverses direction) and negative `slow_radius` are not checked. By reading.
- `Agent` with avoidance can be held off a waypoint for ever by an obstacle over it. Likely, not probed.
- The order of cost against truth for the proposed LP in Cyrius. Not measured.
- NaN `dt` makes positions NaN in `Agent` and RVO. By reading.

## 6. Checked and good
- Half-planes against binary128, 300,000 random pairs within ±10, f32: angle at most 7.2e-6 rad, offset at most 1e-5, never a different branch.
- Feasible LPs with well-separated normals: f32 within 4.2e-6 of the optimum (16,026 sets). In six of the seven crowd scenes the feasible error was at most 3.2e-7, and 9.2e-7 in the crush.
- Crowd scenes: circle of 20 (smallest gap +0.0745), 10x10 grid, opposed rows (-0.0037), single file (-0.0065). Excess violation in f32 at most 1.5e-4.
- The hash cannot lose a neighbour inside `neighbor_dist`: rounding, scaling, floor and saturation are all monotonic (short proof).
- The cut-off test's rounding is harmless: both projections agree on its boundary.
- `solve_velocity` with NaN or negative `max_speed` returns 0 as documented.
- Arrive: continuous at `slow_radius`; `slow_radius` 0 gives full speed, no division by zero.
- Crowd damping is continuous at `max_density`, and does not compound.
- Line, Wedge, Grid and Circle slots match their documentation; the `Wedge` doc (45° at angle 0, abreast at pi/2) is right.
- `blend_priority`'s fallback, and its strict `>`, match the documentation (S10 apart).
- `slope_to_speed_scale`: at most 1.1e-7 off below 45°.
- `PathVisualization`, `FlowFieldVisualization` edge cases (empty path, i32::MIN directions) by reading.
