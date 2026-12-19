# Fold Atlas

The [Fold Atlas home page](https://zhulidong97.github.io/fold-atlas/) has two modules.

- [Fold Path](https://zhulidong97.github.io/fold-atlas/fold-path/) explores folding paths and the 3D configuration at each sample.
- [Rigid Origami Simulator](https://zhulidong97.github.io/fold-atlas/simulator/) allows direct vertex dragging. Choose **Draw your own** inside the simulator to draw a crease pattern and build a model. Releasing at a start or end point opens its current X and Y coordinates for editing.

## Panel contact in the simulator

Use **Panel contact** next to **Draw your own**. The switch starts off and the browser remembers your choice when local storage is available. With it off, the simulator skips collision checks and panels can pass through each other. Switching keeps the current pose and camera. If panels already intersect, separate them or reset the model before enabling contact.

With contact on, panels can slide against each other or push each other as you drag. You can pick a vertex several creases away from the contact. If a moving fold presses against a movable panel, that panel can yield along the contact normal, even after a different fold has touched the fixed support. Drag back to separate. An independently hinged panel stays where you left it when you pull away. A fixed panel, or a hinge that cannot turn in the direction of the push, can still block motion.

Pressure can pass through several overlapping panels in both built-in examples and drawings. On a first push, the simulator checks nearby layers and predicts their motion together. For a continuous push it retests the previous contact locations. Each step recomputes normals and checks that pressure reaches each moving part from the part you drag. When a layer is no longer under pressure, the solver restores its original position for that step and checks the remaining motion again. Unrelated parts stay still. A new blocking feature can restart a stalled push even if you keep dragging in the same direction.

For contact away from the picked vertex, the solver projects the displacement of the corrected free drag. This captures motion at distant folds that the initial tangent prediction can miss. For direct contact or a very small free step on one connected sheet, it starts with the original tangent prediction. Models with up to 24 master points can try the other tangent once. A connected Gauss–Newton sheet using the standard motion metric can also retry from the starting tangent if the corrected endpoint fails. If another obstacle cuts a slide short, the solver can correct and test a shorter portion of the slide on the picked part.

If one end of a contact lifts while the other end is still pressing, restoring the receiving part can expose a second collision. The simulator can retry that hit on the same pair using the restored motion. It checks pressure again before moving the receiver.

When an edge-length correction would close a predicted gap, the solver can reuse the Newton or Gauss–Newton factorization to project out the violating motion. The correction allows separation and can stop at the stricter edge-error check of `5e-5`. Every accepted step must still pass the `1e-4` edge-error limit and continuous collision detection. The detector chooses internal panel diagonals in the original geometry so switching contact on in a folded pose preserves the same collision features.

On a connected Gauss–Newton sheet with the standard motion metric, the correction protects all contact rows up to the prediction limit. This keeps earlier gaps open when a fifth or later fold begins pressing. On each drag step the solver retests recent contacts even if their order changes. If a protected correction needs more than eight iterations, it retries a shorter prediction. Exact Newton solves and pairs of independent parts retain the four-row correction limit.

For a crowded Gauss–Newton mesh with at most two moving parts, the predictor instead penalizes differences in displacement along each edge, weighted by the squared ratio of twice the median edge length to that edge's rest length. This helps distribute a push across nearly flat triangles. Crowd detection uses the same broad-phase pair count as the collision cache. The predictor uses a fresh factor for this metric and tests the corrected path for the earliest impact. It leaves the physical crease constraints and the free drag unchanged.

The predictor shares a factorization across contact rows in each trial. On a connected sheet it can reuse the last Gauss–Newton factor from the free drag if the pose, metric and factor version still match. Independent parts require a joint factor before pressure can pass between them.

For a push between independent parts in a model with at least three such parts and at most 48 master points, the predictor can use up to 64 distinct contact normals. Other trials allow up to 24 normals on models with at most 24 master points and 12 on larger models. These limits bound computation. A single pair of panels may need several normals. A dense or locked stack can still stop a drag.

Before displaying a pose, the simulator checks edge lengths, cursor progress and the straight vertex paths between corrected poses. If a step fails, the simulator tries a shorter approach or keeps the last safe pose. The check assumes zero thickness, leaves a small numerical clearance, limits large turns and requires a separated initial drawing. It does not model friction, physical force magnitudes or exact rotational arcs.

Run `node --test tests/simulator.cjs tests/contact.cjs` to check the solver and contact handling.
