# Fold Atlas

The [Fold Atlas home page](https://zhulidong97.github.io/fold-atlas/) has two modules.

- [Fold Path](https://zhulidong97.github.io/fold-atlas/fold-path/) explores folding paths and the 3D configuration at each sample.
- [Rigid Origami Simulator](https://zhulidong97.github.io/fold-atlas/simulator/) allows direct vertex dragging. Choose **Draw your own** inside the simulator to draw a crease pattern and build a model. Releasing at a start or end point opens its current X and Y coordinates for editing.

## Panel contact in the simulator

Use **Panel contact** next to **Draw your own**. The switch starts off and the browser remembers your choice when local storage is available. With it off, the simulator skips collision checks and panels can pass through each other. Switching keeps the current pose and camera. If panels already intersect, separate them or reset the model before enabling contact.

With contact on, panels can slide against each other or push each other as you drag. Press into another movable panel to push it along the contact normal. Drag back to separate. An independently hinged panel stays where you left it when you pull away. A fixed panel, or a hinge that cannot turn in the direction of the push, can still block motion.

Pressure can pass through several overlapping panels in both built-in examples and drawings. On a first push, the simulator checks nearby layers and predicts their motion together. For a continuous push it retests the previous contact locations. Each step recomputes normals and checks that pressure reaches each moving part from the part you drag. When a layer is no longer under pressure, the solver restores its original position for that step and checks the remaining motion again. Unrelated parts stay still. A new blocking feature can restart a stalled push even if you keep dragging in the same direction.

The damped tangent predictor shares one factorization across the contacts in a trial. It adds constraints to a small joint projection as it discovers them. The selected parts keep their original Newton or Gauss–Newton correction. The predictor can add further contacts and repeat the correction when the corrected path encounters a new obstacle.

For a push between independent parts in a model with at least three such parts and at most 48 master points, the predictor can use up to 64 distinct contact normals. Other trials allow up to 24 normals on models with at most 24 master points and 12 on larger models. These limits bound computation. A single pair of panels may need several normals. A dense or locked stack can still stop a drag.

Before displaying a pose, the simulator checks edge lengths, cursor progress and the straight vertex paths between corrected poses. If a step fails, the simulator tries a shorter approach or keeps the last safe pose. The check assumes zero thickness, leaves a small numerical clearance, limits large turns and requires a separated initial drawing. It does not model friction, physical force magnitudes or exact rotational arcs.

Run `node --test tests/simulator.cjs tests/contact.cjs` to check the solver and contact handling.
