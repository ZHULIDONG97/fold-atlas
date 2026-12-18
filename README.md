# Fold Atlas

The [Fold Atlas home page](https://zhulidong97.github.io/fold-atlas/) has two modules.

- [Fold Path](https://zhulidong97.github.io/fold-atlas/fold-path/) explores folding paths and the 3D configuration at each sample.
- [Rigid Origami Simulator](https://zhulidong97.github.io/fold-atlas/simulator/) allows direct vertex dragging. Choose **Draw your own** inside the simulator to draw a crease pattern and build a model. Releasing at a start or end point opens its current X and Y coordinates for editing.

## Panel contact in the simulator

Use **Panel contact** next to **Draw your own**. The switch starts off and the browser remembers your choice when local storage is available. With it off, the simulator skips collision checks and panels can pass through each other. Switching keeps the current pose and camera. If panels already intersect, separate them or reset the model before enabling contact.

With contact on, panels can slide against each other or push each other as you drag. Press into another movable panel to push it along the contact normal. Drag back to separate. An independently hinged panel stays where you left it when you pull away. A fixed panel, or a hinge that cannot turn in the direction of the push, can still block motion.

Pressure can pass through several overlapping panels in both built-in examples and drawings. Each step starts with the part you drag. A fresh contact can bring another independently hinged part into that step, and that part can push the next one. Unrelated parts stay still. During a continuous drag, the solver retests the previous contact locations to find the stack faster. It recomputes the contact normals and releases parts as soon as the push ends.

The damped tangent predictor shares one factorization across the contacts in a trial. The selected parts keep their original Newton or Gauss–Newton correction. To bound work per step, the predictor handles up to 24 distinct vertex–face or edge–edge normal constraints on models with at most 24 independent master points, and 12 on larger models. A pair of panels can need several constraints, so the number of layers depends on the geometry. A dense or locked stack can still stop a drag.

Before displaying a pose, the simulator checks edge lengths, cursor progress and the straight vertex paths between corrected poses. If a step fails, the simulator tries a shorter approach or keeps the last safe pose. The check assumes zero thickness, leaves a small numerical clearance, limits large turns and requires a separated initial drawing. It does not model friction, physical force magnitudes or exact rotational arcs.

Run `node --test tests/simulator.cjs tests/contact.cjs` to check the solver and contact handling.
