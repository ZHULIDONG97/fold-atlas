# Fold Atlas

The [Fold Atlas home page](https://zhulidong97.github.io/fold-atlas/) has two modules.

- [Fold Path](https://zhulidong97.github.io/fold-atlas/fold-path/) explores folding paths and the 3D configuration at each sample.
- [Rigid Origami Simulator](https://zhulidong97.github.io/fold-atlas/simulator/) allows direct vertex dragging. Choose **Draw your own** inside the simulator to draw a crease pattern and build a model. Releasing at a start or end point opens its current X and Y coordinates for editing.

## Panel contact in the simulator

Use **Panel contact** next to **Draw your own**. The switch starts off and the browser remembers your choice when local storage is available. With it off, the simulator skips collision checks and panels can pass through each other. Switching keeps the current pose and camera. If panels already intersect, separate them or reset the model before enabling contact.

With contact on, panels can slide against each other or push each other as you drag. Press into another movable panel to push it along the contact normal. Drag back to separate. An independently hinged panel stays where you left it when you pull away. A fixed panel, or a hinge that cannot turn in the direction of the push, can still block motion.

Built-in examples and drawings share the same solver. Near contact, the damped tangent predictor constrains the relative normal displacement at up to four vertex–face or edge–edge contacts. Both sides of a contact within one moving part already participate. When a second independent part blocks a drag, the solver can temporarily include it in the prediction and the original Newton or Gauss–Newton correction. Unrelated parts stay still. The solver handles one additional moving part at a time, so several simultaneous contacts can still stop a drag.

Before displaying a pose, the simulator checks edge lengths, cursor progress and the straight vertex paths between corrected poses. If a step fails, the simulator tries a shorter approach or keeps the last safe pose. The check assumes zero thickness, leaves a small numerical clearance, limits large turns and requires a separated initial drawing. It does not model friction, physical force magnitudes or exact rotational arcs.

Run `node --test tests/simulator.cjs tests/contact.cjs` to check the solver and contact handling.
