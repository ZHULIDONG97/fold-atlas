# Fold Atlas

The [Fold Atlas home page](https://zhulidong97.github.io/fold-atlas/) has two modules.

- [Fold Path](https://zhulidong97.github.io/fold-atlas/fold-path/) explores folding paths and the 3D configuration at each sample.
- [Rigid Origami Simulator](https://zhulidong97.github.io/fold-atlas/simulator/) allows direct vertex dragging. Choose **Draw your own** inside the simulator to draw a crease pattern and build a model. Releasing at a start or end point opens its current X and Y coordinates for editing.

## Panel contact in the simulator

Use **Panel contact** next to **Draw your own**. The switch starts off and the browser remembers your choice when local storage is available. With it off, the simulator skips collision checks and panels can pass through each other. Switching keeps the current pose and camera. If panels already intersect, separate them or reset the model before enabling contact.

With contact on, dragging checks the straight vertex paths between corrected poses, including contacts between independently movable panels. Drag along a surface to slide or drag back to separate. An independent panel can block the moving sheet while staying still.

Near contact, the damped tangent predictor can enforce up to four one-sided constraints from vertex–face or edge–edge contacts. A drag keeps its original Newton or Gauss–Newton correction. Before displaying a slide, the simulator checks the corrected lengths, cursor progress and swept path. If the slide fails, it tries a shorter approach or keeps the last safe pose. Several simultaneous contacts can still stop a drag.

The check assumes zero thickness and leaves a small numerical clearance. It limits large turns and requires a separated initial drawing. It does not model friction, contact forces or exact rotational arcs.

Run `node --test tests/simulator.cjs tests/contact.cjs` to check the solver and contact handling.
