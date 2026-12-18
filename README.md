# Fold Atlas

The [Fold Atlas home page](https://zhulidong97.github.io/fold-atlas/) has two modules.

- [Fold Path](https://zhulidong97.github.io/fold-atlas/fold-path/) explores folding paths and the 3D configuration at each sample.
- [Rigid Origami Simulator](https://zhulidong97.github.io/fold-atlas/simulator/) allows direct vertex dragging. Choose **Draw your own** inside the simulator to draw a crease pattern and build a model. Releasing at a start or end point opens its current X and Y coordinates for editing.

## Panel contact in the simulator

Dragging checks the straight vertex paths between corrected poses, including contacts between independently movable panels. If the path crosses another panel, the simulator shortens the step, corrects the lengths again and checks the new path. Drag back to separate the panels.

The check assumes zero thickness and leaves a small numerical clearance. It limits large turns and requires a separated initial drawing. It does not model friction, contact forces or exact rotational arcs.

Run `node --test tests/simulator.cjs tests/contact.cjs` to check the solver and contact handling.
