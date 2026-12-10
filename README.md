# Flight Model Workbench

A standalone browser simulator for road contact, applied lift and touchdown. Set initial conditions, run a six-axis model and replay the result with individual tire loads, force and moment breakdowns, and power traces.

[Try the live demo](https://harshkapilvyas-portfolio.vercel.app/engineering/flight-model-workbench/index.html)

## Run locally

Use Python 3 to serve the static files over HTTP. The browser runs the entire model in a Web Worker.

```sh
python3 -m http.server 8000 --bind 127.0.0.1
```

Open [the workbench](http://127.0.0.1:8000). Select a scenario, adjust inputs and run it. Scrub the timeline or press Play to inspect the sample-by-sample results. Export JSON to keep inputs, setup, events and samples together, or CSV to analyze the traces.

## Numerical model

The model advances position, velocity, quaternion attitude, angular rate, four wheel spin rates and three fan power states. A fourth-order Runge–Kutta integrator uses an internal step bounded by contact and wheel-slip stiffness. The run stops at the supported stroke, attitude or ground-impact limits.

- The road supplies independent, nonnegative normal forces through equivalent spring and damper elements. Each tire’s forward and lateral force is constrained by its friction circle.
- The force and moment ledger tracks tire, aerodynamic, fan, gravity and external fixture loads separately. Wheel spin contributes to angular momentum.
- Delivered fan power and road drive share an assumed electrical budget. The fan curves and engine values in `hardware.json` are synthetic.
- An imposed landing begins at a specified elevation and vertical speed. The external fixture scenario applies a separate vertical force at the center of gravity. A ground run applies no fixture force.

All dimensions and inputs in this release describe an illustrative model. It omits measured tire and installed fan maps, full suspension kinematics, structure, controls and thermal behavior. It provides numerical scenario results and cannot validate vehicle or flight performance.

## Verify

Node.js 22 or newer runs the dependency-free suite and the scenario report generator.

```sh
node --test six-axis.test.mjs
node export-six-axis.mjs
```

The tests cover frame transforms, static and ballistic cases, contact bounds, angular momentum, force and moment closure, the power cap, timestep sensitivity, and export shape. The second command writes `six-axis-verification.json` in the repository. It records model outputs and input file hashes.

## References

- [MathWorks quaternion six-degree-of-freedom formulation](https://www.mathworks.com/help/aeroblks/6dofquaternion.html)
- [Maplesoft unilateral compliant tire force formulation](https://www.maplesoft.com/support/help/view.aspx?path=TireComponentLibrary%2FLinearTire)
