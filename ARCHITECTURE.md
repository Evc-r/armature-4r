# Architecture

- math.js owns dense matrix operations, planar homogeneous transforms and the two-row singular system. All quantities use radians, metres and seconds.
- controller.js takes an immutable pose and scene and returns a velocity decomposition and bounded next pose. Both the fixed-step browser loop and offline comparison use this function.
- view.js maps world coordinates to a high-DPI canvas and draws geometry and telemetry. It never changes simulation state.
- hardware.js renders links and joint markers at the projected solver coordinates.
- app.js owns inputs, path sampling, clock, math inspection and experiment presentation. Classic scripts allow offline file access.
- test.js and benchmark.js run the same numerical modules in Node. No package install or network access is required.
