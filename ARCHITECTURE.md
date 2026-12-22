# Armature 4R architecture

The solver in `engine.py` integrates joint rates at 120 Hz. `kinematics.py` constructs the frames, Jacobian, singular basis and trajectory samples. The client supplies the latest pose, goal and controls in one batch. The server returns the new pose, intermediate matrices, optional null-space preview and every fourth error sample. Internal integration steps skip unused basis completion and secondary costs. See [architecture](ARCHITECTURE.md).

The controller uses radians, metres and seconds. The browser clock accumulates elapsed time and requests whole integration steps. Each response carries an updated state, view data and ordered history samples. A reset or direct joint edit supersedes an older in-flight pose.

The renderer projects solver coordinates into canvas pixels. `hardware.js` draws the link geometry. Changing canvas size, theme or graph scales has no effect on integration. `benchmark.py` and `test_engine.py` call the same numerical modules as the WebSocket endpoint.
