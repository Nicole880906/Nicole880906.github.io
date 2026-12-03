# Validation — Version 0.7 development

## Numerical checks

`node --test tests/algorithms.test.mjs`: **8/8 passed**.

- Twenty reference/controller/dynamics cases match the original Python formulas.
- Proper Kabsch rotation matches the original NumPy SVD implementation.
- ICP transform and stopping error match the original SciPy nearest-neighbor implementation on a deterministic synthetic scan pair.
- youBot FK matches independent SciPy homogeneous matrix exponentials for three robot states using the MATLAB screw axes and dimensions.
- Wheel odometry checks forward, lateral, rotation and zero input.
- Weighted A* matches source optimal costs on free, obstructed and unreachable maps.
- Voxel adapter checks diagonal movement, exact goal, metric cost, blocked endpoints and segment collision.
- Arc-length resampling checks endpoints, uniform spacing along a polyline, repeated points, singleton paths and empty-input rejection.

These validate algorithm behavior on bounded fixtures; they are not general correctness proofs or performance claims from the research projects. ICP can converge locally rather than recover the exact synthetic offset.

## Browser checks

`node tests/browser.test.cjs`: **passed** in headless Chromium 145, using software WebGL. The browser binary was downloaded from Google’s official Chrome for Testing distribution because the workspace’s Chromium launcher had no installed binary.

- Site served under `/nicoles-robotics-world/` to exercise GitHub Pages project-relative URLs.
- External requests blocked: no external application asset requests occurred.
- All eight destination panels opened and closed.
- Existing 3D demos and new repository lab canvases mounted.
- youBot joint controls, wheel playback and reset worked.
- ICP worker completed after two different scan offsets.
- 3D search returned a metric path; classic 2D search remained operational.
- Tracking single-step, curve change and playback controls worked.
- Path sample count and undo controls worked.
- Repeated reopening exercised renderer, animation and worker disposal.
- Day/night controls, Home, quick portfolio and persisted eight-destination discovery worked.
- Standalone `portfolio.html` loaded.
- Mobile 390×844 layout had no document-level horizontal overflow.
- Zero uncaught page errors and zero failed HTTP asset responses.

World/mascot and ICP lab screenshots were visually inspected. Browser checks are not a Safari/Firefox or physical-mobile-device certification. No production deployment was performed.

## Preservation

The `init` world-rendering function in `main.js` is byte-identical to Version 0.6, including mascot, terrain, scenery, movement, lighting, camera and animation. These files also remain byte-identical: `data.js`, `landscape.js`, `exhibition.js`, `portfolio.js`, `portfolio.html`, `planner.js`.

Changes are limited to version labeling, locally bundled Three.js, playground algorithm/geometry, lab mounting and cleanup, new browser algorithm modules, lab styling, documentation and tests. No clouds were added. No original Mac project repository was modified.
