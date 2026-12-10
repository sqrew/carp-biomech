# `carp-biomech` — Procedural Articulated Biomechanics, Tegotae CPGs, Darboux Climbing, Mechanobiology & Ego-Fields

Standalone procedural biomechanics library built on `carp-math/transform.carp` with full CPU execution and Dawn/Tint-strict WebGPU (`WGSL`) compute shader generators.

## Modules

- **`tegotae_cpg.carp` (`TegotaeCpg`)**: Owaki *Tegotae* ground-reaction load-entrained limb phase oscillators and Froude-number allometric cadence scaling ($f \propto L^{-0.62}$).
- **`darboux_frame.carp` (`DarbouxBasis`, `DarbouxFrame`)**: $C^1$ 3D SDF surface-tangent frame (`T, B, N`) with $S^2$ antipodal roll regularization (`blend-up-antipodal`), $SO(3)$ dihedral corner parallel transport, and biomechanical setal wall-adhesion / parkour kick-release laws.
- **`articulated_ik.carp` (`ZLegPose`, `PhoresyCapsule`, `PhoresyContact`, `ArticulatedIK`)**: Chord-aligned 3-segment Z-folded digitigrade leg IK, Raibert capture-point bipedal balance offset, CoM-relative universal "Anywhere-Foot" stride kinematics (`fwd*drive + right*strafe - (up x r_tan)*steer`), anisotropic ventral-scale worm ratchet friction, thin-plate patagium wing lift/drag, Galilean moving-capsule phoresy surface query (`sd-capsule-h` + advected bone velocity), and **Exact Center-of-Mass Momentum Projection** (`< 1e-14` linear momentum conservation).
- **`mechanobio.carp` (`Mechanobio`)**: Wolff's Law compressive bone calcification/resorption and Davis's Law mechanical-work muscle hypertrophy mapped to physical XPBD compliance.
- **`ego_field.carp` (`EgoField3D`)**: Hysteresis-snapped integer-sliding 3D ego-lattice (`step-lattice-ijk` with zero resampling blur on sub-voxel motion) and 4-subsample SDF face-occluded surface-hugging 3D scalar diffusion (100% zero wall leakage).
- **`biomech_wgsl.carp` (`BiomechWGSL`)**: Composable Dawn/Tint-strict WGSL library and compute shaders for all biomechanics primitives.

## Running Tests

```bash
CARP_DIR=/home/sqrew/Desktop/Carp-fork /home/sqrew/.local/bin/carp -x --log-memory test/biomech_test.carp
```
