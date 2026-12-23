# `carp-biomech` — Articulated Kinematics, Load-Entrained Oscillators, Surface-Manifold Contact, Load Adaptation & Egocentric Fields

Domain-agnostic articulated mechanics, surface-manifold contact, structural load adaptation, and egocentric 3D spatial field library built on `carp-math/transform.carp` with full CPU execution and Dawn/Tint-strict WebGPU (`WGSL`) compute shader generators.

## Modules

- **`tegotae_cpg.carp` (`LoadOscBank`)**: Load-entrained phase oscillator bank with local contact-reaction load feedback (`-kappa * N_i * cos(psi_i)`), Kuramoto master-clock coupling, duty-cycle skew, and configurable power-law scale-dependent cadence ($f \propto L^{\alpha}$).
- **`darboux_frame.carp` (`DarbouxBasis`, `DarbouxFrame`)**: $C^1$ 3D SDF surface-tangent Darboux frame (`T, B, N`) with $S^2$ antipodal roll regularization (`blend-up-antipodal`), $SO(3)$ dihedral crease parallel transport, generalized normal surface adhesion & active detachment (`compute-normal-adhesion`), and surface-tangent directional anisotropic friction / ratchet contact (`anisotropic-ratchet-step`).
- **`articulated_ik.carp` (`Chain3Pose`, `MovingAnchorCapsule`, `TetherContact`, `ArticulatedIK`)**: Analytic 3-link folded chain IK (`solve-3seg-chain`), general $N$-segment 3D iterative FABRIK chain IK (`solve-fabrik-chain!`), linear inverted-pendulum capture-point balance (`capture-point-offset`), CoM-relative omnidirectional end-effector kinematics (`effector-stride-dir`, `effector-cycle-offset`), directional ratchet propulsion, thin-surface planar foil fluid reaction (`planar-foil-force`), Galilean moving-capsule dynamic anchor / tether attachment (`attach-dynamic-anchor`), tangential convex **Support-Polygon CoM Projection** (`project-com-support-polygon`), and **Exact Center-of-Mass Position & Linear Momentum Projection** (`< 1e-14` conservation).
- **`mechanobio.carp` (`StructuralAdapt`)**: Load-driven structural stiffness reinforcement (`adapt-stiffness-step`) and mechanical-work-driven actuator capacity adaptation (`adapt-actuator-step`) mapped to physical XPBD constraint compliance (`structural-compliance`, `actuator-compliance`).
- **`ego_field.carp` (`EgoField3D`)**: Hysteresis-snapped integer-sliding 3D egocentric scalar/SDF sensor lattice (`step-lattice-ijk` with zero resampling blur on sub-voxel motion, `sample-trilinear`) and 4-subsample SDF face-occluded 3D scalar diffusion (100% zero leakage across thin solid obstacles).
- **`biomech_wgsl.carp` (`BiomechWGSL`)**: Composable Dawn/Tint-strict WGSL library and compute shaders (`articulated-step-compute-wgsl`, `ego-field-diffusion-compute-wgsl`).

## Running Tests

```bash
CARP_DIR=/home/sqrew/Desktop/Carp-fork carp -x --log-memory test/biomech_test.carp
```
