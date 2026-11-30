# Loader kinematics

## Current `loader_approximation.xml`

- This is a rail-mounted, open serial chain with one prismatic and two revolute joints. It is **not** an articulated steering chassis, a Z-bar linkage, or a hydraulic loader model. Its wheels are fixed shapes.
- World frame: +X forward, +Y left, +Z up; metres and radians. Joint coordinates are travel `s`, lift `l`, curl `c`. Positive lift/curl rotate about **-Y**, raising a point ahead of the hinge.
- Chassis origin: `(-3+s, 0, 0.7)`; boom pivot: `(-2.5+s, 0, 1.0)`; pivot-to-bucket offset at zero lift: `a=(2,0,-0.96)`.
- For a point `u=(ux,uy,uz)` fixed in the bucket, with column-vector rotations:

```text
p_world = (-2.5+s, 0, 1) + Ry(-l) a + Ry(-(l+c)) u
R_world_bucket = Ry(-(l+c))

x = -2.5+s + 2 cos(l) + .96 sin(l) + ux cos(l+c) - uz sin(l+c)
y = uy
z = 1 + 2 sin(l) - .96 cos(l) + ux sin(l+c) + uz cos(l+c)
```

- The bucket origin uses `u=(0,0,0)`; the front floor lip uses `u=(1.4,0,0.02)`. Curl changes bucket orientation about its back hinge; it does not move that hinge. Bucket pitch measured as nose-up angle is `l+c`.
- Joint ranges: `s∈[-1,4] m`, `l∈[0,.8] rad`, `c∈[-1.3,.9] rad`. Script target-rate limits: 1 m/s, .4 rad/s, .6 rad/s. These are assumptions, not machine specifications.
- The boom starts with a geometric slope `atan2(-.96,2)≈-25.64°`; lift is an increment from that pose. Scripted joint targets feed position PD drives directly. There is no inverse-kinematics solver, linkage solver or end-effector trajectory controller.
- These equations describe the reference frames, not cylinder strokes, forces, traction, linkage mechanical advantage, or physical accuracy. The existing simulation probe remains a material-contact experiment.
