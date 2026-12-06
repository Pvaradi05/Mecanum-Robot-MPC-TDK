# Task B1: thesis Sec. 3.3 vs robot_measured.urdf

Source: `assets/robots/own_mecanum/robot_measured.urdf`. 216 `<sphere>` collisions in the file (= 4 wheels × 9 rollers × 6 spheres). Geometry of one wheel (front_left) in its link frame (axle = +y) in `wheel_geometry.json`, `wheel_rollers.csv`, `wheel_spheres.csv`.

| thesis text | URDF value (all four wheels) | agrees |
|---|---|---|
| nine rollers per wheel | front_left: 9, front_right: 9, rear_left: 9, rear_right: 9 | yes |
| rollers inclined at 45° | angle between roller axis and wheel plane 45.0000–45.0002° (= angle to the axle 44.9998–45.0000°); every roller axis lies in the rim's tangent plane (abs(axis · radial) ≤ 2.7e-06); sign of the inclination per wheel: front_left +1, front_right -1, rear_left -1, rear_right +1 | yes |
| every roller a separate rigid body on a passive revolute joint without limits | each roller its own `<link>`; joint type continuous (URDF: revolute without limits), `<limit>` elements: none; damping 1e-05 N m s/rad (URDF `<dynamics>`; the env sets the same value as an implicit actuator damping, ROLLER_DAMPING); no drive | yes |
| six collision spheres per roller, along its longitudinal axis | front_left: [6], front_right: [6], rear_left: [6], rear_right: [6]; centres on the roller axis at s = -12.75, -7.65, -2.55, +2.55, +7.65, +12.75 mm (spacing 5.10 mm); radii 5.045, 6.097, 6.641 mm; no other collision geometry on the rollers (none) | yes |
| radii set to maintain contact with the outer cylindrical envelope of the wheel | outermost point of every sphere 30.2800–30.2801 mm from the axle; wheel radius (WHEEL_RADIUS) 30.28 mm; deviation -0.0000 to +0.0001 mm (all wheels: 30.2800–30.2801 mm) | yes |
| the central hub has no collision geometry | `<collision>` elements of the hub links: front_left: 0, front_right: 0, rear_left: 0, rear_right: 0; the hub has only a visual cylinder (r = 21.0 mm, width 33.6 mm) | yes |

Further facts (not claims of the text):

- Roller centres are 23.57 mm from the axle; the hub's visual cylinder (r = 21.0 mm) is 9.28 mm inside the rolling radius, so the hub cannot reach the ground even geometrically.
- Roller visual mesh (`roller.stl`): length 25.50 mm, largest radius 6.707 mm (mid), radius at the ends 5.045 mm. The end spheres are centred on the mesh ends (s = ±12.75 mm) and reach 5.04 mm beyond them along the roller axis. Sphere radius vs the mesh's radius at the sphere centre (linear between the mesh's vertex rings): s = -12.75 mm: sphere 5.045 / mesh 5.045 mm, s = -7.65 mm: sphere 6.097 / mesh 6.094 mm, s = -2.55 mm: sphere 6.641 / mesh 6.639 mm, s = +2.55 mm: sphere 6.641 / mesh 6.639 mm, s = +7.65 mm: sphere 6.097 / mesh 6.094 mm, s = +12.75 mm: sphere 5.045 / mesh 5.045 mm; largest difference 0.003 mm.
- Other collision geometry in the file: `base_link`: ['mesh'] (the chassis; self-collisions are disabled in MECANUM_CFG).
- Roller masses in robot_measured.urdf: 2.118 g each (the weighed wheel mass split over hub and rollers; `assets/robots/own_mecanum/wheel_geometry.json`, written by the generator, still lists the generator's 5 g).
