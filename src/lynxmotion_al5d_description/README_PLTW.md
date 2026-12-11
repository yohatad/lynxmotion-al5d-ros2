# AL5D-PLTW for your ROS 2 Jazzy / Gazebo package

This folder holds new files for `lynxmotion_al5d_description`. Copy it **into** your package: nothing in the package is overwritten. Your original `lynxmotion_al5d.xacro` model stays as it was.

```
lynxmotion_al5d_description/
  urdf/lynxmotion_al5d_pltw.xacro          new robot description
  meshes/al5d_pltw/visual/*.dae            coloured visual meshes, one per link
  meshes/al5d_pltw/collision/*.stl         convex collision hulls, one per link
  launch/display_pltw.launch.py            copy of display.launch.py using the PLTW model
  launch/sim_pltw.launch.py                copy of sim.launch.py using the PLTW model
```

Rebuild with `colcon build --packages-select lynxmotion_al5d_description`, then run:

```
ros2 launch lynxmotion_al5d_description display_pltw.launch.py   # RViz + sliders
ros2 launch lynxmotion_al5d_description sim_pltw.launch.py       # Gazebo + ros2_control
```

## Compatibility with your existing code
* The joint names are the same: `Joint1`–`Joint5`, `Gripper`, `right_finger_joint`, `left_finger_joint`. `config/controllers.yaml`, `command_relay`, the sliders and the manager therefore work unchanged.
* Axes, limits and zero pose follow the original model:
  * `Joint1` turns the base about −Z.
  * `Joint2`, `Joint3` and `Joint4` pitch about +X; positive raises.
  * `Joint5` rolls the gripper about −Y.
  * `Gripper` is the distance between the finger pads, 0–31.75 mm (the Little Grip's 1.25″ opening).
* Link lengths are measured from the CAD: shoulder→elbow 146.3 mm, elbow→wrist 180.7 mm, wrist pitch→wrist rotate 25.4 mm. The original model uses 146 / 181 / 40 mm.
* Joint limits follow the servos and the PLTW guide ("180 degrees per axis"; base 90 deg each way from centre):
  | Joint | Servo | Limits |
  |---|---|---|
  | Joint1 base | HS-485HB | -90 to +90 deg |
  | Joint2 shoulder | HS-805BB | 0 to 180 deg |
  | Joint3 elbow | HS-755HB | -165 to 0 deg (past -165 the upper-arm and forearm brackets jam) |
  | Joint4 wrist pitch | HS-645MG | -90 to +90 deg |
  | Joint5 wrist rotate | HS-225MG | -90 to +90 deg |
  | Gripper | HS-422 | 0 to 31.75 mm between the pads |
  These are narrower than your original `lynxmotion_al5d.xacro` and `slider_mapping.hpp` (+-180 deg on Joint1/Joint5, -180 deg on Joint3); Gazebo stops the PLTW model at the limits above.
* In the zero pose the arm is stretched out horizontally along +Y. The pose in the CAD file is `Joint2=1.168, Joint3=-2.040, Joint4=0.872` rad.

## Links and materials
| Link | Contents | Mass |
|---|---|---|
| base_link | BR-NS base, Lexan base plate, SSC-32 on standoffs, HS-485HB base servo | 244 g |
| turntable | HS-805BB shoulder servo and its bracket | 201 g |
| upper_arm | ASB-205/203 brackets, white servo horns | 62 g |
| forearm | HS-755HB, ASB-201, AT-03 tube, ASB-04, HS-645MG | 258 g |
| wrist_rotate | ASB-26 bracket, HS-225MG and its M3 bolts | 53 g |
| gripper | Little Grip body, wheel and arms, HS-422 | 59 g |
| left/right_finger | Finger, pad, inserts | 6 g each |

Masses and inertias are calculated from the CAD volumes with real densities (aluminium 2700, steel 7850, plastics 1150–1700 kg/m³). The servos use their datasheet masses (HS-805BB 152 g, HS-755HB 110 g, HS-645MG 55.2 g, HS-485HB 45 g, HS-422 45.5 g). The total is 886 g; Lynxmotion quotes 31 oz (880 g).

Materials: black anodised aluminium brackets, brushed-aluminium tube, black Hitec servos, white plastic horns, steel screws/nuts/springs, steel ball bearings, a green SSC-32 PCB, a black Little Grip with grey finger pads, and brass inserts.

## Simplifications
* All six servos are community CAD models downloaded from GrabCAD (kept in `Setup/Design/servo`). They match the real servos closely but not exactly. The HS-485HB model's spline boss is about 1 mm wider than the hole in the base plate. The HS-805BB model's mounting ears were 6 mm thick; their tops were trimmed to the real ear height so the servo sits in its bracket. The HS-755HB model has mounting holes at one end only, so two of its bolts pass through solid ear.
* Servo mounting follows the PLTW guide: the HS-225MG is held by four M3 x 8 pan-head bolts, 3 mm washers and M3 nuts (step C8); the HS-485HB by four #4 x 3/8 tapping screws into the base (step A6); the HS-645MG, HS-805BB and HS-755HB keep the 4-40 bolts and nuts of the original Lynxmotion CAD. Centre screws hold the gripper on the HS-225MG (D7), the wheel on the HS-422 and the base top on the HS-485HB (A9).
* Known rub: between about 15 and 55 deg of wrist pitch (Joint4) the bottom corner of the HS-225MG passes up to 3 mm into the end of the ASB-04 wrist bracket in the CAD. The joint is not limited for this.
* The hub that couples the base servo to the turntable is part of the base model (`Imported1`), so it belongs to base_link.
* The Little Grip fingers slide in a straight line (prismatic joints, as in the original model). On the real gripper they swing slightly on their linkage.
* The base turntable is modelled as one part. The whole base stays fixed and everything above it turns with `Joint1`.
