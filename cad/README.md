# CAD files

Mechanical design of the robot, made in Autodesk Fusion 360. The simulated robot's meshes, masses and inertias come from the assembly in this folder. **Nothing here has been fabricated or physically tested.**

| Folder | Contents |
|---|---|
| `chassis/` | Two-plate mecanum chassis: Fusion source (`.f3d`), parameters, parts list and hole schedule |
| `arm/` | Chassis with the 6-DOF arm and parallel gripper: Fusion source, parameters, parts lists and fastener schedule |
| `*/step/` | Neutral 3D files, one per part, plus the full assembly |
| `*/dxf/` | Flat profiles for laser cutting |
| `*/drawings/` | Dimensioned drawings and exploded views (PDF) |

The full robot is `arm/step/Mecanum_Robot_with_6DOF_Arm_Assembly.step`.

| Property | Value | Source |
|---|---|---|
| Wheelbase × track | 290 × 300 mm | `chassis/Parameters.csv` |
| Wheel diameter | 97 mm | `chassis/Parameters.csv` |
| Arm joints | 6 rotary, plus a two-finger gripper | `arm/Arm_Parameters.csv` |
| Simulated robot mass | 11.5 kg | `src/amr_demo/config/cad_links.yaml` |

**Before cutting anything**

- Bought parts (motors, wheels, servos, lidar, camera, computers) are simplified envelope models that we drew. They are not vendor models.
- Servo horn and side-hole patterns on the arm brackets are provisional. Check them against the real servos.
- The hardware parts list currently selects different servos from the ones in this CAD. See [docs/hardware.md](../docs/hardware.md).

**Regenerating the robot model from the assembly**

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r src/amr_demo/scripts/cad/requirements.txt
python3 src/amr_demo/scripts/cad/cad_to_urdf.py \
    cad/arm/step/Mecanum_Robot_with_6DOF_Arm_Assembly.step cad src/amr_demo
```
