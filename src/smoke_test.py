from pathlib import Path
import mujoco

# parents[0] = src, parents[1] = kinova-gen3-picking
SCENE = Path(__file__).resolve().parents[1] / "simulation" / "scene.xml"

model = mujoco.MjModel.from_xml_path(str(SCENE))
print("MuJoCo version:", mujoco.__version__)
print("Number of joints:", model.njnt)

for i in range(model.njnt):
    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
    print(i, name, model.jnt_range[i], "limited" if model.jnt_limited[i] else "continuous")
