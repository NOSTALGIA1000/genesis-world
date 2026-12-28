"""Python 3.12. Standalone Genesis reproduction of URDF joint-order dependence."""

import genesis as gs


def rig(camera_first):
    box = '<geometry><box size=".06 .08 .10"/></geometry>'
    mount = (
        '<joint name="mount" type="fixed"><parent link="wrist"/><child link="socket"/><origin xyz=".25 0 0"/></joint>'
    )
    sensor = '<joint name="sensor" type="fixed"><parent link="wrist"/><child link="camera"/></joint>'
    tool = '<joint name="tool" type="fixed"><parent link="socket"/><child link="gripper"/></joint>'
    inertia = '<inertia ixx=".004" iyy=".004" izz=".004" ixy="0" ixz="0" iyz="0"/>'
    return f"""<robot name="rig">
      <link name="stand"><collision>{box}</collision></link>
      <link name="wrist"><inertial><mass value=".8"/>{inertia}</inertial></link>
      <link name="socket"/>
      <link name="gripper"><inertial><mass value="1.2"/>{inertia}</inertial>
        <visual>{box}</visual><collision>{box}</collision></link>
      <link name="camera"><inertial><mass value=".04"/>{inertia}</inertial></link>
      <joint name="yaw" type="revolute"><parent link="stand"/><child link="wrist"/>
        <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="15" velocity="2"/>
      </joint>
      {sensor + mount if camera_first else mount + sensor}{tool}
    </robot>"""


if __name__ == "__main__":
    gs.init(backend=gs.cpu, precision="64", logging_level="warning")
    for first in ("socket", "camera"):
        scene = gs.Scene(show_viewer=False)
        robot = scene.add_entity(gs.morphs.URDF(file=rig(first == "camera"), fixed=True, merge_fixed_links=False))
        scene.build()
        owners = [link.name for link in robot.links if link.vgeoms]
        mass = robot.get_links_mass().sum().item()
        print(f"{first} first: visuals={owners}, mass={mass:.2f} kg, M00={robot.get_mass_mat().item():.4f}")
        scene.destroy()
    gs.destroy()
