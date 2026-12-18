# Franka Research 3 description

Source revision `7aeeddc449edf8d62b594f9e36a81da53e7796f9`. [frankarobotics/franka_description](https://github.com/frankarobotics/franka_description/tree/7aeeddc449edf8d62b594f9e36a81da53e7796f9)

The two URDFs were expanded from the official `robots/fr3/fr3.urdf.xacro` with standalone Xacro. `fr3.urdf` uses `hand:=true ee_id:=franka_hand` and `fr3-arm.urdf` uses `hand:=false`. Both use `include_self_collision_geometry:=false`. Generation resolved `$(find franka_description)` to a local checkout. The generated mesh filenames use paths relative to this directory. Referenced meshes are copied from the pinned revision without changes. The upstream Apache 2.0 license and notice are included. [Official FR3 Xacro](https://github.com/frankarobotics/franka_description/blob/7aeeddc449edf8d62b594f9e36a81da53e7796f9/robots/fr3/fr3.urdf.xacro)
