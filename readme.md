# Planar 3-DOF Manipulator

Introductory **URDF with ROS 2 Humble** laboratory. The objective is to understand how an XML description creates a kinematic chain that `robot_state_publisher` publishes as transforms and RViz2 displays.

## Learning outcomes

1. Distinguish a `link`, a `joint`, visual geometry, and collision geometry.
2. Anticipate the effect of `origin`, `axis`, and `limit`.
3. Relate joint states to the TF transforms published by ROS 2.
4. Validate the model with `check_urdf`, RViz2, and `joint_state_publisher_gui`.
5. Recognize the scope of the exercise: URDF describes the robot, but it is not by itself a physics simulation.

## Kinematic model

The manipulator lengths are $l_1=0.5\ \text{m}$, $l_2=0.5\ \text{m}$, and $l_3=0.18\ \text{m}$. For angles $q_1$, $q_2$, and $q_3$:

$$
\begin{aligned}
x &= l_1\cos q_1 + l_2\cos(q_1+q_2) + l_3\cos(q_1+q_2+q_3),\\
y &= l_1\sin q_1 + l_2\sin(q_1+q_2) + l_3\sin(q_1+q_2+q_3).
\end{aligned}
$$

## Suggested class flow

**Observe, 15 min:** run RViz2, move each slider, and identify the corresponding joint.

**Explain, 20 min:** connect the URDF to the kinematic chain and the equation above.

**Modify, 45 min:** change the limit of `joint_2`, then its axis, and finally one length. Write a prediction before each change.

**Verify, 20 min:** validate the file and inspect the TF tree, not only the visual appearance.

**Close, 20 min:** explain why a syntactically valid URDF can still contain physically unsuitable masses, inertias, or collisions.

## Assessment artifact

Submit an RViz2 screenshot, the modified XML, and a response of at most 200 words explaining what changed, how it was verified, and the difference between visual geometry, collision geometry, and kinematics.

Rubric: valid model (40%), XML-motion relationship (30%), technical verification (20%), and clarity (10%).

## Scope

This exercise is exclusively about URDF and ROS 2. Constructing MJCF and running physics in MuJoCo belong to a later class. The current masses and inertias are illustrative values.

Reference: [URDF in ROS 2 Humble](https://docs.ros.org/en/humble/p/urdf/).

## Model chain

```
robot name is: planar_3dof
---------- Successfully Parsed XML ---------------
root Link: world has 1 child(ren)
    child(1):  base_link
        child(1):  link_1
            child(1):  link_2
                child(1):  gripper
                    child(1):  end

```

## Step-by-step construction

URDF is an XML specification for describing kinematic structure, geometry, and some dynamic properties. A `link` represents a body, while a `joint` represents the kinematic relationship between bodies. Use the [official URDF reference](https://docs.ros.org/en/humble/p/urdf/) to investigate attributes outside this exercise.

- Open a terminal in the repository Docker container.
- [Create a ROS 2 Humble package](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Creating-Your-First-ROS2-Package.html):

```
    cd src
    ros2 pkg create --build-type ament_python lesson_urdf
```

- Edit the files package.xml to add the next dependencies and your information about the package

```
      <depend>urdf</depend>
      <build_depend>launch_ros</build_depend>
      <exec_depend>launch_ros</exec_depend>
      <exec_depend>robot_state_publisher</exec_depend>
      <exec_depend>joint_state_publisher_gui</exec_depend>
```

- make a folder urdf inside package

```
    cd src/lesson_urdf
    mkdir urdf
    code urdf/planar_3dof.urdf
```

- Create the tag robot inside the file

```
    <?xml version="1.0"?>
    <robot name="planar_3dof" xmlns:xacro="http://ros.org/wiki/xacro">
    </robot>
```

- create a link without geometry which is the world (inside tag ***robot***)

```
 <link name="world" />
```

- create a link **base_link** which describe the base of the robot of the figure. Note that this link has a ***visual*** tag which describe the ***geometry*** an ***material*** of the piece. It also contain another geometry which is the ***collision*** geometry which could describe a simplified geometry to check collision or other tasks. In this case we represent the base of the robot with a ***cylinder*** of length 0.1 and width 0.2. The cilynde ris created

```
  <link name="base_link">
    <visual>
      <origin rpy="0 0 0" xyz="0 0 0" />
      <geometry>
        <cylinder length="0.1" radius="0.2" />
      </geometry>
      <material name="Cyan">
        <color rgba="0 1.0 1.0 1.0"/>
      </material>
    </visual>
  <collision>
    <origin rpy="0 0 0" xyz="0 0 0" />
    <geometry>
      <cylinder length="0.1" radius="0.2" />
    </geometry>
    <material name="grey"/>
  </collision>

  </link>
```

- create a ***joint*** fixed to the world

```
<joint name="fixed" type="fixed">
    <parent link="world" />
    <child link="base_link" />
  </joint>
```

- now create the ***link*** link_1, but now the geometry will be an stl file inside the folder meshes of our project (lesson_urdf). Note that we also can add ***inertial*** propierties of the robot like center of mass and inertia matrix of each link. Also note that collision and visual geometry could be diferrent. Here the cylinder made to simplify the link has a length 0.5 and radius 0.05, but this geometry is created over z axis since -0.25, so in ***origin*** we rotate the figure in y 90 degrees(1.5708) and translate in x 0.25 to start in zero.

```
    <link name="link_1">
    <visual>
      <geometry>
        <mesh filename="package://lesson_urdf/meshes/visual/arm_link.stl" scale="1 1 1" />
      </geometry>
      <material name="red"/>
    </visual>
    <collision>
      <origin rpy="0 1.5708 0" xyz="0.25 0 0" />
      <geometry>
        <cylinder length="0.5" radius="0.05" />
      </geometry>
      <material name="red"/>
    </collision>
    <inertial>
      <origin xyz="0 0 .25" rpy="0 0 0" />
      <mass value="1" />
      <inertia ixx="1.0" ixy="0.0" ixz="0.0" iyy="1.0" iyz="0.0" izz="1.0" />
    </inertial>
  </link>
```

- now we create the ***joint*** with ***parent*** the base_link and ***child*** the link_1 of type *revolute*. Note that here the ***axis*** of rotation  is over z and the link_1 is translated 0.05 over z from the origin of the base_link.

```
  <joint name="joint_1" type="revolute">
    <parent link="base_link" />
    <child link="link_1" />
    <origin xyz="0 0 0.05" rpy="0 0 0" />
    <axis xyz="0 0 1" />
    <limit lower="-1.57" upper="1.57" effort="0" velocity="0.5" />
  </joint>
```

- Repeat the process for `link_2`, `gripper`, and the geometry-free `end` link.
- Save the file.
- Copy the `meshes`, `rviz`, and `launch` folders. See the [Humble launch tutorial](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Launch-Main.html).
- In `setup.py`, import `glob` and install the package resources under the share directory:

```python
from glob import glob

('share/' + package_name + '/launch', glob('launch/*.py')),
('share/' + package_name + '/urdf', glob('urdf/*')),
('share/' + package_name + '/rviz', glob('rviz/*')),
('share/' + package_name + '/meshes/collision', glob('meshes/collision/*')),
('share/' + package_name + '/meshes/visual', glob('meshes/visual/*')),
```

- Build the workspace:

```bash
colcon build --symlink-install
source install/setup.bash
```

- Validate and launch the robot:

```bash
check_urdf src/lesson_urdf/urdf/planar_3dof.urdf
ros2 launch lesson_urdf view_robot_launch.py
```

Validation should be performed both before and after modifying the URDF. A model that opens in RViz2 can still contain incorrect axes, limits, collision geometry, or illustrative dynamic values.

## Run with ROS 2 Humble and Docker

The ROS package and image are shared. Graphical integration is selected with a Compose override.

### WSL2

Run from Ubuntu inside WSL2 with Docker Desktop using the WSL2 backend:

```bash
cd /path/to/lesson_urdf
docker compose -f compose.yaml -f compose.wsl.yaml up --build
```

RViz2 and `joint_state_publisher_gui` use WSLg. The WSL override mounts the graphical sockets from `/mnt/wslg`.

### Native Linux

Run from a graphical Linux session:

```bash
cd /path/to/lesson_urdf
docker compose -f compose.yaml -f compose.linux.yaml up --build
```

The Linux override mounts `/tmp/.X11-unix` and the current user's `.Xauthority` cookie. A Wayland host must provide an X11 compatibility session for these commands.

Open another shell with:

```bash
docker compose -f compose.yaml -f compose.wsl.yaml run --rm lesson-urdf bash
# or
docker compose -f compose.yaml -f compose.linux.yaml run --rm lesson-urdf bash
```

Stop with the same files and `down`:

```bash
docker compose -f compose.yaml -f compose.wsl.yaml down
# or
docker compose -f compose.yaml -f compose.linux.yaml down
```

Build and launch manually inside a container with:

```bash
cd /workspace
colcon build --symlink-install
source install/setup.bash
ros2 launch lesson_urdf view_robot_launch.py
```

The repository is mounted at `/workspace/src/lesson_urdf`, so source changes are included after rebuilding the workspace without rebuilding the image.
