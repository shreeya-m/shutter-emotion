parts to figure out: 

Step 1: Update & Build shutter-ros2 on the Robot LaptopRun the exact commands from OperatingShutter.pdf:   Bashcd ~/ros2_ws/src/shutter-ros2
git switch bim
git pull

cd ~/ros2_ws
MAKEFLAGS="-j1 -l1" colcon build --symlink-install --packages-skip moveit_ros_tests moveit_runtime --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 1
Make sure ~/.bashrc has these three lines at the bottom, then open a new terminal:   Bashsource /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash
Step 2: Create a Custom Interfaces Package (emotion_interfaces)In ROS 2 Jazzy, custom .msg files must live in a CMake (ament_cmake) package so both Python and C++ can import them cleanly:Bashcd ~/ros2_ws/src
ros2 pkg create --build-type ament_cmake emotion_interfaces --dependencies std_msgs
mkdir -p ~/ros2_ws/src/emotion_interfaces/msg
Create ~/ros2_ws/src/emotion_interfaces/msg/VisualScore.msg matching your diagram:   Plaintextfloat32 valence
float32 arousal
Create ~/ros2_ws/src/emotion_interfaces/msg/AudioScore.msg matching your diagram:   Plaintextbool audio_detected
float32 valence
float32 arousal

Edit ~/ros2_ws/src/emotion_interfaces/CMakeLists.txt and add these lines right before ament_package():CMakefind_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VisualScore.msg"
  "msg/AudioScore.msg"
  DEPENDENCIES std_msgs
)
Edit ~/ros2_ws/src/emotion_interfaces/package.xml and add inside <package>:XML<buildtool_depend>rosidl_default_generators</buildtool_depend>
<exec_depend>rosidl_default_runtime</exec_depend>
<member_of_group>rosidl_interface_packages</member_of_group>
Step 3: Put Your shutter-emotion Repo Into ~/ros2_ws/src/ as a ROS 2 Python PackageClone (or move) your shutter-emotion repository into ~/ros2_ws/src/shutter-emotion so your existing folder layout (src/visual/scripts/visual.py and src/visual/model/resnet50_omg_visual_va_polarity_balanced.pth) stays intact:Bashcd ~/ros2_ws/src
git clone git@github.com:shreeya-m/shutter-emotion.git
Add two standard ROS 2 Python packaging files inside ~/ros2_ws/src/shutter-emotion/:~/ros2_ws/src/shutter-emotion/package.xml:XML<?xml version="1.0"?>
<package format="3">
  <name>shutter_emotion</name>
  <version>0.0.1</version>
  <description>Multimodal emotion recognition and behavior controller for Shutter</description>
  <maintainer email="shreeya.musyaju@yale.edu">Shreeya Musyaju</maintainer>
  <license>MIT</license>

  <depend>rclpy</depend>
  <depend>sensor_msgs</depend>
  <depend>std_msgs</depend>
  <depend>cv_bridge</depend>
  <depend>emotion_interfaces</depend>
  <depend>shutter_traj_interfaces</depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
~/ros2_ws/src/shutter-emotion/setup.py:Pythonfrom setuptools import setup

package_name = "shutter_emotion"

setup(
    name=package_name,
    version="0.0.1",
    packages=[],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/model", ["src/visual/model/resnet50_omg_visual_va_polarity_balanced.pth"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    scripts=[
        "src/visual/scripts/visual.py",
    ],
)
Create the empty marker file ROS 2 expects:Bashmkdir -p ~/ros2_ws/src/shutter-emotion/resource
touch ~/ros2_ws/src/shutter-emotion/resource/shutter_emotion
chmod +x ~/ros2_ws/src/shutter-emotion/src/visual/scripts/visual.py
(When your teammates add audio.py and behavior_controller.py, just add their paths to the scripts=[...] list in setup.py.)Step 4: Build Only Your Two New Packages (Fast — Takes ~5 Seconds)You do not need to rebuild shutter-ros2—use --packages-select:Bashcd ~/ros2_ws
colcon build --symlink-install --packages-select emotion_interfaces shutter_emotion
source ~/.bashrc
3. Step-by-Step: Running & Testing on ShutterTerminal 1 — Bring up Shutter (check whether the robot on your table/cart has the flat-screen v1 head or 3D-printed v2 head first):   Shutter v1 (table):Bashros2 launch shutter_bringup shutter_with_face.launch.py robot_version:=2.0 legacy_mx_servos:=true
Shutter v2 (cart):Bashros2 launch shutter_bringup shutter_with_face.launch.py robot_version:=4.1
Terminal 2 — Start trajectory or servo controller (use the exact same robot_version):   Bashros2 launch shutter_traj shutter_traj.launch.py robot_version:=4.1
Terminal 3 — Run your visual emotion node:Bashros2 run shutter_emotion visual.py
(Or directly via python3 ~/ros2_ws/src/shutter-emotion/src/visual/scripts/visual.py.)Terminal 4 — Verify /affect/visual is publishing live [valence, arousal] scores:   Bashros2 topic echo /affect/visual


_PART2_
Go to ~/ros2_ws/src and clone your repo:

Bash
cd ~/ros2_ws/src
git clone git@github.com:shreeya-m/shutter-emotion.git
(If SSH keys aren't set up on the lab laptop, use HTTPS instead: git clone [https://github.com/shreeya-m/shutter-emotion.git](https://github.com/shreeya-m/shutter-emotion.git).)

Create and build emotion_interfaces inside ~/ros2_ws/src:
Run the ros2 pkg create + CMakeLists.txt + package.xml commands right there in ~/ros2_ws/src.

Optional — only if you want ros2 run shutter_emotion visual.py to work (and if you're allowed to add package.xml / setup.py to the repo):
Add package.xml and setup.py inside ~/ros2_ws/src/shutter-emotion/ and run:

Bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select emotion_interfaces shutter_emotion
source ~/.bashrc
(If your repo structure shouldn't have setup.py added to the root, just run colcon build --symlink-install --packages-select emotion_interfaces, source ~/.bashrc, and execute python3 ~/ros2_ws/src/shutter-emotion/src/visual/scripts/visual.py directly—both give you the exact same git pull workflow inside ~/ros2_ws/src/shutter-emotion.)


_PART3_
Step 1: Build emotion_interfaces (One-Time Setup)If you haven't built emotion_interfaces in ~/ros2_ws yet, run:Bashcd ~/ros2_ws/src
ros2 pkg create --build-type ament_cmake emotion_interfaces --dependencies std_msgs
mkdir -p ~/ros2_ws/src/emotion_interfaces/msg

printf "float32 valence\nfloat32 arousal\n" > ~/ros2_ws/src/emotion_interfaces/msg/VisualScore.msg
printf "bool audio_detected\nfloat32 valence\nfloat32 arousal\n" > ~/ros2_ws/src/emotion_interfaces/msg/AudioScore.msg

cat << 'EOF' > ~/ros2_ws/src/emotion_interfaces/CMakeLists.txt
cmake_minimum_required(VERSION 3.8)
project(emotion_interfaces)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VisualScore.msg"
  "msg/AudioScore.msg"
  DEPENDENCIES std_msgs
)

ament_package()
EOF

cat << 'EOF' > ~/ros2_ws/src/emotion_interfaces/package.xml
<?xml version="1.0"?>
<package format="3">
  <name>emotion_interfaces</name>
  <version>0.0.1</version>
  <description>Custom emotion messages for Shutter</description>
  <maintainer email="shreeya.musyaju@yale.edu">Shreeya Musyaju</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <depend>std_msgs</depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export><build_type>ament_cmake</build_type></export>
</package>
EOF

cd ~/ros2_ws
colcon build --symlink-install --packages-select emotion_interfaces
source ~/ros2_ws/install/setup.bash
Step 2: Launch Shutter in RViz Simulation (Terminal 1)Check the exact simulation launch file inside shutter-ros2 (typically shutter_sim or shutter_bringup with use_sim_time / fake hardware, or MoveIt demo):Bashls ~/ros2_ws/src/shutter-ros2/*/launch/
Usually one of these launches Shutter's 3D arm model in RViz without physical motors:Bash# Option A: MoveIt / trajectory simulation with RViz
ros2 launch shutter_traj shutter_traj.launch.py robot_version:=4.1 use_fake_hardware:=true
(Or if shutter_bringup has a display.launch.py / sim.launch.py in the ls output above, launch that so the Shutter 3D model appears in RViz.)Step 3: Start Your Visual Node (Terminal 2)Run visual.py and watch for your startup making sure ... prints:Bashsource ~/ros2_ws/install/setup.bash
python3 ~/cp459/shutter-emotion/src/visual/scripts/visual.py
You should immediately see:Plaintextmaking sure msg imported: emotion_interfaces.msg.VisualScore
making sure checkpoint path resolved: .../src/visual/model/resnet50_omg_visual_va_polarity_balanced.pth
making sure checkpoint exists: True
making sure model loaded with head shape: (2, 256)
making sure publisher ready: /affect/visual
making sure subscriber ready: /camera/camera/color/image_raw
Step 4: Feed Camera Frames to /camera/camera/color/image_raw (Terminal 3)Since there is no RealSense camera attached yet, publish images to /camera/camera/color/image_raw using either method below:   Option A — Test with real face images from your OMG validation frames (best check that predictions actually change with facial expression!):Bashpython3 -c '
import glob, time, cv2, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

rclpy.init()
node = Node("fake_cam")
pub = node.create_publisher(Image, "/camera/camera/color/image_raw", 10)
bridge = CvBridge()
imgs = sorted(glob.glob("/home/sm3532/**/*.jpg", recursive=True)) or []
frame = cv2.imread(imgs[0]) if imgs else (128 * __import__("numpy").ones((480, 640, 3), dtype="uint8"))
while rclpy.ok():
    msg = bridge.cv2_to_imgmsg(frame, encoding="bgr8")
    msg.header.stamp = node.get_clock().now().to_msg()
    pub.publish(msg)
    time.sleep(0.1)
'
Option B — Quick one-liner dummy frame stream (if running headless on zebra without a display):Bashros2 topic pub -r 10 /camera/camera/color/image_raw sensor_msgs/msg/Image "{height: 224, width: 224, encoding: 'bgr8', step: 672}"
Step 5: Verify Live Predictions & Simulated Robot Motion (Terminal 4)Confirm /affect/visual is publishing [valence, arousal] at 10 Hz:   Bashsource ~/ros2_ws/install/setup.bash
ros2 topic echo /affect/visual
You should see live messages streaming every 0.1 seconds:YAMLvalence: 0.1842
arousal: 0.1125
---
Test moving the simulated arm in RViz using the shutter_traj action from OperatingShutter.pdf (which behavior_controller.py will call once fused with /affect/audio):   Bashros2 action send_goal --feedback /shutter_traj/go shutter_traj_interfaces/action/SimpleTrajectory \
"{goal_positions: [0.0, -1.0, 1.0, 0.0]}"
Watch the Shutter arm move smoothly to the target pose in RViz and return error_code: 1 (Planned and finished). 