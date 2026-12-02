sudo usermod -aG dialout $USER
sudo chmod 666 /dev/ttyUSB*

find which all ports :
python3 -c "
from dynamixel_sdk import *
for port in ['/dev/ttyUSB0','/dev/ttyUSB1']:
    p=PortHandler(port); k=PacketHandler(2.0)
    if not p.openPort(): print(port,'cannot open'); continue
    p.setBaudRate(1000000)
    print(port,[i for i in range(1,10) if k.ping(p,i)[1]==0])
"

make sure torque is enabled

Change name of Usb port in launch file

ros2 launch arm_description2 arm.launch.py

ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: ['Revolute1','Revolute2','Revolute3','Revolute4','Revolute5','Revolute6'], points: [{positions: [0.000, 0.000, -0.535, 0.000, 0.000, 0.000], time_from_start: {sec: 4}}]}}" --feedback
