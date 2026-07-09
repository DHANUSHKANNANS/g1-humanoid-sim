import time
from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber, ChannelFactoryInitialize
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
from unitree_sdk2py.utils.crc import CRC

# Actuator index for left_shoulder_pitch, from your sensor dump
LEFT_SHOULDER_PITCH = 15

ChannelFactoryInitialize(1, "lo")  # domain_id=1, interface="lo" — matches your config.yaml

pub = ChannelPublisher("rt/lowcmd", LowCmd_)
pub.Init()

crc = CRC()
cmd = unitree_hg_msg_dds__LowCmd_()

# Initialize all 29 motors to hold position with mild stiffness
for i in range(29):
    cmd.motor_cmd[i].mode = 1     # position control mode
    cmd.motor_cmd[i].q = 0.0      # target position
    cmd.motor_cmd[i].dq = 0.0     # target velocity
    cmd.motor_cmd[i].kp = 40.0    # position gain
    cmd.motor_cmd[i].kd = 1.0     # velocity gain
    cmd.motor_cmd[i].tau = 0.0    # feedforward torque

print("Holding position for 2 seconds...")
for _ in range(200):
    cmd.crc = crc.Crc(cmd)
    pub.Write(cmd)
    time.sleep(0.01)

print("Moving left shoulder pitch...")
for step in range(200):
    target = 0.6 * (step / 200.0)  # ramp up to 0.6 radians
    cmd.motor_cmd[LEFT_SHOULDER_PITCH].q = target
    cmd.crc = crc.Crc(cmd)
    pub.Write(cmd)
    time.sleep(0.01)

print("Done. Holding final position.")
time.sleep(2)
