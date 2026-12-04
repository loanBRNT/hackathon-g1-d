"""Control code of the G1-D, run on our PC connected to the robot by Ethernet (never imports the simulator).

Nothing runs on the robot's computers.

  config        robot description (config/robot.yaml) and deployment profiles (config/sim.yaml, config/real.yaml)
  dds           DDS initialisation with the sim / robot safety rule
  bridge        rt/lowstate reader and rt/lowcmd bridge (pont)
  camera        robot's image streams (read only), D435i on USB, or simulator
  localization  crate pose from the pose service (perception/)
  grasp         grasp poses on the crate walls
  transforms    4x4 transforms, camera mount
"""
