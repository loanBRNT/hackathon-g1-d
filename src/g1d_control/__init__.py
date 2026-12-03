"""Control code of the G1-D. Runs on our PC, connected to the robot by Ethernet (DDS); nothing runs on the
robot's computers. Never imports the simulator.

  config   robot description (config/robot.yaml) and deployment profiles (config/sim.yaml, config/real.yaml)
  dds      DDS initialisation with the sim / robot safety rule
  bridge   rt/lowstate reader and rt/lowcmd bridge (pont)
  camera   D435i (USB) or simulated RGB-D stream
"""
