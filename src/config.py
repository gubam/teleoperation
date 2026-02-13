class Config:
  # Robot Config
  ip_adress = "169.254.186.2"
  usb_port = '/dev/ttyUSB0'

  # Topic name & Motor ID
  DXL_IDS          = [1, 2, 3, 4, 5, 6, 7]
  JOINT_NAMES = ['Base', 'Shoulder', 'Elbow', 'Wrist_1', 'Wrist_2', 'Wrist_3', 'Gripper']

  # Teleoperation Config
  TELEOP_PORT = '/dev/ttyUSB0'
  BASE_THRES = 0.05
  WRIST_THRES = 0.1