import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/aryan/hydrone_workspace/ros2_ws/install/hydrone_tasks'
