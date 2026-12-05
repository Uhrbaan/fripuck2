import time
from fripuck2 import ConnectionManager, Robot

cm = ConnectionManager()
robot = Robot('192.168.2.214')
robot.connect(cm)
while not robot.connected:
    time.sleep(0.1)

robot.upload_file("explorer-fripuck.lua", "init.lua", 1)
cm.shutdown()