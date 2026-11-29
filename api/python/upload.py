import os
import sys
import time
from src.fripuck2 import ConnectionManager, Robot

# --- Setup Robot ---
cm = ConnectionManager()
robot = Robot("192.168.1.142", history_size=100_000)
robot.connect(cm)    

while not robot.connected:
    time.sleep(1)
    
robot.upload_file("init.lua", "init.lua", 1)
time.sleep(3)