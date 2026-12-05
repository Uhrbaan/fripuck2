import time
from fripuck2 import ConnectionManager, Robot

cm = ConnectionManager()
robot = Robot('192.168.2.212')
robot.connect(cm)
while not robot.connected:
    time.sleep(0.1)

NORM_SPEED, MAX_PROX = 0.15, 0.5  # m/s
W = [4, 4, 2, -2]

robot.set_modules(proximity=True, motors=True)

while robot.connected:
    p = robot.prox.get()
    print(p)
    if p is None:
        continue
    
    pR = sum([W[i] * p[i] for i in range(4)]) / sum(W)
    pL = sum([W[i] * p[7 - i] for i in range(4)]) / sum(W)

    sL = NORM_SPEED * (1 - pR / MAX_PROX)
    sR = NORM_SPEED * (1 - pL / MAX_PROX)
    robot.set_wheels(sL, sR)
    time.sleep(1/20) # 20 instructions per second

cm.shutdown()