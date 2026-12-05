from unifr_api_epuck import wrapper

robot = wrapper.get_robot('192.168.2.210')
NORM_SPEED, MAX_PROX = 25, 250
W = [4, 4, 2, -2]

robot.init_sensors()
robot.calibrate_prox()

while robot.go_on():
    p = robot.get_calibrate_prox()
    pR = sum([W[i] * p[i] for i in range(4)]) / sum(W)
    pL = sum([W[i] * p[7 - i] for i in range(4)]) / sum(W)

    sL = NORM_SPEED * (1 - pR / MAX_PROX)
    sR = NORM_SPEED * (1 - pL / MAX_PROX)
    robot.set_speed(sL, sR)

robot.clean_up()