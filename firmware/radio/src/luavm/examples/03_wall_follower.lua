--[[----------------------------------------------------------------------------
  Example 3 — a reactive behaviour: wall follower.
  Exercises: combined hooks, proximity as a decision input, continuous motor
  control, LEDs as feedback.

  Enable `proximity` and `motors` (done below). Put the robot next to a wall and
  let it follow it.

  Sensor layout: the e-puck2 numbers its proximity sensors starting at the
  FRONT-RIGHT one and continues CLOCKWISE (see the legacy proximity.c):

      8 (front-left)   |   1 (front-right)
          .            |        .
       7 (left)  ----- robot -----  2 (right)
          .                     .
      6 (back-left)           3 (back-right)

  4 and 5 complete the ring (back-right and back-left).

  Proximity values are "how much IR comes back", 0.0 (nothing) .. 1.0 (saturated):
    0.00 - 0.15  nothing within ~15 cm
    0.15 - 0.35  something at medium distance
    0.35 - 0.60  close, a few centimetres
    0.60 - 1.00  right against the sensor
  It is not a metric distance, so the thresholds below are empirical: tune them
  with your hand (the 01_sensors example prints the values).

  There is no state machine. Every update(dt) recomputes a wheel-speed pair from
  the latest proximity sample and sends it, so the motion changes smoothly instead
  of stepping between modes.
----------------------------------------------------------------------------]]--

local S_FRONT_RIGHT = 1
local S_RIGHT = 2
local S_FRONT_LEFT = 8
local S_LEFT = 7

local CRUISE = 0.09    -- forward speed when nothing is in the way, m/s
local MAX_TURN = 0.05  -- largest wheel-speed difference, m/s
local FOLLOW = 0.22    -- strength we aim to keep on the side sensors
local TOO_CLOSE = 0.40 -- above this, steer away from that side
local FRONT_STOP = 0.50-- above this on a front sensor, back off

local prox = nil
local now = 0
local avoid_until = 0
local avoid_turn = 0

local function side(p, a, b)
    return math.max(p[a], p[b])
end

function init()
    print("=== example 3: wall follower ===")
    robot.set_modules({ proximity = true, motors = true })
    robot.movement_settings(0.3, 0.3)   -- gentle accelerations

    robot.on("telemetry:proximity", function(p)
        prox = p
    end)
end

function update(dt)
    now = now + dt
    if prox == nil then return end

    local front_right = prox[S_FRONT_RIGHT]
    local front_left = prox[S_FRONT_LEFT]
    local right = side(prox, S_FRONT_RIGHT, S_RIGHT)
    local left = side(prox, S_FRONT_LEFT, S_LEFT)
    local front = math.max(front_right, front_left)

    -- Something right in front: commit to turning away from the closer side for a
    -- short while (latched, so the robot does not dither left/right).
    if front > FRONT_STOP and now >= avoid_until then
        avoid_until = now + 0.6
        avoid_turn = (left >= right) and -1 or 1   -- wall on the left -> turn right
    end

    local turn
    if now < avoid_until then
        turn = avoid_turn
        robot.set_led(1, true)
    else
        robot.set_led(1, false)

        -- Steering command in [-1, +1]; positive turns LEFT, negative RIGHT
        -- (set_wheels(): a faster left wheel curves left).
        local error = 0
        if right > TOO_CLOSE then error = error + (right - TOO_CLOSE) end  -- too close on the right -> left
        if left > TOO_CLOSE then error = error - (left - TOO_CLOSE) end    -- too close on the left  -> right

        -- Weak attraction: a wall at following distance on ONE side keeps steering
        -- the robot along it. With no wall at all on either side, go straight.
        if left >= FOLLOW and left < TOO_CLOSE then
            error = error - 0.15          -- wall on the left: keep it there (turn right a bit)
        elseif right >= FOLLOW and right < TOO_CLOSE then
            error = error + 0.15          -- wall on the right: keep it there
        end

        turn = math.max(-1, math.min(1, error * 2.5))
    end

    -- Differential drive: a faster left wheel curves LEFT (set_wheels convention).
    local turn_speed = turn * MAX_TURN
    local cruise = (now < avoid_until) and (CRUISE * 0.3) or CRUISE

    robot.set_wheels(cruise + turn_speed, cruise - turn_speed, { synchronous = false })

    robot.set_led(7, turn > 0.1)    -- left LED: turning left
    robot.set_led(3, turn < -0.1)   -- right LED: turning right
end
