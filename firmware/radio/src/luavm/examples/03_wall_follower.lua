--[[----------------------------------------------------------------------------
  Example 3 — a reactive behaviour: wall follower.
  Exercises: combined hooks, proximity as a decision input, motors, LEDs as feedback.

  Enable `proximity` and `motors`. Place the robot next to a wall and let it follow.

  Proximity values are distances in 0.0 (nothing in front) .. 1.0 (touching).
----------------------------------------------------------------------------]]--

local FRONT_LEFT = 1      -- sensor indices, 1 = front-left, clockwise
local FRONT_RIGHT = 8
local SIDE_LEFT = 2
local SIDE_RIGHT = 7

local FOLLOW = 0.35      -- a wall at this reading is the distance we aim for
local TOO_CLOSE = 0.55   -- closer than this: steer away from that side
local FRONT_BLOCKED = 0.6

local prox = nil
local now = 0
local backing_until = 0

-- Fastest of a set of sensors, so a single noisy sensor does not steer the robot.
local function max_of(...)
    local best = 0
    for _, i in ipairs({...}) do
        if prox[i] > best then best = prox[i] end
    end
    return best
end

function init()
    print("=== example 3: wall follower ===")
    robot.set_modules({ proximity = true, motors = true })
    robot.movement_settings(0.5, 1.0)

    robot.on("telemetry:proximity", function(p)
        prox = p
    end)
end

function update(dt)
    now = now + dt
    if prox == nil then return end

    local front = max_of(FRONT_LEFT, FRONT_RIGHT)
    local left = max_of(FRONT_LEFT, SIDE_LEFT)
    local right = max_of(FRONT_RIGHT, SIDE_RIGHT)

    -- Too close in front: back up briefly, then resume.
    if now < backing_until then
        robot.set_wheels(-0.06, -0.06)
        return
    end
    if front > FRONT_BLOCKED then
        backing_until = now + 0.5
        robot.set_led(1, true)
        print(string.format("obstacle at %.2f: backing off", front))
        return
    end

    robot.set_led(1, front > FOLLOW)

    -- Steer away from whichever side is closer than the target distance.
    if left > TOO_CLOSE and left >= right then
        robot.set_wheels(0.06, 0.03)   -- wall on the left: turn right
        robot.set_led(3, false)
        robot.set_led(7, true)
    elseif right > TOO_CLOSE then
        robot.set_wheels(0.03, 0.06)   -- wall on the right: turn left
        robot.set_led(3, true)
        robot.set_led(7, false)
    elseif left > FOLLOW then
        robot.set_wheels(0.06, 0.045)  -- keep the wall on the left at distance
    else
        robot.set_wheels(0.06, 0.06)   -- nothing nearby: forward
    end
end
