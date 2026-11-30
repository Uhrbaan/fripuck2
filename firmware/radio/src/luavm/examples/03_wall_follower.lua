--[[----------------------------------------------------------------------------
  Example 3 — a reactive behaviour: wall follower.
  Exercises: combined hooks, proximity as a decision input, motors, LEDs as feedback.

  Enable `proximity` and `motors`. Place the robot next to a wall and let it follow.
----------------------------------------------------------------------------]]--

local FRONT_LEFT = 1      -- sensor indices, 1 = front-left, clockwise
local FRONT_RIGHT = 8
local SIDE_LEFT = 2
local SIDE_RIGHT = 7
local THRESHOLD = 2500    -- reflected value above which an obstacle is "close"

local prox = nil
local blocked_until = 0
local now = 0

local function left_min() return math.min(prox[FRONT_LEFT], prox[SIDE_LEFT]) end
local function right_min() return math.min(prox[FRONT_RIGHT], prox[SIDE_RIGHT]) end

function init()
    print("=== example 3: wall follower ===")
    robot.set_modules({proximity = true, motors = true})
    robot.movement_settings(0.5, 1.0)

    robot.on("telemetry:proximity", function(p)
        prox = p
    end)
end

function update(dt)
    now = now + dt
    if prox == nil or now < blocked_until then return end

    if left_min() > THRESHOLD then
        -- Wall on the left: veer right, keep a little distance.
        robot.set_wheels(0.08, 0.04)
        robot.set_led(3, false)
        robot.set_led(7, true)
    elseif right_min() > THRESHOLD then
        robot.set_wheels(0.04, 0.08)
        robot.set_led(3, true)
        robot.set_led(7, false)
    else
        -- Nothing close: go straight.
        robot.set_wheels(0.08, 0.08)
        robot.set_led(1, true)
    end

    -- Something right in front: stop and back away for half a second.
    if math.min(prox[FRONT_LEFT], prox[FRONT_RIGHT]) > THRESHOLD then
        robot.set_wheels(-0.05, -0.05)
        robot.set_led(1, true)
        blocked_until = now + 0.5
        print("obstacle: backing off")
    end
end
