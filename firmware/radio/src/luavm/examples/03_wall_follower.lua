--[[----------------------------------------------------------------------------
  Continuous Reactive Wall Follower (e-puck2)
  Smooth proportional wall tracking + continuous front obstacle avoidance,
  with no timers, state latches, or step jumps.
----------------------------------------------------------------------------]] --
local S_FRONT_RIGHT = 1
local S_RIGHT = 2
local S_LEFT = 7
local S_FRONT_LEFT = 8

local CRUISE = 0.09 -- nominal forward speed, m/s
local MIN_SPEED = -0.02 -- allows slight reverse if nose-to-wall
local MAX_TURN = 0.055 -- max wheel-speed offset, m/s

local TARGET_IR = 0.28 -- desired IR reading at following distance
local WALL_GAIN = 2.6 -- proportional gain for wall distance error
local FRONT_GAIN = 3.2 -- repulsion gain for front sensors
local FRONT_SOFT = 0.18 -- IR level where front avoidance begins easing in
local SIDE_ACTIVE = 0.10 -- IR level where side wall tracking eases in

local prox = nil

local function clamp(x, lo, hi)
    if x < lo then
        return lo
    end
    if x > hi then
        return hi
    end
    return x
end

local function smoothstep(edge0, edge1, x)
    if edge0 == edge1 then
        return (x >= edge1) and 1.0 or 0.0
    end
    local t = clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)
end

-- Weighted side reading giving extra weight to the forward-angled sensor
local function side_signal(p, front_idx, side_idx)
    local f = p[front_idx] or 0.0
    local s = p[side_idx] or 0.0
    return clamp(0.65 * f + 0.85 * s, 0.0, 1.0)
end

function init()
    print("=== continuous wall follower ===")
    robot.set_modules({
        proximity = true,
        motors = true
    })
    robot.movement_settings(0.4, 0.4)

    robot.on("telemetry:proximity", function(p)
        prox = p
    end)
end

function update(dt)
    if prox == nil then
        return
    end
    -- Guard against large dt spikes while keeping integration continuous
    local safe_dt = clamp(dt or 0.05, 0.001, 0.2)
    local _ = safe_dt

    local fr = prox[S_FRONT_RIGHT] or 0.0
    local fl = prox[S_FRONT_LEFT] or 0.0
    local left_sig = side_signal(prox, S_FRONT_LEFT, S_LEFT)
    local right_sig = side_signal(prox, S_FRONT_RIGHT, S_RIGHT)

    -- Smooth presence weights in [0, 1] for each side (no hard threshold jumps)
    local w_left = smoothstep(SIDE_ACTIVE, TARGET_IR + 0.15, left_sig)
    local w_right = smoothstep(SIDE_ACTIVE, TARGET_IR + 0.15, right_sig)
    local w_sum = w_left + w_right

    -- Positive error = steer left; negative error = steer right.
    -- If reading > TARGET_IR (too close to left wall), (TARGET_IR - left_sig) < 0 -> turns right.
    -- If reading < TARGET_IR (too far from left wall), (TARGET_IR - left_sig) > 0 -> turns left.
    local left_err = TARGET_IR - left_sig
    local right_err = -(TARGET_IR - right_sig) -- mirror sign for right wall

    local wall_steer = 0.0
    if w_sum > 1e-6 then
        wall_steer = ((w_left * left_err) + (w_right * right_err)) / w_sum * WALL_GAIN
    end

    -- Smooth front obstacle avoidance: steers away from whichever front sensor is higher
    local front_max = math.max(fl, fr)
    local front_factor = smoothstep(FRONT_SOFT, 0.75, front_max)
    local front_asym = fl - fr -- > 0 obstacle more on left -> turn right (< 0)
    local front_steer = -front_asym * FRONT_GAIN * (0.35 + 0.65 * front_factor)

    local turn = clamp(wall_steer + front_steer, -1.0, 1.0)

    -- Smoothly reduce forward speed as front proximity rises
    local speed_scale = 1.0 - 0.85 * front_factor
    local forward_speed = MIN_SPEED + (CRUISE - MIN_SPEED) * clamp(speed_scale, 0.0, 1.0)
    -- Also ease speed gently during sharp turns
    forward_speed = forward_speed * (1.0 - 0.25 * math.abs(turn))

    local turn_offset = turn * MAX_TURN
    local left_wheel = forward_speed + turn_offset
    local right_wheel = forward_speed - turn_offset

    robot.set_wheels(left_wheel, right_wheel, {
        synchronous = false
    })

    -- Continuous LED feedback (if set_led accepts intensity; falls back cleanly to bool)
    local left_turn_amt = clamp(turn, 0.0, 1.0)
    local right_turn_amt = clamp(-turn, 0.0, 1.0)
    pcall(robot.set_led, 7, left_turn_amt)
    pcall(robot.set_led, 3, right_turn_amt)
    pcall(robot.set_led, 1, front_factor)
end
