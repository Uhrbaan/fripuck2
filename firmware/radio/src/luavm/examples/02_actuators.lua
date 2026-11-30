--[[----------------------------------------------------------------------------
  Example 2 — LEDs, sound and motion.
  Exercises: set_led / set_leds (binary and RGB), play(), move/turn/arc/set_wheels,
  movement_settings(), and the encoders measuring what the motors did.

  Careful: the robot moves. Put it on the floor with some room.
----------------------------------------------------------------------------]]--

local step = 0
local timer = 0
local start_steps = nil

function init()
    print("=== example 2: actuators ===")
    robot.set_modules({motors = true, encoders = true})

    -- Binary LEDs (1, 3, 5, 7) and RGB LEDs (2, 4, 6, 8)
    robot.set_led("all", false)
    robot.set_led(1, true)                  -- front red LED on
    robot.set_led(2, {255, 0, 0})           -- RGB red
    robot.set_leds({ [4] = {0, 255, 0}, [6] = {0, 0, 255}, body = true })

    robot.play("T140 O5 L8 do re mi fa sol la si > do")
    robot.movement_settings(0.3, 0.3)       -- default accel / decel
end

function update(dt)
    timer = timer + dt
    if timer < 2 then return end         -- let the melody play
    timer = 0

    step = step + 1

    if step == 1 then
        -- robot.encoders is valid as soon as the module is enabled; the counters
        -- start at 0, so this is the reference for the first move.
        start_steps = robot.encoders and robot.encoders.left or 0
        print("forward")
        robot.move(0.2, 0.1, { synchronous = false })

    elseif step == 2 then
        -- Compare with the sample taken before the move: commanded steps.
        local now_steps = robot.encoders and robot.encoders.left or start_steps
        print(string.format("moved %d steps (left wheel)", now_steps - start_steps))
        robot.turn(math.pi / 2, 0.1, { synchronous = false })   -- quarter turn left

    elseif step == 3 then
        robot.arc(0.2, 0.15, { speed = 0.1 })                   -- left arc

    elseif step == 4 then
        robot.set_wheels(0.1, 0.1, { distance = 0.2 })          -- raw wheel speeds

    elseif step == 5 then
        robot.move(-0.1, 0.1)                                  -- backwards

    elseif step == 6 then
        robot.set_leds({ [2] = {0, 255, 0}, front = true })
        robot.play("T200 L16 I2 do do sol sol la la sol")

    elseif step >= 7 then
        robot.drive(0)                                         -- stop
        robot.set_led("all", false)
        print("sequence finished")
        step = 0                                               -- loop again
    end
end
