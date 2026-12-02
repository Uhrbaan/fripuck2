local timer = 0
local current_led = 1

function init()
    print("Hello world, from Lua ! 🌛")
    print("Robot object: ")
    for key, value in pairs(robot) do
        print(key, value)
    end

    robot.set_modules({
        proximity = true,
        motors = true
    })

    robot.on("telemetry:proximity", function(p)
        robot.set_leds({
            [1] = p[1] > 0.5,
            [2] = p[2] > 0.5,
            [3] = p[3] > 0.5,
            [4] = p[4] > 0.5,
            [5] = p[5] > 0.5,
            [6] = p[6] > 0.5,
            [7] = p[7] > 0.5,
            [8] = p[8] > 0.5
        })
    end)
end

function update(dt)
end
