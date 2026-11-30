--[[----------------------------------------------------------------------------
  Example 1 — sensors, hooks and values.
  Exercises: robot.on() for every sensor, robot.<sensor> accessors, update(dt).

  Upload to a selector slot as init.lua and select that slot.
----------------------------------------------------------------------------]]--

local readouts = {}
local hook_counts = {}

local function bump(name)
    hook_counts[name] = (hook_counts[name] or 0) + 1
end

function init()
    print("=== example 1: sensors ===")

    -- Nothing is enabled at boot: ask for what the script uses.
    robot.set_modules({proximity = true, ground = true, tof = true, imu = true, encoders = true})

    -- Proximity: distance 0.0 (far) .. 1.0 (touching), indexed 1..8.
    -- Raw ADC counts remain available as prox.reflected[i] / prox.ambient[i].
    robot.on("telemetry:proximity", function(prox)
        bump("prox")
        if prox[1] > 0.4 then print(string.format("prox 1 = %.2f (close)", prox[1])) end
    end)

    -- Ground: 1..3 are the ground sensors, 4..5 the cliff sensors
    robot.on("telemetry:ground", function(ground)
        bump("ground")
        readouts.cliff = ground[4]
    end)

    -- TOF: the hook receives a plain number (millimetres)
    robot.on("telemetry:tof", function(distance)
        bump("tof")
        readouts.tof = distance
    end)

    -- IMU: vectors expose .x/.y/.z and [1..3]
    robot.on("telemetry:imu", function(imu)
        bump("imu")
        readouts.acc_z = imu.acc.z
        readouts.gyro_z = imu.gyro[3]
        readouts.temperature = imu.temperature
    end)

    -- Encoders: commanded steps, per direction
    robot.on("telemetry:encoder", function(enc)
        bump("enc")
        readouts.left = enc.left
    end)

    print(string.format("selector = %d", robot.selector))
end

function update(dt)
    -- The same data is readable without a hook, as the latest sample.
    print(string.format(
        "tof=%s acc_z=%s cliff=%s left=%s | hooks: prox=%d ground=%d tof=%d imu=%d enc=%d",
        tostring(readouts.tof), tostring(readouts.acc_z), tostring(readouts.cliff), tostring(readouts.left),
        hook_counts.prox or 0, hook_counts.ground or 0, hook_counts.tof or 0,
        hook_counts.imu or 0, hook_counts.enc or 0))
end
