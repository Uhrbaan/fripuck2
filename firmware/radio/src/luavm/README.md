The goal of the Lua VM is: 
1. Easy configuration for the robot (does not need to recompile the robot to save changes)
2. Run small scripts on-device or alongside remote instructions for lower latency or not needing wifi
3. Be able to use a REPL to test robot values in real-time.

Ideally, I would also have a copy (or _very_ similar) api to run on the laptop. However, I don't know how useful that would be (except for comparing the latency).

## Scripting
For scripting, I imagine a Löve-2D/Arduino style approach, combined with hooks for more real time applications: 
```lua
--- Runs during initialization phase of the robot.
function init()
    robot.camera.set_resolution(robot.camera.VGA)

    -- Specify hooks to get new data in real-time
    robot.on("telemetry:battery", function(battery)
        if battery < 10 then 
            robot.camera.disable()
        end
    end)
end

--- Runs periodically.
---@param dt number Time passed since last update
function update(dt)
    -- Internal values are update whenever the update function gets called
    if robot.battery < 10 then
        robot.camera.disable()
    end
end
```

## Available hooks

Every sensor is available twice: as a hook (`robot.on("telemetry:x", fn)`, called
once per sample) and as a readable value (`robot.x`, always the latest sample).

| Hook | Value as a hook parameter | `robot.` accessor |
|---|---|---|
| `telemetry:proximity` | table: `[1..8]` = distance 0..1, plus `.distance`, `.reflected`, `.ambient`, `.timestamp` | `robot.prox` |
| `telemetry:ground` | table: `[1..3]` ground, `[4..5]` cliff, `.delta`, `.ambient`, `.timestamp` | `robot.ground` |
| `telemetry:tof` | number, millimetres | `robot.tof` |
| `telemetry:imu` | table: `.acc`, `.gyro`, `.mag` (`{x, y, z}` and `[1..3]`), `.temperature`, `.timestamp` | `robot.imu` |
| `telemetry:encoder` | table: `.left`, `.right`, `.left_forward`, ... per-direction totals | `robot.encoders` |
| `telemetry:selector` | number, 0 to 15 (only fires when the position changes) | `robot.selector` |
| `custom:<topic>` | string payload (see below) | - |

Examples:

```lua
robot.on("telemetry:tof", function(distance)      -- number
    if distance < 200 then robot.set_led(1, true) end
end)

robot.on("telemetry:proximity", function(prox)    -- table
    -- 0.0 = nothing in front, 1.0 = touching
    if prox[1] > 0.4 then print("obstacle ahead") end
end)

robot.on("telemetry:imu", function(imu)
    print(string.format("acc z = %.2f m/s^2", imu.acc.z))
end)
```

`robot.encoders` (and the `telemetry:encoder` hook) exposes the steps the firmware
commanded the stepper motors to take: the e-puck2 has no wheel position feedback.
`left`/`right` are signed positions, while `left_forward`, `left_backward`,
`right_forward` and `right_backward` are running totals (in steps) per direction,
so comparing two samples gives the displacement in between.

```lua
local start
robot.on("telemetry:encoder", function(enc)
    if not start then start = enc.left end
end)
```

Hooks must be registered with their exact name: `"telemetry:to"` is rejected rather
than silently selecting `telemetry:tof`. Registering `nil` unregisters the hook.

Not wired yet: `telemetry:battery` (no driver on the controller) and
`telemetry:volume` (audio levels); `robot.camera` and raw audio are out of scope for
the radio chip.

Runnable examples for every feature live in `examples/` (see `examples/README.md`).

On top of that, the user can extend the communication protocol with the VM using the `Custom` data type. 
This data type features a `.topic` field. A Lua script can hook into `custom:topic` where topic is the custom topic defined in the `Custom.topic` field. This gives access to either a custom object with `.payload` and `.message` fields, or one argument for each if two arguments are provided in the function.
The `custom:` target is only available through hooks.

Similarily, the user can also hook into the repl. In that case, the default repl functionality is diabled, and instead the user direclty communicates with the scripts function until it "un-hooks" from the `repl` target.

For this, a json module is also provided (lua-cjson).

## REPL
If students have access to a REPL over the wifi on their laptop, it can simplify the exploration of the capabilities of the robot.
However, it poses some problems when managing the order of events.
The idea would be to have a queue of instructions, and before running the next `update()` loop, these instructions are executed.

## Script output

Scripts run on the robot, which has no terminal attached: the VM redirects its
output to the host over the same TCP link that carries commands.

- `print(...)` in `init()`, `update()` or any hook is sent as one line per call.
- A runtime error (`init.lua:42: attempt to index a nil value`) is sent as one
  line tagged as an error, so the line and file of the mistake survive the trip.

On the laptop, both are printed as if the script ran locally, as soon as the
script runs: nothing has to be configured. That printing can be turned off, and
the lines can also be collected or handled by your own code:

```python
robot.log_lua = False                   # stop echoing print() to the terminal
robot.set_lua_logs(False)               # the same, as a method
Robot("192.168.2.214", lua_logs=False)  # ... or from the start

@robot.on_console                       # callback(stream, line); stream is 0 (out) or 1 (err)
def show(stream, line):
    print("ROBOT:", line)

robot.console()                         # last 20 lines
robot.wait_console(2.0, contains="ready")
```

Notes on the limits, which are enforced on the robot:

- Output is line-buffered: `print("a" .. b)` costs one packet, and a line longer
  than 180 characters is cut into several lines.
- At most 50 lines per second are sent. Beyond that the extra lines are dropped,
  with a warning logged on the robot. A hook that prints on every sample can
  reach this limit easily: print on state changes, not on every call.
- Errors from the same place (`update()`, a given hook) are reported three times
  in a row before the VM stays quiet, so a broken `update()` does not flood the
  link 20 times a second.

## Limitations
Since lua won't have great performance (except for latency), I don't think it makes much sense to make the entire sensor history that gets sent over SPI to the laptop. 
