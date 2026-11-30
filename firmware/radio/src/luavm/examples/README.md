# Lua examples

Scripts exercising the whole VM API. Upload one to a selector slot as `init.lua`
(`robot.upload_file("01_sensors.lua", "init.lua", 1)` writes to slot `1`), then turn
the selector to that position and reset the robot.

| File | Exercises | Needs |
|---|---|---|
| `01_sensors.lua` | every sensor hook and value, `update(dt)`, `robot.selector` | - |
| `02_actuators.lua` | LEDs (binary + RGB), `play()`, all motion calls, encoder deltas | room to move |
| `03_wall_follower.lua` | several hooks together, proximity-driven behaviour, `set_wheels` | wall, floor |

Registration is exact: `robot.on("telemetry:tof", fn)` works, `robot.on("telemetry:to", fn)`
is rejected with an error listing the valid names.

Nothing is enabled at boot, so every example starts with
`robot.set_modules({ ... })` for exactly the modules it uses. Note the braces: the
argument is a table, `robot.set_modules(tof = true)` is a Lua syntax error.
