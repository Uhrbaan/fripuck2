--- @module robot
--- The Lua API available to a script running on the radio chip.
---
--- Everything is available twice: as a value (`robot.tof`) and, for anything that
--- changes over time, as a hook (`robot.on("telemetry:tof", fn)`).
---
--- Hooks run in the VM task between two `update(dt)` calls, so they can read and
--- command the robot, but they must return quickly. `update(dt)` runs at 20 Hz.
robot = {}

--- Registers a hook, or unregisters it when `fn` is nil.
--- Available hooks:
---   - `telemetry:proximity`, `telemetry:ground`, `telemetry:tof`, `telemetry:encoder`,
---     `telemetry:selector`, `telemetry:imu`
---   - `custom:<topic>`, for messages sent with `robot.custom(...)` from Python
---@param hook string Exact hook name (see above).
---@param fn fun(value) | nil Function called with the new value on every sample.
on = function(hook, fn)
end

-- ---------------------------------------------------------------------------
-- Sensors (read the latest sample; hooks receive the same objects)
-- ---------------------------------------------------------------------------

--- Distance measured by the front time-of-flight sensor, in millimetres.
---@type integer
robot.tof = 100

--- The eight infrared proximity sensors.
--- `robot.prox[i]` is the reflected value of sensor `i` (1 = front-left, clockwise).
---@class Proximity
---@field reflected integer[] Reflected (IR on) value, index 1..8.
---@field ambient integer[] Ambient (IR off) value, index 1..8.
---@field delta integer[] `ambient - reflected`, grows as an obstacle gets closer.
---@field timestamp integer Sample time in ms since boot (wraps).
---@type Proximity
robot.prox = nil

--- Ground (1..3) and cliff (4..5) sensors. `robot.ground[1]` is the delta of the
--- first ground sensor.
---@class Ground
---@field delta integer[] Ground then cliff deltas, index 1..5.
---@field ambient integer[] Ambient light of the same five sensors.
---@field timestamp integer Sample time in ms since boot (wraps).
---@type Ground
robot.ground = nil

--- The inertial measurement unit.
---@class Vector3
---@field x number X component, also `v[1]`.
---@field y number Y component, also `v[2]`.
---@field z number Z component, also `v[3]`.

---@class Imu
---@field acc Vector3 Acceleration in m/s^2.
---@field gyro Vector3 Angular rate in rad/s.
---@field mag Vector3 Magnetic field in uT (always 0 on this board).
---@field temperature number Degrees Celsius.
---@field timestamp integer Sample time in ms since boot (wraps).
---@type Imu
robot.imu = nil

--- Steps commanded to the stepper motors (there is no wheel position feedback).
--- `left`/`right` are signed positions; `_forward`/`_backward` are running totals
--- that never decrease, so store a sample and subtract it later to measure a move.
---@class Encoders
---@field left integer Signed position of the left wheel in steps.
---@field right integer Signed position of the right wheel in steps.
---@field left_forward integer Total steps commanded forward on the left wheel.
---@field left_backward integer Total steps commanded backward on the left wheel.
---@field right_forward integer Total steps commanded forward on the right wheel.
---@field right_backward integer Total steps commanded backward on the right wheel.
---@type Encoders
robot.encoders = nil

--- Position of the rotary selector, from 0 to 15.
---@type integer
robot.selector = 0

-- ---------------------------------------------------------------------------
-- Modules
-- ---------------------------------------------------------------------------

--- Enables or disables hardware modules. Anything not mentioned keeps its state.
--- Nothing is enabled at boot: call this before using a sensor.
--- Takes a **table argument**: `robot.set_modules({ tof = true, motors = true })`
--- (not `robot.set_modules(tof = true, motors = true)`, which is not valid Lua).
--- Available keys: `mode_selector`, `ir_receiver`, `battery`, `proximity`,
--- `ring_led_1`..`ring_led_7`, `body_led`, `front_led`, `tof`, `imu`, `camera`,
--- `motors`, `ground`, `encoders`, `mic_right`, `mic_left`, `mic_front`, `mic_back`.
--- Each microphone streams a lot of data: enable only the channels you need.
---@param modules table Module name -> boolean.
robot.set_modules = function(modules)
end

-- ---------------------------------------------------------------------------
-- Motion
-- ---------------------------------------------------------------------------

--- Configures the global default acceleration and deceleration for all movements.
-- @tparam number accl Default linear acceleration rate in m/s^2.
-- @tparam number decel Default linear deceleration rate in m/s^2.
robot.movement_settings = function(accl, decel)
end

--- Starts continuous movement at a specific speed.
-- @tparam number speed Target cruising velocity in m/s (negative drives backwards).
-- @tparam[opt] table options Configuration table.
-- @tparam[opt=INFINITY] number options.distance Distance to travel before stopping.
-- @tparam[opt=INFINITY] number options.radius Turn radius in meters.
-- @tparam[opt] number options.accel Override default acceleration.
-- @tparam[opt] number options.decel Override default deceleration.
-- @tparam[opt=false] boolean options.synchronous Block execution until motion completes.
-- @tparam[opt=false] boolean options.notify Trigger a notification when finished.
robot.drive = function(speed, options)
end

--- Moves the robot in a straight line for a specified distance.
-- @tparam number distance Distance to travel in meters.
-- @tparam number speed Target cruising velocity in m/s.
-- @tparam[opt] table options Configuration table (accel, decel, synchronous, notify).
robot.move = function(distance, speed, options)
end

--- Turns the robot in-place by a specific angle.
-- @tparam number radians Angle to turn (positive for left, negative for right).
-- @tparam number speed Turn speed in m/s (linear speed of the wheels).
-- @tparam[opt] table options Configuration table (accel, decel, synchronous, notify).
robot.turn = function(radians, speed, options)
end

--- Moves the robot along an arc.
-- @tparam number distance Length of the arc to travel in meters.
-- @tparam number radius Turn radius in meters (positive for left, negative for right).
-- @tparam[opt] table options Configuration table.
-- @tparam[opt=0.1] number options.speed Movement speed in m/s (required if not set).
-- @tparam[opt] number options.accel Override default acceleration.
-- @tparam[opt] number options.decel Override default deceleration.
-- @tparam[opt=false] boolean options.synchronous Block execution until motion completes.
-- @tparam[opt=false] boolean options.notify Trigger a notification when finished.
robot.arc = function(distance, radius, options)
end

--- Drives the robot by setting individual wheel velocities directly.
-- Translates wheel speeds into a continuous trajectory command.
-- @tparam number left Target velocity of the left wheel in m/s.
-- @tparam number right Target velocity of the right wheel in m/s.
-- @tparam[opt] table options Configuration table (distance, accel, decel, synchronous, notify).
robot.set_wheels = function(left, right, options)
end

-- ---------------------------------------------------------------------------
-- LEDs and sound
-- ---------------------------------------------------------------------------

--- Sets one LED. `target` is 1..8, "front", "body" or "all"; the RGB LEDs (2, 4, 6,
--- 8) take `{r, g, b}` or `{r, g, b, intensity}`, the binary ones a boolean.
-- @tparam integer|string target LED identifier.
-- @tparam boolean|table value State or RGB colour.
robot.set_led = function(target, value)
end

--- Sets several LEDs at once: `{ [2] = {255, 0, 0}, front = true }`.
-- @tparam table leds Map of LED identifier to state or colour.
robot.set_leds = function(leds)
end

--- Plays a melody written in Music Macro Language, e.g. `"T150 O5 L8 do re mi"`.
-- @tparam string mml Score.
robot.play = function(mml)
end

return robot
