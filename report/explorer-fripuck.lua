local NORM_SPEED, MAX_PROX = 0.15, 0.5
local W = {4, 4, 2, -2}
local W_SUM = 0
for _, w in ipairs(W) do W_SUM = W_SUM + w end

function init()
    robot.set_modules({ proximity = true, motors = true })
    print("braitenberg explorer started")
end

function update(dt)
    local p = robot.proximity
    if p == nil then return end          -- no sample yet (or module off)

    local pR, pL = 0, 0
    for i = 1, 4 do                      -- p[1..4] right, p[8..5] left
        pR = pR + W[i] * p[i]
        pL = pL + W[i] * p[9 - i]
    end
    pR, pL = pR / W_SUM, pL / W_SUM

    robot.set_wheels(NORM_SPEED * (1 - pR / MAX_PROX),
                     NORM_SPEED * (1 - pL / MAX_PROX))
end