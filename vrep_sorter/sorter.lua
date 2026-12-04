-- Sensor decision from the original CoppeliaSim callback, separated from scene handles.
-- The caller retains the color across frames. Distances are the scene's joint limits.
local sorter = {}

function sorter.step(previous, rgb, proximity, exit_detected, set_position, retracted, extended)
    local color = previous
    local red, green, blue = rgb[1], rgb[2], rgb[3]
    if red > green and red > blue then
        color = "red"
    elseif green > blue and green > red then
        color = "green"
    elseif blue > green and blue > red then
        color = "blue"
    end
    if color and proximity[color] then
        set_position(color, extended)
    end
    if exit_detected then
        for _, lane in ipairs({"red", "green", "blue"}) do
            set_position(lane, retracted)
        end
        color = nil
    end
    return color
end

return sorter
