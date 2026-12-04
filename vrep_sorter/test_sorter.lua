local sorter = require("vrep_sorter.sorter")
local moves = {}
local function set_position(lane, position)
    moves[#moves + 1] = {lane, position}
end
local function step(last, color, occupied, exit)
    return sorter.step(last, color, occupied, exit, set_position, 0, 1)
end
local lanes = {"red", "green", "blue"}
for index, lane in ipairs(lanes) do
    moves = {}
    local rgb = {0, 0, 0}
    rgb[index] = 1
    local last = step(nil, rgb, {}, false)
    assert(last == lane and #moves == 0)
    last = step(last, {0, 0, 0}, {[lane] = true}, false)
    assert(last == lane and #moves == 1 and moves[1][1] == lane and moves[1][2] == 1)
    last = step(last, {0, 0, 0}, {}, true)
    assert(last == nil and #moves == 4)
    for i, name in ipairs(lanes) do
        assert(moves[i + 1][1] == name and moves[i + 1][2] == 0)
    end
end
moves = {}
assert(step(nil, {1, 1, 0}, {red = true}, false) == nil and #moves == 0)
assert(step(nil, {0, 1, 0}, {blue = true}, false) == "green" and #moves == 0)
assert(step("red", {0, 0, 0}, {red = true}, true) == nil and #moves == 4)
moves = {}
assert(step(nil, {1, 0, 0}, {red = 0}, 0) == "red" and #moves == 0)
assert(step(nil, {1, 0, 0}, {red = -1}, 0) == "red" and #moves == 0)
assert(step(nil, {1, 0, 0}, {red = 1}, 0) == "red" and #moves == 1)
assert(step("red", {0, 0, 0}, {}, 1) == nil and #moves == 4)
print("V-REP sorter: three lanes, ties, mismatched gates and exit reset passed")
