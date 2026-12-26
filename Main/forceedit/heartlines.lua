local global = _G
local string = global.string

local Heartlines = {}

Heartlines.DEFAULT = 1.1

local PATTERNS = {
    -- Inverted / Suspended / Flying coasters (rider below track spine)
    { "invert", -1.1 },
    { "suspend", -1.1 },
    { "flying", -1.1 },
    { "flyer", -1.1 },
    { "slc", -1.1 },
    { "b_m_inv", -1.1 },
    { "wing_inv", -1.1 },

    -- Stand-up coasters (higher center of mass)
    { "standup", 1.35 },
    { "stand_up", 1.35 },

    -- Single-rail / RMC Raptor / High Peaks Construction Buzzard (low center of mass above single rail)
    { "raptor", 0.9 },
    { "buzzard", 0.9 },
    { "single_rail", 0.9 },
    { "singlerail", 0.9 },
    { "jersey", 0.9 },

    -- Junior / Family / Mine coasters
    { "junior", 0.9 },
    { "kiddie", 0.85 },
    { "family", 0.95 },
    { "mine", 0.95 },
    { "wildmouse", 0.95 },
    { "mouse", 0.95 },

    -- Alpine / Bobsled / Water
    { "alpine", 0.85 },
    { "bobsled", 0.9 },
    { "water", 1.0 },
    { "log", 0.9 },
}

--- Returns the default heartline offset (in meters, along track +Up) for a given rideType/trainType string.
---@param rideType string?
---@param trainType string?
---@return number
function Heartlines.GetDefault(rideType, trainType)
    local combined = string.lower((rideType or "") .. " " .. (trainType or ""))
    for i = 1, #PATTERNS do
        if string.find(combined, PATTERNS[i][1], 1, true) then
            return PATTERNS[i][2]
        end
    end
    return Heartlines.DEFAULT
end

return Heartlines
