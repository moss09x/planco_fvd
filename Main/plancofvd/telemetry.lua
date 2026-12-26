local global = _G
---@diagnostic disable-next-line: undefined-field
local api = global.api
local math = global.math
local pcall = global.pcall
local require = global.require

local Vec3 = require("plancofvd.math.vec3")

local Telemetry = {}
Telemetry.__index = Telemetry

Telemetry.GRAVITY = 9.81
Telemetry.CAR_FRONT = "front"
Telemetry.CAR_MID = "mid"
Telemetry.CAR_BACK = "back"

function Telemetry.new()
    local self = global.setmetatable({}, Telemetry)
    self.carMode = Telemetry.CAR_MID
    self:Reset()
    return self
end

function Telemetry:Reset()
    self.active = false
    self.prevPos = nil
    self.prevVel = nil
    self.vertG = 1.0
    self.latG = 0.0
    self.longG = 0.0
    self.speed = 0.0
    self.maxVertG = 1.0
    self.minVertG = 1.0
    self.maxLatG = 0.0
    self.maxSpeed = 0.0
    self.measuredTrainLength = nil
    self.sampleCount = 0
end

function Telemetry:ResetPeaks()
    self.maxVertG = self.vertG
    self.minVertG = self.vertG
    self.maxLatG = math.abs(self.latG)
    self.maxSpeed = self.speed
end

function Telemetry:SetCarMode(mode)
    if mode == Telemetry.CAR_FRONT or mode == Telemetry.CAR_MID or mode == Telemetry.CAR_BACK then
        if self.carMode ~= mode then
            self.carMode = mode
            self.prevPos = nil
            self.prevVel = nil
            self.sampleCount = 0
        end
    end
end

--- Pure-Lua heartline telemetry step from a sampled car spine frame + heartline offset.
--- Uses finite-difference acceleration at P_heart = spinePos + heartline * U with light
--- exponential smoothing so frame-rate jitter doesn't create false spikes.
---@param spinePos table { x, y, z }
---@param F table { x, y, z }
---@param R table { x, y, z }
---@param U table { x, y, z }
---@param speed number
---@param heartline number
---@param dt number
function Telemetry:StepSample(spinePos, F, R, U, speed, heartline, dt)
    if dt == nil or dt <= 0.0005 or dt > 0.25 then
        self.prevPos = nil
        self.prevVel = nil
        return
    end

    local h = heartline or 0.0
    local heartPos = {
        x = spinePos.x + U.x * h,
        y = spinePos.y + U.y * h,
        z = spinePos.z + U.z * h,
    }

    self.speed = speed or 0.0
    self.active = true

    if self.prevPos == nil then
        self.prevPos = heartPos
        self.prevVel = nil
        return
    end

    -- Detect teleport / train respawn (large jump inconsistent with speed)
    local disp = Vec3.sub(heartPos, self.prevPos)
    local dispLen = Vec3.len(disp)
    local maxExpected = math.max(5.0, (math.abs(self.speed) + 15.0) * dt * 2.5)
    if dispLen > maxExpected then
        self.prevPos = heartPos
        self.prevVel = nil
        return
    end

    local vel = {
        x = disp.x / dt,
        y = disp.y / dt,
        z = disp.z / dt,
    }

    if self.prevVel == nil then
        self.prevPos = heartPos
        self.prevVel = vel
        return
    end

    local ax = (vel.x - self.prevVel.x) / dt
    local ay = (vel.y - self.prevVel.y) / dt
    local az = (vel.z - self.prevVel.z) / dt

    -- Felt G = (a_heart - g_vec) / g, where g_vec = (0, -9.81, 0)
    local rawVertG = (ax * U.x + (ay + Telemetry.GRAVITY) * U.y + az * U.z) / Telemetry.GRAVITY
    local rawLatG = (ax * R.x + (ay + Telemetry.GRAVITY) * R.y + az * R.z) / Telemetry.GRAVITY
    local rawLongG = (ax * F.x + (ay + Telemetry.GRAVITY) * F.y + az * F.z) / Telemetry.GRAVITY

    -- Guard against extreme numerical glitches on frame hitches
    if rawVertG ~= rawVertG or math.abs(rawVertG) > 25.0 or math.abs(rawLatG) > 25.0 then
        self.prevPos = heartPos
        self.prevVel = vel
        return
    end

    -- Time-constant exponential smoothing (tau = 0.035s) for crisp yet jitter-free readouts
    local alpha = 1.0 - math.exp(-dt / 0.035)
    if self.sampleCount == 0 then
        self.vertG = rawVertG
        self.latG = rawLatG
        self.longG = rawLongG
    else
        self.vertG = self.vertG + alpha * (rawVertG - self.vertG)
        self.latG = self.latG + alpha * (rawLatG - self.latG)
        self.longG = self.longG + alpha * (rawLongG - self.longG)
    end

    self.sampleCount = self.sampleCount + 1

    -- Only record peaks once the train is actually moving (> 2 m/s) and warmed up
    if self.sampleCount >= 3 and math.abs(self.speed) > 2.0 then
        if self.vertG > self.maxVertG then self.maxVertG = self.vertG end
        if self.vertG < self.minVertG then self.minVertG = self.vertG end
        if math.abs(self.latG) > self.maxLatG then self.maxLatG = math.abs(self.latG) end
        if math.abs(self.speed) > self.maxSpeed then self.maxSpeed = math.abs(self.speed) end
    end

    self.prevPos = heartPos
    self.prevVel = vel
end

--- Samples the live test train on trackEntity from Planet Coaster 2 and updates heartline telemetry.
---@param trackEntity any
---@param heartline number
---@param dt number
---@param preferredTrainID any?
---@return boolean active
function Telemetry:PollPC2Train(trackEntity, heartline, dt, preferredTrainID)
    if (trackEntity == nil and preferredTrainID == nil) or api == nil or api.world == nil then
        self.active = false
        return false
    end

    local ok, active = pcall(function()
        local worldAPI = api.world.GetWorldAPIs()
        if worldAPI == nil or worldAPI.trackedrides == nil then
            return false
        end
        local tr = worldAPI.trackedrides

        local trainID = preferredTrainID
        if trainID == nil or trainID == 0 or trainID == api.entity.NullEntityID then
            if trackEntity == nil then
                return false
            end
            local tTrains = tr:GetAllTrainsOnTrackedRide(trackEntity)
            if tTrains == nil or #tTrains < 1 then
                return false
            end
            trainID = tTrains[1]
        end

        if trainID == nil or trainID == 0 or trainID == api.entity.NullEntityID then
            return false
        end

        local tCars = tr:GetCarsInTrain(trainID)
        if tCars == nil or #tCars < 1 then
            return false
        end

        -- Collect valid on-track cars
        local validCars = {}
        for i = 1, #tCars do
            local carID = tCars[i]
            if carID ~= nil and carID ~= api.entity.NullEntityID and tr:GetCarIsOnTrack(carID) then
                validCars[#validCars + 1] = carID
            end
        end

        if #validCars == 0 then
            return false
        end

        -- Measure physical train length from front car to back car when multiple cars are on track
        if #validCars >= 2 and self.measuredTrainLength == nil then
            local locF = tr:GetCarFrontTrackLocation_Display(validCars[1])
            local locB = tr:GetCarFrontTrackLocation_Display(validCars[#validCars])
            if locF ~= nil and locB ~= nil then
                local tfF = locF:GetLocationTransform()
                local tfB = locB:GetLocationTransform()
                if tfF ~= nil and tfB ~= nil then
                    local pf, pb = tfF:GetPos(), tfB:GetPos()
                    local dx = pf:GetX() - pb:GetX()
                    local dy = pf:GetY() - pb:GetY()
                    local dz = pf:GetZ() - pb:GetZ()
                    local span = math.sqrt(dx * dx + dy * dy + dz * dz)
                    if span > 0.5 and span < 80.0 then
                        -- Scale by N/(N-1) to include front/rear car overhang beyond bogie span
                        self.measuredTrainLength = span * (#validCars / (#validCars - 1))
                    end
                end
            end
        end

        local idx
        if self.carMode == Telemetry.CAR_FRONT then
            idx = 1
        elseif self.carMode == Telemetry.CAR_BACK then
            idx = #validCars
        else
            idx = math.max(1, math.floor((#validCars + 1) / 2))
        end

        local chosenCar = validCars[idx]
        local speed = tr:GetCarTrackSpeed(chosenCar) or 0.0
        local trackLoc = tr:GetCarFrontTrackLocation_Display(chosenCar)
        if trackLoc == nil then
            return false
        end
        local locTrans = trackLoc:GetLocationTransform()
        if locTrans == nil then
            return false
        end

        local Quaternion = require("Quaternion")
        local p = locTrans:GetPos()
        local q = Quaternion.FromYawPitchRoll(locTrans:GetRotation():ToYawPitchRoll())
        local fv = q:GetF()
        local rv = q:GetR()
        local uv = q:GetU()

        self:StepSample(
            { x = p:GetX(), y = p:GetY(), z = p:GetZ() },
            { x = fv:GetX(), y = fv:GetY(), z = fv:GetZ() },
            { x = rv:GetX(), y = rv:GetY(), z = rv:GetZ() },
            { x = uv:GetX(), y = uv:GetY(), z = uv:GetZ() },
            speed,
            heartline,
            dt
        )
        return true
    end)

    if not ok or not active then
        if self.active then
            self.active = false
            self.prevPos = nil
            self.prevVel = nil
        end
        return false
    end

    return true
end

return Telemetry
