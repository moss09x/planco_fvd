local global = _G
---@diagnostic disable-next-line: undefined-field
local api = global.api

local DisplayLine = {}
DisplayLine.__index = DisplayLine

function DisplayLine.new()
    local self = global.setmetatable({}, DisplayLine)
    self.volumesAPI = api.world.GetWorldAPIs().volumes
    self.guiShape = self.volumesAPI:CreateDrawingShape()
    self.guiDrawing = self.volumesAPI:AllocDrawingID(self.guiShape)
    self.guiVisual = 6
    self.tPoints = {}
    return self
end

function DisplayLine:SetPoints(tPoints)
    self.tPoints = tPoints or {}
end

function DisplayLine:DrawPoints()
    self:ClearPoints()
    if #self.tPoints < 2 then
        return
    end
    self.volumesAPI:BeginDrawing(self.guiShape, self.guiDrawing)
    for i = 2, #self.tPoints do
        self.volumesAPI:AddDrawingLine(self.guiShape, self.tPoints[i - 1], self.tPoints[i], self.guiVisual)
    end
    self.volumesAPI:EndDrawing(self.guiShape, self.guiDrawing)
end

function DisplayLine:ClearPoints()
    if self.volumesAPI and self.guiShape and self.guiDrawing then
        self.volumesAPI:EraseDrawing(self.guiShape, self.guiDrawing)
    end
end

return DisplayLine
