local global = _G
local require = global.require
---@diagnostic disable-next-line: deprecated
local module = global.module

local Object = require("Common.object")
local GamefaceUIWrapper = require("UI.GamefaceUIWrapper")
local logger = require("forgeutils.logger").Get("ForceEditUI", "INFO")

---@class ForceEditUI
local ForceEditUI = module(..., Object.subclass(GamefaceUIWrapper))
local ObjectNew = ForceEditUI.new

function ForceEditUI:new(_fnOnReadyCallback)
    logger:Info("Creating ForceEditUI")
    local oNew = ObjectNew(ForceEditUI)
    local tInitSettings = {
        sViewName = "ForceEditUI",
        sViewAddress = "coui://UIGameface/ForceEdit_Overlay.html",
        bStartEnabled = true,
        fnOnReadyCallback = _fnOnReadyCallback,
        nViewDepth = 0,
        nViewWidth = 1920,
        nViewHeight = 1080,
        bRegisterWrapper = true,
    }
    oNew:Init(tInitSettings)
    return oNew
end

function ForceEditUI:AddListener_ToggleEnabled(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("ForceEdit_ToggleEnabled", 1, _callback, _self)
end

function ForceEditUI:AddListener_RollModeChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("ForceEdit_RollModeChanged", 1, _callback, _self)
end

function ForceEditUI:AddListener_HeartlineChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("ForceEdit_HeartlineChanged", 1, _callback, _self)
end

function ForceEditUI:AddListener_HeartlineAutoChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("ForceEdit_HeartlineAutoChanged", 1, _callback, _self)
end

function ForceEditUI:AddListener_EntrySpeedChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("ForceEdit_EntrySpeedChanged", 1, _callback, _self)
end

function ForceEditUI:AddListener_AutoSpeedChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("ForceEdit_AutoSpeedChanged", 1, _callback, _self)
end

function ForceEditUI:AddListener_SegmentLengthChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("ForceEdit_SegmentLengthChanged", 1, _callback, _self)
end

function ForceEditUI:AddListener_ResetHeadRequested(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("ForceEdit_ResetHeadRequested", 1, _callback, _self)
end

function ForceEditUI:AddListener_ResetPeaksRequested(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("ForceEdit_ResetPeaksRequested", 1, _callback, _self)
end

function ForceEditUI:AddListener_TelemetryCarChanged(_callback, _self)
    ---@diagnostic disable-next-line: undefined-field
    self:AddEventListener("ForceEdit_TelemetryCarChanged", 1, _callback, _self)
end

function ForceEditUI:Show()
    ---@diagnostic disable-next-line: undefined-field
    self:TriggerEventAtNextAdvance("Show")
end

function ForceEditUI:Hide()
    ---@diagnostic disable-next-line: undefined-field
    self:TriggerEventAtNextAdvance("Hide")
end
