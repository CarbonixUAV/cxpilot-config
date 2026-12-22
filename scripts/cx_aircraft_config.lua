--[[
Aircraft config logger

Runs once at boot, then exits. Embeds the aircraft configuration XML the
firmware was built from into the dataflash log, so every log records its exact
config, and announces the model/version to the GCS.
--]]

local SCRIPT_NAME = "CX_CONFIG"
local MAV_SEVERITY_INFO = 6
local AIRCRAFT_CONFIG_PATH = "@ROMFS/AircraftConfiguration.xml"

local function send_text(txt)
    gcs:send_text(MAV_SEVERITY_INFO, SCRIPT_NAME .. ": " .. txt)
end

local file = io.open(AIRCRAFT_CONFIG_PATH, "r")
if not file then
    send_text("config file not found")
    return
end
logger:log_file_content(AIRCRAFT_CONFIG_PATH)

local model, model_version
for line in file:lines() do
    model = model or string.match(line, "<model>(.-)</model>")
    model_version = model_version or string.match(line, "<model_version>(.-)</model_version>")
    if model and model_version then
        break
    end
end
file:close()

if model and model_version then
    send_text("config (" .. model .. "_" .. model_version .. ".xml)")
else
    send_text("Incomplete model info in config")
end
