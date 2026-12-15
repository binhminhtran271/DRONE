-- pid_passthrough.lua
-- Chuyển PWM do bộ PID trong ROS tính ra xuống 4 động cơ của x500.
--
--   CH9..CH12 (RC override từ MAVROS) = PWM cho M1..M4 (SERVO1..4)
--   CH13 > 1800                       = bật chế độ PID (ROS chiếm quyền)
--
-- Chỉ ghi đè khi: đang armed, đang ở GUIDED, CH13 bật, CH9..12 hợp lệ.
-- Khi CH13 tắt, ROS ngừng gửi (RC_OVERRIDE_TIME hết hạn), hoặc ai đó đổi mode
-- (vd. phi công gạt sang LAND/LOITER), script không ghi đè nữa và sau
-- TIMEOUT_MS ArduPilot tự điều khiển động cơ trở lại.
-- Xem SOLUTION.md, mục 7.

local RC_PWM_FIRST = 9
local RC_SWITCH    = 13
local SWITCH_ON    = 1800
local NUM_MOTORS   = 4
local TIMEOUT_MS   = 50
local PERIOD_MS    = 5
local PWM_LO, PWM_HI = 1000, 2000

local MODE_GUIDED  = 4   -- ArduCopter

local MAV_INFO, MAV_WARNING = 6, 4

local active = false
local warned_bad = false

local function set_active(on)
  if on ~= active then
    active = on
    gcs:send_text(MAV_INFO, on and "PID: ROS chiem quyen dong co" or "PID: tra quyen cho ArduPilot")
  end
end

function update()
  if not arming:is_armed() or vehicle:get_mode() ~= MODE_GUIDED then
    set_active(false)
    return update, PERIOD_MS
  end

  local sw = rc:get_pwm(RC_SWITCH)
  if sw == nil or sw < SWITCH_ON then
    set_active(false)
    return update, PERIOD_MS
  end

  -- Đọc đủ 4 kênh trước; chỉ ghi đè khi cả 4 hợp lệ (không ghi nửa vời)
  local pwm = {}
  for i = 0, NUM_MOTORS - 1 do
    local v = rc:get_pwm(RC_PWM_FIRST + i)
    if v == nil or v < PWM_LO or v > PWM_HI then
      if not warned_bad then
        gcs:send_text(MAV_WARNING, string.format("PID: CH%d PWM khong hop le", RC_PWM_FIRST + i))
        warned_bad = true
      end
      set_active(false)
      return update, PERIOD_MS
    end
    pwm[i] = v
  end

  for i = 0, NUM_MOTORS - 1 do
    SRV_Channels:set_output_pwm_chan_timeout(i, pwm[i], TIMEOUT_MS)
  end
  warned_bad = false
  set_active(true)
  return update, PERIOD_MS
end

gcs:send_text(MAV_INFO, "PID passthrough script loaded")
return update, 1000
