#include "TFMini_I2C.hpp"
#include <px4_platform_common/posix.h>
#include <lib/parameters/param.h>

using namespace time_literals;

static constexpr uint8_t  REG_DATA_START  = 0x00;   // DIST_L
static constexpr uint8_t  BYTES_PER_FRAME = 8;      // DIST(2), AMP(2), TEMP(2), TICK(2)

TFMini_I2C::TFMini_I2C(int bus, uint8_t addr)
: device::I2C(
    DRV_DIST_DEVTYPE_TFMINI, "tfmini_i2c",
    bus, addr,                      // địa chỉ 7-bit (0x10 mặc định)
    400000                          // tần số (400 kHz)
  )
{
    // _retries = 3; // Nếu nhánh của bạn có biến này thì có thể bật; nếu báo lỗi, hãy comment như ở đây.
}

int TFMini_I2C::init()
{
    if (device::I2C::init() != PX4_OK) {
        PX4_ERR("I2C init failed");
        return PX4_ERROR;
    }

    // Nếu nhánh của bạn có API set_bus_frequency, mở 400kHz; nếu không, safely ignore.
    #ifdef I2C_SPEED_FAST_400KHZ
    set_bus_frequency(I2C_SPEED_FAST_400KHZ);
    #endif

    // Probe: đọc thử 8 byte đầu, nếu fail thì coi như không có thiết bị
    uint8_t reg = REG_DATA_START;
    uint8_t buf[BYTES_PER_FRAME] {};
    if (transfer(&reg, 1, buf, BYTES_PER_FRAME) != PX4_OK) {
        PX4_ERR("probe read failed");
        return PX4_ERROR;
    }

    _load_params();
    return PX4_OK;
}

void TFMini_I2C::_load_params()
{
    // Dùng lại tham số của module TFmini UART để set range/FOV nhất quán
    int32_t hw = 1; // TFMINI

    param_t phw = param_find("SENS_TFMINI_HW");
    if (phw != PARAM_INVALID) {
        param_get(phw, &hw);
    }

    switch (hw) {
    default:
    case 1: _min_m = 0.2f; _max_m = 12.0f;  _fov_deg = 2.0f;  break;
    case 2: _min_m = 0.2f; _max_m = 24.0f;  _fov_deg = 2.0f;  break;
    case 3: _min_m = 0.2f; _max_m = 100.0f; _fov_deg = 2.0f;  break;
    }
}

void TFMini_I2C::publish_measurement(uint16_t dist_cm, uint16_t amp, int16_t /*temp_01C*/)
{
    // Lọc khung kém tin cậy: amp quá thấp/cao bất thường
    if (amp == 0xFFFF || amp < 100) return;

    distance_sensor_s msg{};
    msg.timestamp = hrt_absolute_time();
    msg.current_distance = dist_cm * 0.01f; // cm -> m
    msg.min_distance = _min_m;
    msg.max_distance = _max_m;
    msg.variance = 0.02f;
    msg.signal_quality = amp;
    msg.type = distance_sensor_s::MAV_DISTANCE_SENSOR_LASER;
    msg.orientation = distance_sensor_s::ROTATION_DOWNWARD_FACING; // đổi theo lắp đặt
    msg.h_fov = math::radians(_fov_deg);
    msg.v_fov = math::radians(_fov_deg);

    _pub.publish(msg);
}

void TFMini_I2C::measure_once()
{
    uint8_t reg = REG_DATA_START;
    uint8_t b[BYTES_PER_FRAME] {};

    if (transfer(&reg, 1, b, BYTES_PER_FRAME) != PX4_OK) {
        // PX4_WARN("i2c xfer fail");
        return;
    }

    const uint16_t dist_cm = (uint16_t)b[1] << 8 | b[0];
    const uint16_t amp     = (uint16_t)b[3] << 8 | b[2];
    const int16_t  t01C    = (int16_t)((uint16_t)b[5] << 8 | b[4]);
    // const uint16_t tick  = (uint16_t)b[7] << 8 | b[6];

    publish_measurement(dist_cm, amp, t01C);
}

void TFMini_I2C::Run()
{
    while (!_request_stop) {
        measure_once();
        px4_usleep(10000); // ~100 Hz
    }
}

void TFMini_I2C::request_stop()
{
    _request_stop = true;
}

