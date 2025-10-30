#include "TFMini_I2C.hpp"
#include <px4_platform_common/posix.h>
#include <lib/parameters/param.h>
#include <lib/drivers/device/device.h>     // ✅ đúng file chứa device_id logic
#include <drivers/drv_sensor.h>
#include <lib/drivers/rangefinder/PX4Rangefinder.hpp>


// Một số bản PX4 cũ (v1.16 trở về trước) chưa có định nghĩa bus type
#ifndef DRV_BUS_TYPE_I2C
# define DRV_BUS_TYPE_ANY  0
# define DRV_BUS_TYPE_I2C  1
# define DRV_BUS_TYPE_SPI  2
# define DRV_BUS_TYPE_UAVCAN 3
# define DRV_BUS_TYPE_SIM  4
# define DRV_BUS_TYPE_TEST 5
# define DRV_BUS_TYPE_UAVCANV1 6
# define DRV_BUS_TYPE_MAVLINK 7
#endif

using namespace time_literals;

using namespace time_literals;

static constexpr uint8_t  REG_DATA_START  = 0x00;
static constexpr uint8_t  BYTES_PER_FRAME = 8;

TFMini_I2C::TFMini_I2C(int bus, uint8_t addr)
: device::I2C(DRV_DIST_DEVTYPE_TFMINI, "tfmini_i2c", bus, addr, 400000),
  _px4_rangefinder(distance_sensor_s::ROTATION_FORWARD_FACING)  // orientation mặc định
{
    switch (addr) {
    case 0x10:
        _px4_rangefinder.set_orientation(distance_sensor_s::ROTATION_FORWARD_FACING);
        break;
    case 0x11:
        _px4_rangefinder.set_orientation(distance_sensor_s::ROTATION_LEFT_FACING);
        break;
    case 0x12:
        _px4_rangefinder.set_orientation(distance_sensor_s::ROTATION_RIGHT_FACING);
        break;
    default:
        _px4_rangefinder.set_orientation(distance_sensor_s::ROTATION_FORWARD_FACING);
        break;
    }
}

int TFMini_I2C::init()
{
    if (device::I2C::init() != PX4_OK) {
        PX4_ERR("I2C init failed");
        return PX4_ERROR;
    }

    // Probe
    uint8_t reg = 0x00;
    uint8_t buf[8] {};
    if (transfer(&reg, 1, buf, 8) != PX4_OK) {
        PX4_ERR("probe failed");
        return PX4_ERROR;
    }

    _load_params();

    // ✅ Tạo Device ID thủ công (chuẩn PX4 v1.16)
    uint32_t dev_id = ((DRV_BUS_TYPE_I2C & 0x7) << 25)
                    | ((get_device_bus() & 0x1F) << 20)
                    | ((get_device_address() & 0xFF) << 12)
                    | (DRV_DIST_DEVTYPE_TFMINI & 0xFF);

    _px4_rangefinder.set_device_type(DRV_DIST_DEVTYPE_TFMINI);
    _px4_rangefinder.set_device_id(dev_id);
    _px4_rangefinder.set_min_distance(_min_m);
    _px4_rangefinder.set_max_distance(_max_m);
    _px4_rangefinder.set_fov(math::radians(_fov_deg));

    PX4_INFO("TFMini I2C init OK (bus %d addr 0x%x dev_id 0x%08lx)",
         get_device_bus(), get_device_address(), (unsigned long)dev_id);

    return PX4_OK;
}

void TFMini_I2C::_load_params()
{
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
    if (amp == 0xFFFF || amp < 100) {
        return;
    }

    const float distance_m = dist_cm * 0.01f;
    _px4_rangefinder.update(hrt_absolute_time(), distance_m);
}

void TFMini_I2C::measure_once()
{
    uint8_t reg = REG_DATA_START;
    uint8_t b[BYTES_PER_FRAME] {};

    if (transfer(&reg, 1, b, BYTES_PER_FRAME) != PX4_OK) {
        return;
    }

    const uint16_t dist_cm = (uint16_t)b[1] << 8 | b[0];
    const uint16_t amp     = (uint16_t)b[3] << 8 | b[2];
    const int16_t  t01C    = (int16_t)((uint16_t)b[5] << 8 | b[4]);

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

