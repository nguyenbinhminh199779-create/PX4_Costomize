#pragma once

#include <drivers/device/i2c.h>          // device::I2C (PX4 v1.16)
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/distance_sensor.h>
#include <mathlib/mathlib.h>
#include <px4_platform_common/time.h>

class TFMini_I2C : public device::I2C
{
public:
    TFMini_I2C(int bus, uint8_t addr);
    int init() override;
    void Run();
    void request_stop();

private:
    void _load_params();
    void measure_once();
    void publish_measurement(uint16_t dist_cm, uint16_t amp, int16_t temp_01C);

    uORB::PublicationMulti<distance_sensor_s> _pub{ORB_ID(distance_sensor)};
    volatile bool _request_stop{false};

    float _min_m{0.2f};
    float _max_m{12.0f};
    float _fov_deg{2.0f};
};

