#include <px4_platform_common/module.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/posix.h>
#include <cstring>                  // cho strcmp
#include "TFMini_I2C.hpp"

extern "C" __EXPORT int tfmini_i2c1_main(int argc, char *argv[]);

static TFMini_I2C *g_dev{nullptr};

static int start(int bus, uint8_t addr)
{
    if (g_dev) { PX4_WARN("already running"); return 0; }

    g_dev = new TFMini_I2C(bus, addr);
    if (!g_dev || g_dev->init() != PX4_OK) {
        PX4_ERR("init failed");
        delete g_dev; g_dev = nullptr;
        return -1;
    }

    px4_task_spawn_cmd("tfmini_i2c",
                       SCHED_DEFAULT, SCHED_PRIORITY_DEFAULT, 1800,
                       (px4_main_t)+[](int, char *[]) -> int { g_dev->Run(); return 0; },
                       nullptr);
    return 0;
}

static int stop()
{
    if (!g_dev) return 0;
    g_dev->request_stop();
    px4_usleep(200000);
    delete g_dev; g_dev = nullptr;
    return 0;
}

extern "C" __EXPORT int tfmini_i2c1_main(int argc, char *argv[])
{
    if (argc < 2) {
        PX4_INFO("usage: tfmini_i2c <start|stop> [-b bus] [-a addr]");
        return -1;
    }

    const char *verb = argv[1];   // <--- cố định verb trước
    int bus = 1;
    uint8_t addr = 0x10;

    int ch;
    int myoptind = 2;             // <--- BẮT ĐẦU TỪ SAU VERB
    const char *myoptarg = nullptr;

    while ((ch = px4_getopt(argc, argv, "b:a:", &myoptind, &myoptarg)) != EOF) {
        switch (ch) {
        case 'b': bus  = atoi(myoptarg); break;
        case 'a': addr = (uint8_t)strtol(myoptarg, nullptr, 0); break;
        default:
            PX4_INFO("usage: tfmini_i2c <start|stop> [-b bus] [-a addr]");
            return -1;
        }
    }

    if (!strcmp(verb, "start")) {
        return start(bus, addr);
    } else if (!strcmp(verb, "stop")) {
        return stop();
    }

    PX4_INFO("usage: tfmini_i2c <start|stop> [-b bus] [-a addr]");
    return -1;
}
