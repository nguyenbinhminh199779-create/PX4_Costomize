px4_add_module(
  MODULE drivers__distance_sensor__tfmini_i2c1
  MAIN tfmini_i2c1

  SRCS
    TFMini_I2C.cpp
    tfmini_i2c_main.cpp
	DEPENDS
		px4_work_queue
)

