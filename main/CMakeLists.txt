idf_component_register(
    SRCS
        main.c
        servo_pwm.c
        control.c
        servo.c
        imu.c
        icm426xx_spi.c
        icm426xx_i2c.c
        device_ctl.c
        web_server.c
        web_ota.c
        web_api.c
        web_handler.c
        task_watch.c
    EMBED_FILES
        root.html
        setup.html
        setup2.html
        ota.html
        monitor.html
        favicon.ico
        connecttest.txt
)

# Treat floating-point literals as floats.
target_compile_options(${COMPONENT_LIB} PRIVATE -fsingle-precision-constant)

# Warn or fail on implicit promotion to double.
# target_compile_options(${COMPONENT_LIB} PRIVATE -Wdouble-promotion -Werror=double-promotion)
