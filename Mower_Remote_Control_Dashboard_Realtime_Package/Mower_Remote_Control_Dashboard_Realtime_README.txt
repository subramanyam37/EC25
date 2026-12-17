MOWER REMOTE CONTROL - LIVE SLIDER + 100 ms TELEMETRY

FILES
- Mower_Remote_Control_Dashboard_Realtime.html: revised browser dashboard.
- Main_Mcu_v3_EC25_MQTT_Web_Speed_Control_Realtime_main.c: revised STM32F446 source.

WEBPAGE CHANGES
- Removed the "Send speed command" button.
- Slider publishes its current integer RPS automatically while moving.
- Publishing is throttled to a maximum of 10 commands per second (100 ms).
- On slider release, the final selected speed is published immediately.
- STOP sets the slider to zero and immediately publishes payload 0.
- Slider is disabled unless the browser MQTT client is connected.
- Dashboard displays the measured browser telemetry arrival gap in milliseconds.

STM32 CHANGES
- MQTT telemetry target interval changed from 5000 ms to 100 ms.
- Telemetry publish remains a non-blocking, single-in-flight QMTPUB state machine.
- Added Keil Watch diagnostics for actual successful publish-to-publish intervals:
  ec25_mqtt_telemetry_last_success_interval_ms
  ec25_mqtt_telemetry_min_success_interval_ms
  ec25_mqtt_telemetry_max_success_interval_ms
  ec25_mqtt_telemetry_publish_attempt_count
  ec25_mqtt_telemetry_publish_success_count
  ec25_mqtt_telemetry_publish_fail_count
- Motor commands remain signed integer RPS values from -25 through +25.
- The motor setpoint is updated immediately after an accepted new MQTT speed command.
- The existing 1-second CAN setpoint refresh remains as a periodic refresh for the current target.

IMPORTANT ABOUT 100 ms
100 ms is the requested telemetry scheduling interval (10 Hz), not a guaranteed end-to-end LTE delivery interval. The EC25 waits for its QMTPUB prompt, sends JSON, and waits for modem completion before starting another publish. If the modem/broker transaction takes longer than 100 ms, the next publish starts when the prior transaction completes. Use the success interval counters and browser's Telemetry interval metric to measure the real rate.

ODRIVE FEEDBACK RATE
The dashboard cannot create fresh encoder samples. The ODrive must already be configured to send cyclic CAN encoder estimates frequently enough. Check axis0.config.can.encoder_msg_rate_ms on the ODrive and confirm Encoder_Estimate_LastUpdateTick is refreshing. If encoder_age_ms stays high, configure the ODrive cyclic CAN rate accordingly.

MQTT SETTINGS
- Browser uses WSS to broker.emqx.io:8084/mqtt.
- EC25 currently uses broker.emqx.io:1883 over plaintext MQTT/TCP.
- Command topic: ec25-test/stm32f446/7A3C91/duplex
- Telemetry topic: ec25-test/stm32f446/7A3C91/telemetry
- Browser publishes QoS 1, retain false; subscribes to telemetry QoS 0.

SAFETY
The supplied source keeps EC25_MOTOR_REMOTE_START_ENABLE set to 0U while using the shared public broker. Nonzero commands are parsed and counted but rejected. STOP/zero remains accepted. Do not enable remote motion on the public broker. For motor operation, migrate to a private authenticated TLS broker with topic ACLs and verify a physical emergency-stop plus independent hardware enable interlock. Validate speed/ramp limits with the drivetrain mechanically safe and unloaded before any motion tests.

BUILD
Replace the project's Core/Src/main.c with the revised source and run Clean + Rebuild All in Keil. This source has not been compiled in the user's local Keil project.
