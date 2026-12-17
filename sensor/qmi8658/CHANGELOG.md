# ChangeLog

## v2.0.3 - 2026-12-17

### bugfix:

* move extern C closing brace inside include guard

## v2.0.2 - 2026-10-12

### bugfix:

* Corrected the gyroscope full-scale ranges and sensitivity values according to the datasheet.

## v2.0.1 - 2026-08-18

### bugfix:

* Fixed the 24-bit hardware timestamp unwrap in `qmi8658_read_sensor_data()`. It overwrote `dev->timestamp` instead of accumulating onto it, so the value jumped backwards at every counter wrap instead of staying monotonic.
