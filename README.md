![Line follower](./assets/repo-cover.svg)

## Following a black line on a white track

Five infrared sensors detect the line. The Arduino converts their readings into a steering error and adjusts both motor speeds.

### Control loop

| Step | Function | What happens |
| --- | --- | --- |
| 01 · Sense | `read_sensor_values` | Map the sensor pattern to a position error. |
| 02 · Calculate | `calculate_pid` | Combine current error, accumulated error and change in error. |
| 03 · Steer | `motor_control` | Adjust motor speeds and keep moving when the error reaches zero. |

### Setup and tuning

`setup()` initializes the input and output pins, starting conditions and serial connection. Watch the error and motor speeds in the serial monitor as you tune the gains for your robot and track.

| Variables | Purpose |
| --- | --- |
| `leftSensorL1`, `leftSensorL2`, `middleSensor`, `rightSensorR1`, `rightSensorR2` | Digital readings from the five sensors |
| `sensor[5]`, `b`, `w` | Sensor array and black/white constants |
| `initial_motor_speed` | Starting motor speed |
| `Kp`, `Ki`, `Kd` | Proportional, integral and derivative gains |
| `error`, `P`, `I`, `D`, `PID_value` | Current error, individual terms and combined correction |
| `previous_error`, `previous_I` | State retained between cycles |
| `flag` | Currently unused |

### Movement functions

- **Drive**　`forward` · `reverse` · `setspeed` · `stop_bot`
- **Turn**　`left` · `right` · `sharpLeftTurn` · `sharpRightTurn`

---

[← Varad Naik · Project index](https://github.com/17vrdnyk)
