![Line follower and an example right turn](./assets/repo-cover.svg)

# Line follower

An Arduino Uno follows a line using five or eight digital infrared inputs. An optional ESP32 or ESP8266 relays the sensor pattern, steering error and motor commands to an offline dashboard.

## Try the dashboard without a robot

Download [lfrDashboard.html](./lfrDashboard.html) using the raw download button on GitHub. Open the saved HTML file in a browser. It contains its own graphics and chart code and works without internet.

1. **Pause on a turn.** Tap the history chart or drag the timeline. The robot drawing, sensor lights, wheel arrows and explanation all follow the selected sample.
2. **Read the direction.** At 1.65 seconds with the default demo settings, R4 is active. The line is just to the right of center. The left motor receives +137 PWM and the right receives +23, so the robot steers right. A negative value commands reverse.
3. **Compare the gains.** Select **Motors**, set Ki to zero and choose **Apply to demo**. Compare the two wheel traces at the same time. Reset the fields and apply again to restore the defaults.
4. **Export a run.** The download icon saves the displayed history as CSV. Live mode holds up to 600 samples, about 30 seconds at 20 Hz.

The demo replays a fixed eight-sensor sequence. The motor commands respond to tuning, while the sequence stays the same. The arrow represents commanded steering. Actual speed, slip and traveled distance require additional measurements.

## Load the robot

Open [LineFollower/LineFollower.ino](./LineFollower/LineFollower.ino) with both headers in its folder. Select **Arduino Uno**. The two older robot sketches now share one controller. Set `SENSOR_COUNT` to match the inputs you connected.

| Wiring | Eight inputs (default) | Five inputs |
| --- | --- | --- |
| Replaces | `8sensor_lfr.ino` | `pid_line_follower_1.2vr.ino` |
| Sensor pins, robot left to right | 7, 4, 3, 2, 13, 12, 11, 8 | 2, 3, 7, 4, 5 |
| Left PWM, forward, reverse | 9, A1, A2 | 6, 12, 13 |
| Right PWM, forward, reverse | 10, A4, A3 | 9, 10, 11 |
| Starting PWM | 80 | 105 |
| Center mask | `00011000` | `00100` |

[Components Used.pdf](./Components%20Used.pdf) describes a six-element array. The profiles here follow the two original sketches. Count the digital outputs wired to the Uno. There is no six-input profile.

**Check the wiring with the wheels raised before a track run.** The robot can start as soon as it detects the line. Watch the serial monitor at 9600 baud, or connect the dashboard.

- A sensor over the line should read 1. Change `lineLevel` from `HIGH` to `LOW` if the pattern is inverted. The leftmost sensor sets the highest bit.
- With the line centered, verify that both wheels drive forward. If a wheel spins backwards, swap its forward and reverse pin definitions.
- Move the line to the robot's right. Expect positive error and a higher signed **left** command. The previous mix used the opposite sign. Verify sensor order and motor channel labels before adjusting gains.
- Test at low power. Check the gap distance, corner response and stop marker on the actual course. Base PWM zero disables both outputs on the new controller.

## Connect over Wi-Fi

1. Open [WiFiBridge/WiFiBridge.ino](./WiFiBridge/WiFiBridge.ino) in its own folder. Select the ESP32 WROOM or ESP8266 NodeMCU board. Install ESPAsyncWebServer and the matching AsyncTCP (ESP32) or ESPAsyncTCP (ESP8266) library. The ESP8266 also uses SoftwareSerial.
2. Set your AP password in the sketch before uploading. Wire the Uno TX to bridge RX through appropriate 5 V to 3.3 V level conversion, connect bridge TX to Uno RX, and share ground. Disconnect UART wiring when it conflicts with USB uploads.
3. Join **LFR_Master_AP**. Open the saved dashboard locally and select **Connect robot**. The default address is `ws://192.168.4.1/ws`. The bridge relays data and does not serve the HTML file.
4. Wait for **Live robot** and the controller settings. **Send to robot** changes the running controller. The dashboard checks for matching settings in the next readback. Edits are temporary and power cycling restores the sketch values.

| Bridge | RX | TX | Notes |
| --- | --- | --- | --- |
| ESP32 WROOM | GPIO 3 | GPIO 1 | Original mapping shares USB serial pins. Reassign both constants and rewire if needed. |
| ESP8266 NodeMCU | GPIO 14 (D5) | GPIO 12 (D6) | SoftwareSerial at 9600 baud |
| [Optional Blynk bridge](./esp32BlynkBridge/esp32BlynkBridge.ino) | GPIO 16 | GPIO 17 | Separate ESP32 sketch. Fill in Blynk and Wi-Fi placeholders locally. Uses the new controller's CFG readback for tuning. |

**Pausing or disconnecting the dashboard does not stop the robot.** Live samples keep arriving during inspection. Choose **Latest** to catch up. A one-second silence marks the signal as lost and disables tuning. The dashboard retries after a closed WebSocket. Keep a physical way to cut motor power.

## What the controller does

The Uno targets one update every 5 ms. The PID gains use that interval as one nominal tick. Kp reacts to position, Ki accumulates persistent error, and Kd damps changes through a filtered derivative. The integral contribution is bounded to ±40 PWM and decays at zero error. The steering mix adds correction to the left and subtracts it from the right, then clips and rounds each command to ±255.

| State | Trigger and response |
| --- | --- |
| WAIT / IDLE | No line acquired yet, or base PWM is zero. Both outputs are off. |
| TRACK | Use corner patterns and a weighted position for remaining patterns. An inner sensor alone now gives a small correction. |
| CROSS | All sensors active. Continue straight if already tracking, otherwise hold still. |
| FINISH | All active continuously for 1 second. Stop until the Uno resets. |
| GAP | After tracking, no sensor sees the line. Continue straight for 120 ms at up to 80 PWM. |
| SEARCH | Pivot toward the last known side for up to 650 ms at up to 80 PWM. Reacquisition resumes tracking. |
| LOST | Search expired or no side was known after the gap. Stop until the Uno resets. |

The timings in [Controller.h](./LineFollower/Controller.h) are starting points. Tune them for the robot and track. A reset can restart the motors when the line is visible.

## Serial protocol

9600 baud, newline terminated. The controller reports up to 20 samples per second. A five-field packet from the original eight-sensor sketch still displays in legacy mode. The new firmware appends sensor count and controller state. An error of zero outside TRACK is a placeholder, so the error chart leaves a gap.

| Direction | Fields | Example |
| --- | --- | --- |
| Robot → bridge | error, decimal mask, signed left PWM, signed right PWM, base, sensor count, state | `1.00,8,137,23,80,8,TRACK` |
| Robot → bridge | Settings at startup, after changes and every second | `CFG,35.960,0.210,9.074,80` |
| Bridge → robot | Kp, Ki and Kd from 0 to 100 with up to three decimals, then integer base PWM from 0 to 255 | `P35.960,I0.210,D9.074,S80` |

Serial input is processed in small chunks. Malformed, oversized and incomplete lines are discarded. Valid updates replace all settings together and clear PID memory. No dynamic strings or serial timeouts are needed in the control loop.

## Run the software tests

From the repository root, run `sh tests/run.sh` with a C++11 compiler and Node.js 18 or newer. The suite covers all 288 sensor patterns, motor pins, PID limits, stop states, timing rollover, command parsing and mocked dashboard connections. It compares the JavaScript demo with the C++ controller on the same input sequence. Hardware and board-specific libraries still need a board build and bench test.

[← Varad Naik · Project index](https://github.com/17vrdnyk)
