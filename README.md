# Virtual INS with an error-state Kalman filter, GPS, wheel sensor and barometer (ESP32)

A strapdown inertial navigation system running at 100 Hz on an ESP32, simulated in Wokwi, with a 16-state error-state Kalman filter, a small on-board neural network that recognises vibration, and a live 3D viewer in the browser.

- **Simulation:** https://wokwi.com/projects/484083621087672321
- **Simulation and viewer on one page:** https://nicehashpuppies-cpu.github.io/ins-viewer/side-by-side.html
- **Live viewer:** `index.html`, online at https://nicehashpuppies-cpu.github.io/ins-viewer/ (source: https://github.com/nicehashpuppies-cpu/ins-viewer). Each run of the simulation picks its own 5-digit code, printed at the end of every line; type it into the viewer to connect. Keep the Wokwi tab visible in its own window, because the browser slows the simulation when it is hidden.
- **Status (30 Dec 2026):** these files include the network that judges the GPS (`gps_ai.h`). It has run in Wokwi.

## What it does

1. Calibrates for 2 s at rest: gyro bias, gravity magnitude, starting roll and pitch.
2. Runs two navigators on the same IMU data:
   - **Free INS:** quaternion attitude from the gyro, specific force rotated to the earth frame, gravity removed, integrated twice to velocity and position.
   - **INS + Kalman filter:** the same mechanization plus an error-state Kalman filter.
3. Publishes both solutions over MQTT 10 times a second. The viewer shows the filtered attitude as a solid board and the free INS as a faint one, with both position paths.

## Try it

Start the simulation, wait for "Navigating!", then type a command in the box under the serial output and press Enter:

| Command | What it does | What to look for |
|---|---|---|
| `ax 0.01` | adds a 0.01 g accelerometer error | free INS runs away, filter holds position |
| `gz 0.5` | adds a 0.5 °/s gyro error | free INS yaw drifts, filter learns the bias |
| `push` | a real 0.98 m move along x | both navigators show 0.98 m |
| `drive` | a real 23.5 m drive along x, cruising at 2 m/s | `x` follows `true` |
| `noise 1` | adds realistic MPU-6050 noise | free INS drifts, filter holds position |
| `vib 0.1` | adds strong vibration, 0.1 g | the filter never sees "still"; the wheel sensor and GPS hold it |
| `gps 0` | ignores the GPS (`gps 1` to use it again) | the wheel sensor still holds it |
| `wheel 0` | ignores the wheel sensor (`wheel 1` to use it again) | with `gps 0` and vibration on, the filter now drifts |
| `baro 0` | ignores the barometer (`baro 1` to use it again) | `z` is no longer corrected |
| `spoof 100` | fakes the GPS position by 100 m (`spoof 0` to stop) | GPS shows `FAKE`, `x` still follows `true` |
| `jam 18` | jams the GPS, 18 dB over the noise (`jam 0` to stop) | GPS shows `JAM`, its likely error grows, `x` still follows `true` |
| `block 80` | blocks 80% of the sky, as between tall buildings (100 = tunnel, 0 = open) | the likely error grows, but no jamming alarm |
| `gpsai 0` | turns off the network that judges the GPS (`gpsai 1` = on, the default) | GPS shows `BAD` or `ok` as before |
| `ai 1` | turns on the neural network (`ai 0`, the default, turns it off) | with `gps 0`, `wheel 0` and `vib 0.1`, the filter now says `STILL` and holds position |
| `clear` | removes all added errors, noise and vibration, and turns the AI off | |

Click the GPS module while the simulation runs to cut its signal or scale its errors. `true` in the output is the real position along x.

`ax`, `ay`, `az` are in g and `gx`, `gy`, `gz` in °/s. Wokwi's own sensor sliders move in steps of 0.05 g and 1 °/s, which is too coarse for a realistic bias.

Checked in Wokwi: the loop holds 100 Hz (printed on every line), `push` gives 0.98 m on both navigators, `ax 0.01` leaves the filter's position unchanged, and `gz 0.5` is estimated as 0.49 °/s within a few seconds.

## The filter

Error state, 16 elements: position, velocity, attitude (small rotation in the body frame), accelerometer bias, gyro bias, wheel size error.

- **Propagation:** F = I + A·dt with δv̇ = −R[a]×δθ − R·δb_a, δθ̇ = −[ω]×δθ − δb_g, and bias random walks.
- **Updates while the sensor is detected as still:**
  - ZUPT (zero velocity)
  - ZARU (zero angular rate, so the gyro reading equals the bias)
  - gravity / tilt (accel reading = Rᵀg + b_a)
- Measurements are applied as sequential scalar updates, so no matrix inverse is needed on the microcontroller. The covariance step uses only the non-zero blocks of F (about 850 multiplies instead of 8192). The estimated error is injected into the nominal state and reset after each update.

## Test results (desktop harness, `test/test_kf.cpp`, 60 s after the error appears)

| Error injected | Free INS | With filter |
|---|---|---|
| Accel X bias 0.01 g | x drifts 177 m | position held at 0.00 m |
| Gyro Z bias 0.5 °/s | yaw drifts 30° | yaw held at 0.0°, bias estimated as 0.504 °/s |
| Real move: +0.1 g for 1 s, −0.1 g for 1 s (0.98 m) | 0.98 m | 0.98 m |
| Several accel and gyro biases at once | 1.9 km off | position held, roll/pitch within 0.6° |

## GPS

- **Module:** `gps-neo6m.chip.c` is a custom Wokwi chip that sends standard NMEA text (RMC and GGA) once a second at 9600 baud. Errors follow the NEO-6M datasheet: 2.5 m CEP position, 0.1 m/s speed. The slow wander of the position error (60 s) is assumed.
- **Simulation only:** the chip cannot see satellites, so the sketch sends it the true motion on its RX wire (`$SIM,...`). The filter never sees that data.
- **Reader:** `gps.h` checks each sentence's checksum and converts the fix to metres from the start. It is written for standard NMEA, but has not been tried with a real module.
- **Fusion:** loosely coupled. Each fix updates position and horizontal velocity as five scalar measurements.
- **Cruising:** steady motion feels like standing still to an IMU. The still detector is overruled when the GPS speed, or the filter's own speed if it is confident, is above 0.5 m/s.

Results with noise on (`test/test_gps.cpp`, runs the real chip code, 40 random runs). Horizontal error at the end, medians:

| Case | Free INS | Filter, no GPS | Filter + GPS |
|---|---|---|---|
| Vibration 0.1 g, 60 s | 76 m | 76 m | 1.6 m |
| Vibration 0.1 g, 10 min | 190 km | 190 km | 3.5 m |
| Drive 23.5 m with vibration 0.1 g | 18 m | 18 m | 0.9 m |
| Drive 43 m, GPS lost for 10 s while cruising | 69 m | 43 m | 1.8 m |
| Drive 23.5 m, no vibration | 18 m | 0.1 m | 0.4 m |
| Still, 10 min | 190 km | under 1 mm | 0.05 m |

On an easy case the GPS makes the filter slightly worse, because its own error of a few metres leaks in.

### Checking each fix

A fix is ignored if its position is more than 3 standard deviations, or its speed more than 5, from what the filter expects. The standard deviation combines the filter's own uncertainty with the GPS error, so the limit widens during an outage or under vibration. The map origin is set only after two fixes in a row agree within 10 m.

| False GPS signal | No check | With check | Worst moment, median run | Worst moment, any of 40 runs |
|---|---|---|---|---|
| 1 km jump during a 43 m drive | 379 m | 1.5 m | 12 m | 70 m |
| 100 m shift for 30 s, vibration 0.1 g | 23 m | 7.6 m | 39 m | 133 m |
| 60 m reflections every 7 s, vibration 0.1 g | 5.3 m | 1.4 m | 1.6 m | 3.4 m |
| 100 m jump while still | 0.02 m | 0.00 m | 0.00 m | 0.00 m |
| Slow walk to 51 m, vibration 0.1 g | 33 m | 27 m | 28 m | 43 m |

A slow, patient fake still works while the sensor is moving or shaking.

The first version of this check locked out good fixes: after a gentle start (0.02 g) the filter thought it was still and rejected the correct GPS for the rest of the drive, ending 59 m off. Now, if the filter says "still" and GPS reports a believable speed (0.5 to 3 m/s), the filter raises its own speed uncertainty instead. That case ends 2.2 m off.

Checked in Wokwi before the fix check was added, with `noise 1`, `vib 0.1` and `drive`: 0.7 m off about 6 s after the drive ended and 0.9 m about 30 s after that, still at 100 Hz.

## Wheel sensor and barometer

- **Wheel sensor:** `wheel.chip.c` is a custom Wokwi chip that gives one pulse per 5 cm, with a second signal for direction. Its tyre is up to 2% off its nominal size. Click it to make the wheel jam (0%) or spin (200%).
- **Wheel to speed:** an interrupt counts pulses and notes the time of the last one; `wheel.h` turns that into speed 5 times a second. Each reading is slightly old, so the filter brings it up to date with the measured acceleration.
- **Fusion:** forward speed, plus the assumption that a vehicle does not slide sideways or jump. The filter also estimates the tyre size error. A speed more than 5 standard deviations off is ignored.
- **Barometer:** a BMP180 on the same I2C bus, read without ever waiting. `bmp180.h` reproduces the datasheet's worked example (15.0 °C, 69964 Pa).

Results with noise on (`test/test_vehicle.cpp`, 40 random runs, medians, real GPS and wheel chip code, barometer modelled). The winding drive is 1.4 km at 5 m/s. Horizontal error at the end:

| Case | Motion sensor + GPS check only | With wheel and barometer | Worst moment, any run |
|---|---|---|---|
| Vibration 0.1 g, no GPS, 60 s | 70 m | 0.04 m | 0.1 m |
| Vibration 0.1 g, no GPS, 10 min | 207 km | 0.1 m | 0.5 m |
| Slow fake GPS to 51 m, vibration | 26 m | 0.2 m | 0.5 m |
| Gentle start 0.02 g, no GPS (59 m drive) | 59 m | 1.1 m | 2.0 m |
| Winding drive, GPS on | 3.7 m | 3.0 m | 6.5 m |
| Winding drive, no GPS at all | 992 m | 9.9 m | 44 m |
| Winding drive, GPS lost for the last 4 min | 621 m | 6.5 m | 35 m |
| Same, with vibration | 3.0 km | 9.2 m | 35 m |
| Winding drive, GPS jumps 1 km and stays there | 2.6 km | 6.5 m | 35 m |
| Winding drive, wheel jams 20 s, GPS on | 3.7 m | 3.1 m | 6.6 m |
| Winding drive, wheel jams 20 s, no GPS | 992 m | 11 m | 44 m |

Checked in Wokwi with `noise 1`, `vib 0.1`, `gps 0` and `drive`: 0.12 m off about 5 s after the drive ended, at 100 Hz. With `spoof 100` the GPS showed `BAD` and `x` stayed put; with `gps 0` and `wheel 0` the filter began to drift again.

In Wokwi, `chip_init` stops at `uart_init` if the transmit pin is `NO_PIN`, and nothing after it runs. The wheel chip therefore has an unused `TX` pin.

Height error at the end of the winding drive falls from 2.8 m to 0.3 m with GPS on, and from 4.2 m to 0.3 m without.

The 1 km row shows that the GPS check alone fails when a false signal lasts for minutes: the filter's own uncertainty grows until it accepts it. The wheel sensor keeps that uncertainty small.

## Results with sensor noise, no GPS (`test/test_noise.cpp`, 40 random runs of 65 s)

Accelerometer noise is the datasheet's 400 µg/√Hz. Gyro noise is 0.010 °/s/√Hz, measured on a real MPU-6050 by [Rudyk et al., 2020](https://www.mdpi.com/1424-8220/20/17/4841), twice the datasheet value. The slow bias wander is an assumed value. Position errors are medians:

| Case | Free INS | With filter |
|---|---|---|
| Still | 87 m | under 1 mm |
| Real 0.98 m push | 87 m | 6 mm |
| Six pushes, 5.9 m in total | 87 m | 16 mm |
| Accel error 0.05 g | 897 m | 1 mm |
| Roll 90° | 87 m | 16 mm |
| Vibration 0.02 g | 87 m | under 1 mm |
| Vibration 0.1 g | 87 m | 87 m (never detected as still) |
| Gentle 0.03 g push, 0.29 m | 87 m | 0.29 m (push missed) |

The first still detector failed this test: it compared only the size of the acceleration with gravity, with limits tuned for a noise-free sensor, so with noise it never reported "still". Widening its limits stopped the drift but hid the 0.98 m push. The current detector compares the whole acceleration vector with what the filter expects.

## Neural network for shaking (`ai 1`)

Strong vibration without GPS or the wheel sensor was this filter's weak spot: it could not tell "parked but shaking" from "moving", so it drifted. In `ai 1` mode a small neural network helps. It is off by default, and with it off the filter gives exactly the results in the sections above.

- **What it decides:** from the last 1.28 s of accelerometer and gyro readings, whether there is real acceleration or rotation, or only shaking. It answers 25 times a second.
- **Size:** 5181 weights, 21 KB of flash, 2 KB of RAM. Two convolution layers and two dense layers, in plain C++ (`motion_ai.h`), with no library. Each layer keeps its earlier columns, so an answer takes about 5000 multiplies instead of 35000. The first version recalculated everything and pulled the loop below 100 Hz.
- **Training:** simulated motion only (`train/train_motion_ai.py`). Shaking near 17 and 31 Hz, the frequencies of the `vib` command, was left out of the training.
- **Not only the network:** `ai 1` also makes the filter trust a reading less the harder it shakes. Without that, moderate shaking could tip the filter's idea of "level" by 10° or more.

Results with noise on, no GPS and no wheel sensor (`test/test_ai.cpp`, 300 random runs a case, not used for training or tuning). "Lost" means more than 10 m off at the end; the second number is the median error. The middle column swaps the network for a plain 0.25 s average and keeps everything else:

| Case | `ai 0` | Plain average | `ai 1` |
|---|---|---|---|
| Parked, `vib 0.1` shaking, 10 min | 100% lost, 195 km | 0% lost, 2 mm | 0% lost, 5 mm |
| Parked, random shaking, 10 min | 37% lost, 0.04 m | 0.3% lost, 2 mm | 0% lost, 3 mm |
| Parked, slow rocking, 10 min | 29% lost, 3 mm | 5.7% lost, 3 mm | 0% lost, 3 mm |
| Drive 23.5 m, random shaking | 37% lost, 0.42 m | 0.7% lost, 0.28 m | 0% lost, 0.16 m |
| Drive 23.5 m, slow rocking | 32% lost, 1.7 m | 5.7% lost, 0.33 m | 0.3% lost, 0.25 m |
| 5 stop-and-go drives, random shaking | 45% lost, 7.5 m | 1.7% lost, 0.82 m | 0% lost, 0.38 m |
| 5 stop-and-go drives, slow rocking | 78% lost, 38 m | 5.7% lost, 0.78 m | 0.3% lost, 0.59 m |
| Push 0.49 m, random shaking | 62% lost, 80 m | 4.7% lost, 0.04 m | 1.3% lost, 0.02 m |
| Drive 23.5 m, calm | 0% lost, 0.14 m | 0% lost, 0.27 m | 0% lost, 0.15 m |
| Start at 0.02 g, `vib 0.1` shaking | 99% lost, 78 m | 87% lost, 54 m | 94% lost, 53 m |
| Cruise for 60 s, `vib 0.1` shaking | 100% lost, 424 m | 100% lost, 123 m | 100% lost, 119 m |

A plain average already solves the simplest case. The network is worth having because it fails less often and notices real motion sooner, which roughly halves the error on stop-and-go drives with random shaking.

What `ai 1` does worse than `ai 0`:

- A sudden 0.05 g accelerometer error makes it drift (about 830 m in 60 s, against 1 mm).
- With a faked GPS position, the typical run is as good or better, but the worst of 40 runs is worse: 184 m against 70 m for the 1 km jump, and 226 m against 133 m for the 100 m shift with vibration.

Checked in Wokwi with `gps 0`, `wheel 0`, `ai 1`, `noise 1` and `vib 0.1`: x stayed at 0.00 m while parked. After `drive` it was 0.35 m off (the free INS was 7.5 m off), at 100 Hz.

## Neural network for the GPS

A second small network (3948 numbers, `gps_ai.h`) judges the GPS once a second. It is on by default; `gpsai 0` turns it off, and the desktop tests above then give exactly the same results as before.

**What it looks at:** the last 8 seconds of 18 clues, among them signal strength and its spread, number of satellites, receiver gain and noise (from u-blox's MON-HW message), and how far the GPS is from what the filter expects.

**What it decides, and what the filter does with it:**

| Answer | Action |
|---|---|
| How large is the GPS error likely to be? | trusts each fix as much as that error deserves |
| Is the GPS being jammed? | raises an alert after two seconds in a row, and trusts it less |
| Is the signal fake (spoofed)? | raises an alert and ignores the GPS until it looks real for three seconds |

The network does not calculate the position; the Kalman filter still does.

**Timing:** a GPS position arrives up to 0.5 s after the moment it belongs to. The module's PPS pin (wired to D34) marks that moment, and the filter compares each fix with where it was then. The position printed is brought up to the millisecond it is printed. That is about *when*, not how exact: the position is still off by metres with a plain GPS.

### Results (`test/test_gps_ai.cpp`, 200 random runs a case, 10 m/s on a winding road, sensor noise on)

Horizontal error in m over the whole drive: typical run / worst 1 in 20. "Before" is the filter with its fixed checks.

| Case | Before, wheel sensor on | With network, wheel sensor on | Before, no wheel sensor | With network, no wheel sensor |
|---|---|---|---|---|
| No trouble | 2.0 / 3.6 | 1.4 / 2.8 | 2.2 / 3.5 | 1.4 / 2.6 |
| Parked, shaking, no trouble | 0.2 / 0.5 | 0.2 / 0.4 | 1.5 / 2.9 | 1.5 / 2.9 |
| Weak jammer (12 dB), 40 s | 2.2 / 3.8 | 1.6 / 3.0 | 2.3 / 3.7 | 1.6 / 3.0 |
| Medium jammer (18 dB), 40 s | 2.5 / 4.4 | 1.6 / 3.1 | 2.7 / 4.9 | 2.0 / 3.8 |
| Strong jammer (30 dB), 30 s | 2.8 / 4.3 | 1.5 / 2.8 | 10.6 / 21 | 5.2 / 9.3 |
| Street with reflections, 40 s | 3.7 / 17.4 | 1.7 / 3.4 | 7.2 / 203 | 3.1 / 5.5 |
| Tunnel, 30 s | 3.4 / 5.0 | 1.6 / 2.8 | 7.1 / 11.3 | 5.3 / 9.6 |
| Fake jumps 100 m, 40 s | 3.5 / 5.0 | 1.8 / 3.2 | 25 / 131 | 13.1 / 25 |
| Fake jumps 1 km, 60 s | 6.0 / 9.2 | 2.4 / 5.0 | 187 / 264 | 47 / 93 |
| Fake creeps 2 m/s, 50 s | 2.5 / 4.3 | 2.0 / 3.7 | 8.1 / 12.2 | 23 / 45 |
| Clever fake creeps 2 m/s, 50 s | 4.5 / 6.6 | 2.2 / 4.6 | 59 / 61 | 42 / 47 |
| Clever fake creeps 0.7 m/s, 60 s | 17.2 / 19.1 | 12.5 / 16.6 | 21 / 23 | 23 / 168 |

- **Jamming:** noticed in every jammed run of the table, 2 to 3 s after it starts, and also when the jammer was already on at power-up (error 2.0 m against 4.4 m, with the wheel sensor). In 1000 drives with random trouble it was flagged 96.7% of the jammed time.
- **False alarms:** none in 26 hours of driving without trouble. In the 1000 random drives, no false jamming alarm; a real signal was called fake 0.5% of the time.
- **Against simple rules:** with a few hand-written rules instead of the network (`-DGPS_RULES`), on 500 random drives, the worst 1 in 20 was 189 m instead of 37 m, and real signals were called fake 5.3% of the time.
- **A different receiver:** with half the gain and noise change and other normal levels than in training, results stayed about the same.
- **In Wokwi** (`noise 1`, `drive`, `jam 18`, then `spoof 100`): both attacks were flagged, both alerts ended by themselves, and the position was never more than 0.18 m off, at 100 Hz.

### Limits

- **Simulation only.** Training and tests use simulated drives. How a jammer or a fake changes the signal is assumed, in line with published descriptions, but not measured. A real NEO-6M has not been tried.
- **A slow, clever fake can win.** One that creeps at 0.7 m/s and also fakes the speed is caught late with the wheel sensor (typical error 12 m) and in under half the runs without it.
- **Without a wheel sensor, ignoring the GPS costs accuracy.** The motion sensor alone drifts by tens of metres in under a minute. When only the position is faked and the reported speed is true, the old filter does better (8 m against 23 m), because it keeps using the speed.
- **It protects the position, it does not defeat a jammer.** While the GPS is gone, the position rests on the wheel and motion sensors.
- MON-HW is read in the u-blox 6 layout. Newer modules use another one.
- The simulated wheel sensor only works up to about 6 m/s in Wokwi; the desktop tests run it faster.

## Known limits

- The neural network has only seen simulated motion and has not been tried with a real sensor.

- Without GPS and the wheel sensor, the filter can only correct while the sensor is still.
- The wheel updates assume a vehicle that does not slide sideways. They would be wrong for a boat, a drone or a skidding car.
- Heading cannot be observed at rest: in 10 minutes of vibration while parked it wandered by 22°. While driving with GPS and the wheel sensor it stayed within 0.2° (median). Without GPS it drifts, and that is most of the remaining error. The start heading is assumed to be east (+x).
- Without the wheel sensor, the GPS check catches jumps, but not a false position that creeps away slowly while the sensor is moving or shaking, or a jump that lasts for minutes.
- The barometer drifts with the weather. That drift is simulated with an assumed value. A barometer height change while the sensor is still is mostly ignored.
- The `drive` command only goes straight. Turns are tested on the desktop, not in Wokwi.
- The Earth's rotation (about 15 °/hour) and curvature are not modelled.
- A horizontal accel bias cannot be told apart from a small tilt (about 0.57° per 0.01 g). The filter splits the error between the two, which is the textbook result.
- Pushes gentler than roughly 0.03 g look like a bias or tilt and are missed.
- Vibration of about 0.1 g hides the fact that the sensor is still. The wheel sensor shows it, and GPS keeps the error to a few metres; without either, the filter drifts unless `ai 1` is on.
- Any reading that stays steady for 3 s with no rotation is accepted as still, even if the filter expected a different tilt. This lets it recover from a wrong tilt, but a push held that steadily would be misread.
- The noise is simulated. The detector limits have not been checked on a physical MPU-6050.

## Files

- `sketch.ino`: hardware access, WiFi/MQTT, main loop
- `ins_kf.h`: navigator and Kalman filter, plain C++ (runs on the ESP32 and on a PC)
- `motion_ai.h`: the neural network for `ai 1`, with its weights
- `train/train_motion_ai.py`: trains the network (Python, PyTorch)
- `test/test_ai.cpp`: desktop test for `ai 1` (`g++ -O2 test/test_ai.cpp -o test_ai && ./test_ai`)
- `gps.h`: reads the GPS's NMEA text and u-blox's MON-HW message
- `gps_ai.h`: the network that judges the GPS
- `train/train_gps_ai.py`, `train/make_drives.cpp`, `train/gps_ai.h.in`: train it and write `gps_ai.h`
- `test/gps_world.h`, `test/test_gps_ai.cpp`: simulated drives and the test for it (`g++ -O2 -w -Itest/mock test/test_gps_ai.cpp -o test_gps_ai && ./test_gps_ai`)
- `gps-neo6m.chip.c`, `gps-neo6m.chip.json`: the simulated GPS module
- `wheel.h`: wheel pulses to speed
- `wheel.chip.c`, `wheel.chip.json`: the simulated wheel sensor
- `bmp180.h`: barometer arithmetic
- `test/test_vehicle.cpp`: desktop test with every sensor (`g++ -O2 -Itest/mock test/test_vehicle.cpp -o test_vehicle && ./test_vehicle`)
- `diagram.json`: Wokwi parts and wiring
- `test/test_gps.cpp`: desktop test with GPS (`g++ -O2 -Itest/mock test/test_gps.cpp -o test_gps && ./test_gps`)
- `imu_noise.h`: sensor noise and vibration model
- `test/test_noise.cpp`: desktop test with noise (`g++ -O2 test/test_noise.cpp -o test_noise && ./test_noise`)
- `libraries.txt`: Wokwi library list (PubSubClient)
- `index.html`: 3D viewer with Angles, Sensor, Serial and Live tabs
- `side-by-side.html`: the Wokwi simulation and the viewer on one page (keep it next to `index.html`)
- `archive/sketch_v1_free_ins.ino`: the first version, without the filter
- `test/test_kf.cpp`: desktop test (`g++ -O2 test/test_kf.cpp -o test_kf && ./test_kf`)
