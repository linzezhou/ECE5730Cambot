# CamBot communication + safety module

Runs on the Pico 2 W next to the chassis controller. It lets a phone drive the car over
Wi-Fi or Bluetooth, keeps the car from hitting things, and can bring the car back to the phone.

- **Three ways to connect, one protocol.** A web page (Wi-Fi + WebSocket), UDP, and BLE all
  carry the same 7-byte-overhead frame with a CRC-16. The phone sends every command on Wi-Fi and
  BLE at once; an arbiter executes each sequence number once and fails over when a link drops.
- **Safety first.** No command for 200 ms stops the car. Driving forward toward something
  closer than 20 cm triggers a short automatic reverse, then forward motion stays blocked until
  the path is clear (turning and reversing stay allowed). Reversing is blocked when the rear
  sensor sees something within 8 cm.
- **Recall.** The car reads the phone's BLE signal strength, filters it with a Kalman filter,
  and drives toward the stronger signal, steering around obstacles.
- **Two FreeRTOS tasks on core 1**, so core 0 is left to the chassis control loop.

## Architecture

```
 phone / PC                                 Pico 2 W, core 1
 ----------                                 ----------------------------------------------
 web page --WebSocket--+                    comm task (10 Hz)
 UDP tool  --UDP-------+--> lwIP thread --+   status frame -> UDP, BLE, web page
 BLE       --GATT------+--> BTstack ------+   RSSI -> Kalman filter -> phone distance
                                          |   console statistics every 5 s
                                          v
                              handle_frame(): decode + CRC
                              arbiter (mutex): execute each seq once
                              xQueueOverwrite(cmd_q)  -- length 1, newest command only
                                          |
                                          v
                                    safety task (50 Hz)
                                      1 take newest command
                                      2 read sensors (2 ultrasonic, 2 VL6180)
                                      3 recall, if active, replaces the command
                                      4 safety state machine
                                      5 rear guard
                                      6 chassis_set_velocity(v, w)   --> chassis code (core 0)
                                      7 buzzer alerts
```

The pure-logic parts (protocol, arbiter, RSSI filter, safety state machine, recall, WebSocket
framing) touch no hardware and are unit-tested on a PC.

## Files

| File | Purpose |
|---|---|
| `comm_safety.c/h` | Entry point `comm_safety_start()`; the comm and safety tasks |
| `protocol.c/h` | Frame format, message types, status layout, CRC-16/CCITT-FALSE |
| `link_arbiter.c/h` | Dual-link de-duplication, sequence wrap-around, link liveness, failover |
| `rssi_filter.c/h` | Scalar Kalman filter with outlier gate; log-distance path-loss model |
| `safety_logic.c/h` | NORMAL / BACKING / HOLD / TIMEOUT state machine |
| `recall.c/h` | Gradient search toward the phone plus obstacle avoidance |
| `sensors.c/h` | RCWL-1601 ultrasonic (GPIO interrupts) and VL6180 ToF (I2C, non-blocking) |
| `buzzer.c/h` | Non-blocking alert patterns on a PWM-driven piezo |
| `ble_link.c/h`, `car.gatt` | BLE GATT server (Nordic UART UUIDs), RSSI polling |
| `chassis_if.h` | The single function the chassis code implements |
| `comm.cmake` | Adds the module to a target in two lines |
| `net/` | DHCP server, HTTP + WebSocket server, SHA-1/Base64, generated `web_page.h` |
| `config/` | `lwipopts.h`, `btstack_config.h` |
| `web/` | `index.html` control page and `make_web_page.py` that embeds it |
| `tests/` | Host unit tests and the recall simulation (`run_tests.py`) |
| `tools/` | `test_udp.py` (drive over UDP), `test_dual.py` (Wi-Fi + BLE together, recall) |

## Wiring (Pico 2 W, USB at the top)

All sensor VCC to 3V3 OUT (physical pin 36), GND to any GND (e.g. pin 38). Nothing on VBUS (pin 40, 5 V).

| Part | Signal | GPIO | Pin |
|---|---|---|---|
| Both VL6180 (shared bus) | SDA / SCL | GP14 / GP15 | 19 / 20 |
| Front VL6180 | XSHUT | GP20 | 26 |
| Rear VL6180 | XSHUT | GP21 | 27 |
| Front RCWL-1601 | Trig / Echo | GP16 / GP17 | 21 / 22 |
| Right RCWL-1601 | Trig / Echo | GP18 / GP19 | 24 / 25 |
| Piezo buzzer | one leg (other leg to GND) | GP22 | 29 |

- The VL6180 GPIO pin is unused. Both XSHUT wires are required: both sensors start at I2C
  address 0x29, and XSHUT is how the rear one is moved to 0x30 at boot.
- RCWL-1601 is the 3.3 V part, so Echo connects directly. A 5 V HC-SR04 would need a divider on Echo.
- GP22 shares PWM slice 3 with GP6/GP7: do not use GP6/GP7 for PWM elsewhere.
- Used by the rest of the firmware: GP0/GP1 (debug UART), GP9 and GP26 (timing markers).

## Protocol

```
AA 55 | seq | type | len | payload (len bytes, little-endian) | CRC-16 (big-endian)
```

| Type | Direction | Payload |
|---|---|---|
| `0x01` CMD_VEL | client -> car | int16 v (mm/s), int16 w (mrad/s) |
| `0x02` CMD_STOP | client -> car | none |
| `0x03` CMD_RECALL | client -> car | none; sent at 20 Hz while recall is on |
| `0x81` STATUS | car -> client, 10 Hz | 13 bytes, below |

Clients send at 20 Hz; 200 ms of silence stops the car. The status frame is exactly 20 bytes,
the BLE notification limit.

| Byte | Status field |
|---|---|
| 0 | safety state: 0 NORMAL, 1 BACKING, 2 HOLD, 3 TIMEOUT |
| 1 | flags: 1 link OK, 2 front obstacle, 4 front range valid, 8 right blocked, 16 front ToF valid, 32 rear blocked |
| 2-3 | fused front distance, mm (0xFFFF none) |
| 4 / 5 | raw / filtered RSSI, dBm (127 none) |
| 6-7 | estimated phone distance, cm (0xFFFF none) |
| 8-9 | front VL6180, mm (0xFFFF none) |
| 10 | right ultrasonic, cm (255 none) |
| 11 | rear VL6180, mm (255 none) |
| 12 | recall: 0 off, 1 measuring, 2 driving, 3 turning, 4 detour, 5 arrived, 6 no BLE, 7 gave up |

## Build and integrate

Top-level `CMakeLists.txt`, after `add_executable(cambot ...)`:

```cmake
include(firmware/src/comm/comm.cmake)
cambot_add_comm(cambot)
```

`main.c`, before `vTaskStartScheduler()`:

```c
#include "comm_safety.h"
comm_safety_start();
```

The chassis code provides the motor output (a weak default in `comm_safety.c` only prints):

```c
void chassis_set_velocity(float v_mps, float w_radps);   // w > 0 turns left
```

`FreeRTOSConfig.h` needs:

```c
#define configNUMBER_OF_CORES           2
#define configUSE_CORE_AFFINITY         1
#define configSUPPORT_PICO_SYNC_INTEROP 1
#define configSUPPORT_PICO_TIME_INTEROP 1
```

After editing `web/index.html`, run `python firmware/src/comm/web/make_web_page.py` and rebuild.

## Using it

- **Web page:** join Wi-Fi `PicoCar` (password `ece5730car`), open `http://192.168.4.1`.
  Joystick, speed slider, stop button, "Come to me" (recall). A top-down view of the car shows the
  distance on each side (front, right, rear; the left has no sensor); each side turns yellow when
  near and red when blocked. When the page is hidden it stops sending, so the car stops.
- **Recall needs BLE.** Safari cannot use Bluetooth, so keep the phone connected to `PicoCar` in
  nRF Connect while using the web page. Without BLE the car waits and reports "no BLE signal".
- **PC tools:** `python tools/test_udp.py` drives over UDP. `python tools/test_dual.py` sends on
  Wi-Fi and BLE together (`pip install bleak`); keys `1` / `2` drop a link, `r` starts recall.
- Use one Wi-Fi client at a time (the page or a tool); two senders fight over the sequence numbers.

### Console (USB serial, every 5 s)

```
[comm]  wifi=<frames>(up) ble=<frames>(up) dup=<dropped> bad=<CRC errors> active=<link> | state= dist=
[rssi]  raw= filt= dist= rejected=
[sens]  front_us= front_tof= right= rear=
[recall] state= legs= turns= avoids= last_diff= last_turn=      (while recall is on)
[tof]   front/rear meas= valid= timeout= last_err= last_raw=
```

Every recall state change also prints a `[recall] A -> B ...` line. Lines printed during the
first second after boot may be missed because USB serial enumerates late; the 5 s lines repeat.

## Testing

### On a PC

```
python firmware/src/comm/tests/run_tests.py
```

Needs a native gcc or clang (Linux, macOS, WSL, MSYS2). Builds and runs six programs: protocol + safety state machine, arbiter (32 checks), RSSI filter (16 checks),
recall (25 checks plus a 600-run simulation), WebSocket framing, SHA-1/Base64. The recall
simulation starts the car 2-5 m from the phone with random heading, ±20 % turn error and
Gaussian RSSI noise; it reaches the phone in about 98 % of runs at 4 dB noise and 85 % at 6 dB.

### On the car

| # | Do | Expect |
|---|---|---|
| 1 | Power on | One beep; `[tof] front ...` and `[tof] rear ...` lines with `meas` increasing, no `absent` |
| 2 | Block each sensor in turn with a hand (hold > 5 s) | Only that sensor's value changes in `[sens]` |
| 3 | Open the web page, push the joystick | `[chassis stub] v=...` follows; each side of the car view tracks the hand |
| 4 | Pull back with nothing behind | Repeating reverse beep |
| 5 | Hand 10 cm ahead, push forward | One beep, auto-reverse ~0.5 s, then "blocked ahead"; turning and reversing still work |
| 6 | Hand 5 cm behind, pull back | Three fast beeps, v = 0 |
| 7 | Lock the phone | Two beeps, state TIMEOUT, v = 0 |
| 8 | `tools/test_dual.py`, drop one link with `1` or `2` | Car keeps going on the other link; both dropped -> stop |
| 9 | Connect BLE (nRF Connect), press "Come to me" | Beep; cycles measure -> drive -> turn; v = 0.20 while driving, w = ±1.20 while turning |
| 10 | Bring the phone within 0.6 m during recall | Short-short-long beep, "Arrived", v = 0 |
| 11 | Hand 25 cm ahead while recall is driving | Turns right 90° (left if the right side is blocked), short detour, measures again |
| 12 | Touch the joystick or stop during recall | Recall ends immediately |
| 13 | Leave connected for 30 min | Console keeps printing, `bad=0`, ToF `timeout` stays low |

## Tuning

- `safety_logic.h`: timeout 200 ms, trigger 200 mm, clear 280 mm, reverse 0.15 m/s for 500 ms.
- `comm_safety.c`: right side 200 / 260 mm, rear 80 mm, ultrasonic schedule.
- `rssi_filter.h`: `A` (RSSI at 1 m) and `n` (path-loss exponent). Calibrate: log `filt` at
  1 m and 3 m; `A` = value at 1 m, `n` = (A - value at 3 m) / 4.77. `R` = variance of raw
  readings at a fixed distance.
- `recall.h`: `RECALL_TURN_SCALE` if turns come out short or long on the real chassis;
  `RECALL_LEG_MS` / `RECALL_SPEED_MPS` for speed; `RECALL_ARRIVE_M` for the stopping distance.
- `buzzer.h`: `BUZZER_FREQ_HZ` (try 2700 if quiet), `BUZZER_PASSIVE 0` for an active module.

## Troubleshooting

| Symptom | Check |
|---|---|
| `[tof] rear absent` / `front absent` | XSHUT wire (GP21 / GP20); SDA and SCL swapped |
| `WARNING: a VL6180 answers at 0x29 while both XSHUT are low` | An XSHUT wire is loose |
| Both ToF read the same or jump around | XSHUT missing: both sensors share 0x29 |
| `front_us` or `right` always 65535 | Trig and Echo swapped, or no power |
| `right` stuck at a few cm | Something within 5 cm of the sensor, or a bad sensor: swap with the front one to see which |
| No beep | Buzzer legs on GP22 and GND; try `BUZZER_FREQ_HZ 2700` |
| Page does not load | Phone on PicoCar? If it warns "no internet", stay connected or turn off mobile data |
| Recall says "no BLE signal" | nRF Connect connected to PicoCar? Is there an `[rssi]` line? |
| Recall wanders | People between car and phone absorb the signal; try open space, or longer `RECALL_LEG_MS` |
