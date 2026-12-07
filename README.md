# Resilient Telemetry Node with Power-Budget Mode

ESP32 + MPU6050 tilt monitor that keeps sampling through network outages,
slows its publishing when nothing is happening, and streams to a browser
dashboard over MQTT.

```
firmware/main.ino     ESP32 firmware (Arduino framework)
diagram.json          Wokwi circuit
libraries.txt         Wokwi library list (PubSubClient)
dashboard/index.html  Live dashboard (single file)
```

## Wiring

```
        ESP32 DevKit C v4                    MPU6050
      +-------------------+              +-------------+
      |               3V3 |------------->| VCC         |
      |               GND |--------------| GND         |
      |           GPIO 21 |<------------>| SDA         |
      |           GPIO 22 |------------->| SCL         |
      |                   |              +-------------+
      |           GPIO 18 |----[ 220 R ]----(A) RED LED (C)----+
      |               GND |------------------------------------+
      +-------------------+
```

## Architecture

```
 +---------+  I2C   +-------------------- ESP32 ---------------------+
 | MPU6050 |------->| core 1: 50 ms timer ISR sets flag              |
 +---------+ 100 ms |         loop(): tilt -> power mode -> LED      |
                    |                      |                         |
                    |                      v                         |
                    |           50-slot ring buffer (RAM)            |
                    |                      |                         |
                    | core 0: netTask: Wi-Fi/MQTT retry + publish    |
                    +----------------------|-------------------------+
                                           | MQTT :1883
                                           v
                               +-----------------------+
                               |   broker.hivemq.com   |
                               +-----------------------+
                                           | MQTT over WSS :8884
                                           v
                               +-----------------------+
                               |  dashboard/index.html |
                               +-----------------------+
```

`PubSubClient::connect()` blocks while waiting for the broker, so networking
runs in a separate FreeRTOS task. `loop()` has no `delay()` and is never held up
by a reconnect. The network task yields with `vTaskDelay`.

## Power-Budget Mode

| Mode | Entered when | Tilt check | Publish | LED |
|---|---|---|---|---|
| `ACTIVE` | tilt >= 25 deg, or a backlog is flushing, or the sensor fails | 100 ms | 200 ms (5 Hz) | ON |
| `ECO_BUDGET` | tilt < 25 deg for more than 5 s and nothing to flush | 100 ms | 1000 ms (1 Hz) | OFF |

- ECO sends **80% fewer messages**, which cuts Wi-Fi transmit time.
- Detection does not slow down: tilt is still checked every 100 ms, and a switch
  to `ACTIVE` publishes immediately.
- This is a reduction in message rate, **not a measured 80% power saving**. The
  radio stays associated, the CPU stays awake, and Wokwi does not model current.
  Measure on real hardware before quoting a power figure.
- While offline, a stable device stays at 1 Hz even though the buffer is not
  empty. This stretches buffer coverage from 10 s to 50 s.

## Offline buffering

Every reading goes into a 50-item circular buffer and leaves it only after
`publish()` succeeds. After reconnection the backlog is sent oldest first, about
20 messages per second at most, marked `"buffered": true`.

**What is guaranteed:** no loss for outages that fit in the buffer, once the
device has noticed the link is down. That is about **50 s in ECO** or **10 s in
ACTIVE**.

**Limits:**
- Longer outages overwrite the oldest records (logged on Serial).
- PubSubClient publishes at QoS 0. Messages written to a connection that has
  silently died, before it is detected, can be lost.
- The buffer is in RAM, so a reset or power cut clears it.
- The dashboard only receives what is published while it is open.

For true end-to-end delivery you would need QoS 1 with acknowledgements and
storage in flash.

## Payload

```json
{"ts_ms":12345,"uptime_s":12,"free_heap":245000,"tilt_deg":14.2,"led":"OFF","power_mode":"ECO_BUDGET","buf_count":0,"buffered":false}
```

`ts_ms`, `uptime_s`, `free_heap`, `tilt_deg`, `led` and `power_mode` are captured
when the reading is taken. `buf_count` is the number of records still queued
behind this one when it is sent. `tilt_deg` is the angle between gravity and the
sensor's Z axis (0 = flat).

## Security

- The firmware holds no private credentials. `Wokwi-GUEST` is an open simulated
  network, so its password is `""`. Anything committed to a public repo stays in
  its history even if you delete it later.
- For real hardware, put credentials in `firmware/secrets.h` (already in
  `.gitignore`) and include it from the sketch.
- `broker.hivemq.com` is a **public test broker**: unencrypted on port 1883, no
  authentication. Anyone who knows the topic can read it or publish fake data.
  Use a private broker with TLS and authentication for anything real.

## Run it

1. Go to <https://wokwi.com>, create a new **ESP32** project.
2. Replace `sketch.ino` with the contents of `firmware/main.ino`.
3. Replace `diagram.json` with the one in this repo.
4. Add a file named `libraries.txt` containing `PubSubClient` (or add it in the
   Library Manager tab).
5. Press **Play**. Wait for `[net] MQTT connected` in the Serial Monitor.
6. Open `dashboard/index.html` in a browser (needs internet for mqtt.js and the
   broker).

For the Arduino IDE, the sketch must sit in a folder with the same name
(`main/main.ino`); set `WIFI_CHANNEL` to `0` and use your own network.

## Test it

| Do this | Expect |
|---|---|
| Leave the sensor flat for 5+ s | `ECO_BUDGET`, LED off, 1 packet/s |
| Click the MPU6050, set acceleration X = 0.7, Z = 0.7 | about 45 deg, `ACTIVE`, LED on, 5 packets/s |
| Set X = 0, Z = 1 again | back to `ECO_BUDGET` after 5 s |
| Type `o` in the Serial Monitor, wait 20 s | packets stop |
| Type `n` | highlighted `buffered: true` rows arrive oldest first |

A few `buffered: true` packets right after boot are normal: they were sampled
before Wi-Fi and MQTT were up. If the Serial Monitor does not accept `o`/`n`,
click inside it and press Enter after the letter.
````[cite: 4]
