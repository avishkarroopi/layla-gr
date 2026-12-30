# Layla GR

Layla GR is a small 4 wheel drive home robot that my AI assistant, Layla, can drive. The ESP32 on the robot connects to the Layla server over MQTT, and Layla sends it short movement commands. I built it as part of my work at Tryvanta, moving Layla from software into a robot that can move around the house.

![Layla GR from the side](photos/layla-gr-side.jpg)

![Layla GR from the front](photos/layla-gr-front.jpg)

## Hardware

- ESP32 DevKit V1
- TB6612FNG dual motor driver (the first version used an L298N)
- 4 TT gear motors with yellow wheels, on a two-layer acrylic chassis
- 2x 18650 battery pack for the motors, with the ESP32 on its own USB power
- HC-SR04 ultrasonic sensor on the front
- PIR motion sensor and SG90 micro servo, both visible in the photos
- An Android tablet on board running my LaylaFace app, which works as the robot's face and camera

A note on the current firmware: the TB6612FNG uses GPIO 18 and 19 for BIN1 and BIN2, which were the servo and echo pins in the earlier wiring. Because of that, `ENABLE_SONAR` and `ENABLE_SERVO` are set to `false` in this version, so the ultrasonic sensor and servo are not active right now. The code for them is still in the sketch. The firmware also has a `tryvanta/robot/001/pir/state` topic defined, but it does not read the PIR sensor yet.

## How it works

**MQTT over TLS.** The robot connects to the Layla server on port 8883. It publishes its status, firmware version, IP address and motor state, and listens for commands.

The main command topic is `tryvanta/robot/001/motor/set`:

```json
{"action":"forward","speed":200,"duration_ms":600}
```

`action` can be `forward`, `backward` (or `reverse`), `left`, `right`, `stop` or `soft_stop`. `speed` is 0 to 255.

There are also topics for the servo (`servo/set`, an angle or `"action":"nod"`) and for the mode (`mode/set`, `follow` or manual). The follow mode uses the ultrasonic sensor, so it only does something when the sonar is enabled.

**Safety timeout.** Every movement command carries a `duration_ms`, and it can be at most 2000 ms. When the time runs out, the motors stop. Joystick control from Layla sends 600 ms bursts while the joystick is held, so if the link drops, the robot stops by itself within a fraction of a second. There is also a hardware timer that cuts the motor outputs even if the main loop is busy with Wi-Fi or TLS. If Wi-Fi or the MQTT connection drops while the robot is moving, it stops too.

**Local UDP control.** The on-board tablet can send commands straight to the robot over UDP on port 4210, on the local network, for low latency. Each UDP command has to carry the OTA password as its key. Sending `PING` or `DISCOVER` makes the robot reply with its IP address.

**Over-the-air updates.** After the first flash over USB, new firmware can be uploaded over Wi-Fi with ArduinoOTA. The robot shows up as `layla-gr.local`, and the motors are stopped before an update starts.

**Serial commands** (115200 baud):

- `F 500`, `B 500`, `L 300`, `R 300`: move forward, backward, left or right for that many milliseconds (max 2000). You can add a speed, for example `F 500 180`.
- `S`: stop
- `V 150`: set speed
- `D`: print the distance reading
- `STATUS`: print firmware, motion, Wi-Fi and MQTT status
- `FOLLOW ON` / `FOLLOW OFF`: switch follow mode
- `SERVO 0..180` and `NOD`: servo commands (only when the servo is enabled)

## Files

- `firmware/LaylaGR/`: the main robot firmware
- `firmware/LaylaGR/secrets.h.example`: template for Wi-Fi and MQTT settings
- `firmware/TB6612_MotorTest/`: a test sketch I used to check each motor channel, PWM speed control and the 4WD movements on the TB6612FNG
- `photos/`: photos of the robot

## Setup

1. Copy `firmware/LaylaGR/secrets.h.example` to `firmware/LaylaGR/secrets.h` and fill in your Wi-Fi networks, MQTT broker, MQTT username and password, and an OTA password. `secrets.h` is in `.gitignore`, so it will not be committed.
2. Install the ESP32 Arduino core, version 2.x. The code uses the `ledcSetup` / `ledcAttachPin` API, which changed in core 3.x.
3. Install the PubSubClient library.
4. Open `firmware/LaylaGR/LaylaGR.ino`, select an ESP32 Dev Module board, and flash it over USB.
5. Open the Serial Monitor at 115200 baud to see the boot message and try the serial commands.

## What's next

The next step I want to work on is camera-based navigation using the tablet's camera. The firmware already has this in mind: the sonar is switched off with a comment saying "Camera-only navigation". I would also like to get the ultrasonic sensor, servo and PIR working again alongside the TB6612FNG.

## About

Built by Avishkar Roopi Gurram, founder of Tryvanta.

- Layla: https://layla.tryvanta.in
- LinkedIn: https://www.linkedin.com/in/avishkar-roopi
- GitHub: https://github.com/avishkarroopi

## License

MIT. See [LICENSE](LICENSE).
