# BALCEBOT - Self Balancing Robot

BALCEBOT is an ESP32 self-balancing robot with a local Wi-Fi dashboard for tuning PID parameters. Firmware runs the balance controller and saves PID settings to NVS; the dashboard lets you update them from a browser on the same computer.

## Project layout

```text
.
├── dashboard/
│   ├── app.py
│   ├── requirements.txt
│   ├── static/
│   │   └── style.css
│   └── templates/
│       └── index.html
├── firmware/
│   ├── BALCEBOT_V3.ino
│   └── wifi_secrets.example.h
├── .gitignore
└── README.md
```

## Hardware and software

- ESP32 (38-pin board), MPU6050, and TB6612FNG motor driver.
- Arduino IDE with the `MOTOR_TB6612FNG` and `MPU6050` libraries installed.
- Python 3.10 or later and a modern browser.
- The computer and ESP32 must be connected to the same trusted 2.4 GHz Wi-Fi network.

## Configure and upload firmware

1. Copy `firmware/wifi_secrets.example.h` to `firmware/wifi_secrets.h`.
2. Set `BALCEBOT_WIFI_SSID` and `BALCEBOT_WIFI_PASSWORD` in `wifi_secrets.h`. This file is ignored by Git and should not be committed.
3. Open `firmware/BALCEBOT_V3.ino` in Arduino IDE. Ensure `wifi_secrets.h` is next to the sketch and install the listed Arduino libraries if needed.
4. Select the correct ESP32 board and port, then upload the firmware.
5. The firmware advertises `balcebot.local` using mDNS and prints its IP address in Serial Monitor. Some phone hotspots do not support mDNS; use the printed IP if the hostname cannot be reached.

The robot control API has no user authentication. Use a private, trusted Wi-Fi network and keep the robot's physical power switch accessible.

## Run the dashboard

From the project root, install the Python dependency and start the dashboard:

```sh
python -m pip install -r dashboard/requirements.txt
python dashboard/app.py
```

Open `http://127.0.0.1:5000` on the same computer. The dashboard server binds to localhost; it connects onward to the ESP32 over Wi-Fi.

## Connect and tune

1. Connect the ESP32 and computer to the same Wi-Fi network.
2. Enter `balcebot.local` in **Alamat robot**. If it is unavailable, enter the ESP32 IP from Serial Monitor or the hotspot's connected-device list.
3. Select **Hubungkan** to load the PID values currently used by the firmware.
4. Edit the values and select **Kirim parameter**. Firmware applies the update and saves it to NVS after about 1.5 seconds without another change.

| Parameter | Accepted range |
| --- | ---: |
| Kp | 0–100 |
| Ki | 0–50 |
| Kd | 0–50 |
| Target angle | −10–10 degrees |

The guided tuning panel suggests small changes based on symptoms. Suggestions only populate the form; they do not move the motors or send values automatically. Change one parameter per test and observe the robot in a safe area.

## Serial Monitor controls

Set the baud rate to 115200. The firmware also accepts direct commands:

- `P = 18.5`, `I = 2.0`, `D = 1.35`, or `TGT = -1.0` to update a value.
- `+` / `-` to adjust the target by 0.5 degrees; `0` resets it.
- `r` resets the angle filter and integral; `s` saves and prints configuration.
- `w` retries Wi-Fi; `x` clears saved configuration and restores defaults.

## Troubleshooting

- **ESP32 cannot connect:** confirm the hotspot is 2.4 GHz and the SSID/password in `wifi_secrets.h` match.
- **Dashboard cannot connect:** verify both devices are on the same network. Some hotspots isolate clients; use a router that permits device-to-device communication or disable client isolation.
- **Hostname does not resolve:** use the ESP32 IP printed at boot.
- **PID update is rejected:** verify the firmware includes the Wi-Fi PID API and all values are within the accepted ranges.
- **Port 5000 is busy:** stop the other process using the port before starting the dashboard.

## Safety

Test in an open area with a support rig that does not obstruct the wheels. Keep a physical power switch ready to stop the motors if the robot behaves unexpectedly. Tune only on a trusted private network.
