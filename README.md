# Sonic Alert: Edge-Triggered Sound Event Detection System

## Overview
Sonic Alert is an embedded IoT acoustic monitoring and real-time alert system built on an ESP32 microcontroller, an INMP441 I2S MEMS digital microphone, and a custom Telegram bot interface.

The system processes digital audio streams directly at the edge, applying frequency band filtering, sustained duration checks, and threshold validation to eliminate ambient background noise false positives before dispatching instant notifications and real-time audio log captures to Telegram. It also includes local LED visual feedback and physical hardware controls for reliable field operation.

---

## Features
- **Edge Digital Audio Sampling**: High-precision 16 kHz I2S digital audio acquisition using the INMP441 MEMS microphone module.
- **FFT Spectral Frequency Analysis**: Real-time Fast Fourier Transform (FFT) processing to extract dominant frequency peaks and spectral energy across 5 customizable frequency bands.
- **Noise Filtering & Threshold Validation**: Configurable RMS noise gating and sustained duration checks to eliminate low-level background noise.
- **Telegram Bot Integration**: Remote state control, live telemetry, and instant event notifications dispatched via Telegram Bot API.
- **Remote Calibration System**: Interactive `/calibrate` command to measure background noise levels and suggest optimal RMS thresholds dynamically.
- **Impact-Like Event Heuristic**: Dedicated rule engine (Peak-to-Peak to RMS ratio & multi-band energy distribution) to visually indicate sharp impact-like sound events.
- **Hardware Controls & Indicators**: Dual LED status indicators (Wi-Fi status and Impact Triggered) with an integrated physical arm/disarm switch.

---

## Technologies Used
- **Microcontroller**: ESP32 (NodeMCU / ESP32-WROOM-32)
- **Sensor**: INMP441 MEMS I2S Digital Microphone Module
- **Programming Language**: C++ / Embedded C
- **Framework & Core**: Arduino ESP32 Core
- **Protocols**: I2S (Inter-IC Sound), Wi-Fi (802.11 b/g/n), TLS, REST / Telegram Bot API
- **Libraries**:
  - `driver/i2s.h` (Native ESP32 I2S Peripheral Driver)
  - `arduinoFFT` (Fast Fourier Transform signal processing)
  - `UniversalTelegramBot` (Telegram API wrapper)
  - `ArduinoJson` (JSON parsing for Telegram payloads)
  - `WiFi` & `WiFiClientSecure` (Network connectivity)

---

## Project Structure
```text
Sonic-Alert-ESP32/
│
├── README.md                 # Complete project documentation
├── IoT_Project_Report.pdf    # Full academic project report
│
├── docs/                     # Project media and visual assets
│   ├── diagram.jpg           # Hardware wiring setup
│   ├── bot1.jpg              # Telegram bot commands interface
│   ├── bot2.jpg              # Live alert notifications & calibration log
│   └── serial.png            # Serial monitor data log output
│
└── src/                      # Firmware source code
    └── Sonic_Alert/
        └── Sonic_Alert.ino   # Main ESP32 Arduino sketch
```

---

## Main Functionalities

### Audio Acquisition & Sampling
- Reads raw digital audio samples from the INMP441 MEMS microphone over the I2S protocol.
- Operating sampling frequency: **16,000 Hz**.
- Frame size: **256 samples per frame**.
- Nominal bin spacing: $\Delta f = \frac{16,000}{256} = 62.5 \text{ Hz}$.

### Spectral Feature Extraction & Filtering
- **Root Mean Square (RMS)**: Evaluates frame signal strength ($RMS = \sqrt{\frac{1}{N}\sum x_i^2}$).
- **Peak-to-Peak Amplitude**: Captures sample variation by measuring minimum to maximum amplitude displacement.
- **Energy Distribution Across 5 Bands**:
  - Band 1 (Low): $< 250 \text{ Hz}$
  - Band 2 (Low-Mid): $250 - 499 \text{ Hz}$
  - Band 3 (Mid): $500 - 1,499 \text{ Hz}$
  - Band 4 (High-Mid): $1,500 - 2,999 \text{ Hz}$
  - Band 5 (High): $3,000 - 8,000 \text{ Hz}$

### Impact-Like Sound Detection (Yellow LED Logic)
Activates the yellow LED status indicator when sound events satisfy a strict heuristic set:
1. $RMS \ge \text{Configured Threshold}$
2. $\text{Peak-to-Peak} \ge 3 \times RMS$
3. At least 3 of the 5 frequency bands each contain $\ge 8\%$ of the total frame energy.

---

## Hardware Pin Mapping

| Component | Pin / Signal | ESP32 GPIO | Function |
| :--- | :--- | :--- | :--- |
| **INMP441 Mic** | SCK (Serial Clock) | GPIO 26 | I2S Bit Clock |
| | WS (Word Select) | GPIO 25 | I2S LR Clock |
| | SD (Serial Data) | GPIO 33 | I2S Audio Data Line |
| | L/R (Left/Right) | GND | Selects Left Channel |
| | VDD & GND | 3.3V & GND | Power Supply & Ground |
| **Green LED** | Connection Status | GPIO 23 | Wi-Fi State Indicator |
| **Yellow LED** | Impact Indicator | GPIO 21 | Heuristic Event Visual Indicator |
| **Switch** | Physical Control | GPIO 13 | System Arm / Disarm Control |

---

## Configuration & Telegram Commands

| Command | Description |
| :--- | :--- |
| `/start` or `/help` | Displays available bot commands and system information. |
| `/enable` / `/disable` | Remotely starts or pauses acoustic monitoring. |
| `/status` or `/stats` | Reports current configuration parameters and event counters. |
| `/calibrate` | Samples background noise for 5 seconds and suggests an updated RMS gate. |
| `/config threshold VALUE` | Sets the internal RMS noise gate threshold. |
| `/config duration MS` | Configures minimum sustained noise duration in milliseconds. |
| `/freq MIN MAX` | Applies a custom frequency range filter (or `/freq off` to clear). |
| `/band N on/off` | Toggles detection for specific frequency bands ($N \in [1..5]$). |
| `/allbands` / `/nobands` | Enables or disables all 5 frequency bands at once. |
| `/mute` / `/unmute` | Mutes Telegram notifications for 1 hour or resumes alerts. |
| `/sleep` / `/wakeup` | Toggles between slower energy-saving and normal monitoring behavior. |

---

## Experimental Setup & Baseline Parameters

### Default Configuration Values
| Parameter | Value |
| :--- | :--- |
| Sampling Frequency | 16,000 Hz |
| FFT Frame Length | 256 samples |
| Frequency Bin Spacing | 62.5 Hz |
| Default RMS Threshold | 180,000 processed sample units |
| Required Duration | 150 ms |
| Notification Cooldown | 6 seconds |

### System Overview Media

| Hardware Setup | Telegram Interface | Serial Monitor Output |
| :---: | :---: | :---: |
| ![Hardware Setup](docs/bot2.jpg) | ![Telegram Bot](docs/bot1.jpg) | ![Serial Output](docs/serial.png) |

---

## How to Run the Project

### Option 1 — Local Arduino IDE Setup
1. Download and install [Arduino IDE](https://www.arduino.cc/en/software).
2. Install the **ESP32 Board Support Package** via Board Manager.
3. Install required libraries using Arduino Library Manager:
   - `UniversalTelegramBot`
   - `ArduinoJson`
   - `arduinoFFT`
4. Open `src/Sonic_Alert/Sonic_Alert.ino` in Arduino IDE.
5. Update network credentials and Telegram parameters in the sketch:
   ```cpp
   const char* ssid = "YOUR_WIFI_SSID";
   const char* password = "YOUR_WIFI_PASSWORD";
   #define BOTtoken "YOUR_TELEGRAM_BOT_TOKEN"
   #define CHAT_ID "YOUR_TELEGRAM_CHAT_ID"
   ```
6. Select your target board (**ESP32 Dev Module**), choose the correct serial COM port, and flash the code.

---

## Challenges
- Maintaining real-time I2S sampling while processing FFT calculations and network requests.
- Eliminating false triggers from ambient room noise without missing short acoustic events.
- Managing Wi-Fi reconnection stability and Telegram API polling non-blocking delays on the ESP32.

---

## Future Improvements
- **Embedded TinyML Models**: Deploy a trained audio classification model (e.g., Edge Impulse) to replace rule-based heuristics and accurately distinguish glass breaks, claps, or fallen objects.
- **Non-Volatile Storage (NVS)**: Persist custom user threshold settings across system restarts.
- **Enhanced Security**: Enable strict TLS certificate validation and secure credential partitions.
- **Additional Audio Features**: Incorporate spectral flux and crest factor metrics to improve event detection accuracy.

---

## Author
Tarek Rajab

---

## License
This project is licensed under the MIT License.
