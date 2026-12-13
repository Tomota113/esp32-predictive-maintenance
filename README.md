<div align="center">

# ⚙️ Industrial Predictive Maintenance — ESP32 TinyML & MLOps

[![PlatformIO](https://img.shields.io/badge/PlatformIO-ESP32-E7352C?style=for-the-badge&logo=espressif&logoColor=white)](https://platformio.org/)
[![C++17](https://img.shields.io/badge/Embedded-C%2B%2B17%20(0--Heap)-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)](maintenance_moteur/)
[![TinyML](https://img.shields.io/badge/TinyML-Random%20Forest-0F766E?style=for-the-badge)](maintenance_moteur/include/)
[![Tests](https://img.shields.io/badge/Tests-128%2F128%20Passing-16A34A?style=for-the-badge)](maintenance_moteur/test/)
[![Live Simulator](https://img.shields.io/badge/Live%20Simulator-GitHub%20Pages-0284C7?style=for-the-badge)](https://tomota113.github.io/simulateur-banc-industriel/)

**End-to-end edge predictive maintenance platform for DC motors: real-time 200 Hz vibration DSP & 64-point FFT, zero-heap TinyML Random Forest inference on ESP32, `<100 ms` hardware emergency cutoff FSM, and an automated Python 3 MLOps pipeline.**

[📄 Detailed French Technical Spec](maintenance_moteur/README.md) · [🏗️ Architecture](PROJECT.md) · [🌐 Interactive Web Simulator](https://tomota113.github.io/simulateur-banc-industriel/)

</div>

---

## 🔍 System Architecture

```text
+---------------------------------------------------------------------------------------------------+
|                                      SYSTEM ARCHITECTURE                                          |
|                                                                                                   |
|  [ SENSORS ]                                                                                      |
|  - MPU6050 (I2C Z-axis @ 200 Hz) ---> [ RingBuffer<float, 64> ]                                   |
|  - DHT11 (1-Wire @ 0.5 Hz)       ---> [ Cached Temp ]                                             |
|                                            |                                                      |
|  [ DSP PIPELINE (dsp_pipeline.cpp) ]       v                                                      |
|  - DC Offset Detrending (Zero-mean centering)                                                     |
|  - Feature 1: RMS Vibration Energy                                                                |
|  - Feature 2: Peak Amplitude (Abs / Peak-to-Peak) ===> Feature Vector [RMS, Peak, Freq, Temp]     |
|  - Feature 3: 64-pt Hamming FFT Dominant Freq           |                                         |
|  - Feature 4: Motor / Ambient Temperature               v                                         |
|                                              [ TinyML INFERENCE (include/model.h) ]               |
|                                              - 3-Tree Random Forest (max depth 4)                 |
|                                              - 0 dynamic heap allocations (static memory)         |
|                                              - Output: 0 (Normal) / 1 (Anomaly)                   |
|                                                         |                                         |
|  [ SAFETY FSM & ACTUATION ]                             v                                         |
|  - 5 States: INIT, NORMAL, WARNING, ALARM, MAINT <--- [ 3-Frame Debounce Filter ]                 |
|  - L293D DC Motor PWM (5 kHz 8-bit)                                                               |
|  - Green/Red Status LEDs & 1000 Hz Piezo Buzzer                                                   |
|  - Synchronous Emergency Cutoff (< 100 ms) upon 3 consecutive anomalies                           |
|                                                                                                   |
|  [ PYTHON 3 MLOPS PIPELINE (mlops/run_pipeline.py) ]                                              |
|  - Serial acquisition or physical Gaussian synthetic data generator                               |
|  - Trains scikit-learn RandomForestClassifier & exports static C++ header include/model.h         |
+---------------------------------------------------------------------------------------------------+
```

### Hardware Testbench Concept

<p align="center">
  <img src="Gemini_Generated_Image_7uqz467uqz467uqz.jpeg" alt="Predictive Maintenance Multi-Sensor Testbench Concept" width="760" />
</p>

---

## 📊 Verified Engineering Metrics

| Metric | Measured Result | Target / Limit |
| :--- | :--- | :--- |
| **ESP32 RAM Footprint** | 23,492 bytes (**7.2%**) | < 327,680 bytes |
| **ESP32 Flash Footprint** | 325,673 bytes (**24.8%**) | < 1,310,720 bytes |
| **Dynamic Heap Allocations** | **0 bytes** in steady state | 0 bytes |
| **DSP Latency (64-pt FFT)** | **< 2.5 ms** | < 10.0 ms |
| **TinyML Inference Latency** | **< 35 µs** | < 100 µs |
| **Emergency Cutoff Reaction** | **< 10 µs** software / **< 100 ms** motor | < 100 ms |
| **Automated Test Suite** | **128 / 128 passing (100%)** | 115 C++ (5 Tiers + ASan/UBSan) + 13 Python MLOps |

---

## 🚀 Quick Start

All source code, firmware, tests, and MLOps scripts live under [`maintenance_moteur/`](maintenance_moteur/):

### 1. Run the Automated Test Suite (No Hardware Required)

```bash
cd maintenance_moteur
./scripts/run_all_tests.sh

# Or run suites individually:
make clean && make test          # 115 embedded C++ unit, boundary, endurance & fuzz tests
make sanitize                    # AddressSanitizer & UndefinedBehaviorSanitizer audit
python3 -m unittest discover -s mlops/tests -v   # 13 MLOps & Python↔C++ equivalence tests
```

### 2. Build & Flash Firmware (PlatformIO)

```bash
cd maintenance_moteur
pio run -e esp32dev
pio run -e esp32dev -t upload
pio device monitor -b 115200
```

### 3. Train & Export TinyML Model (`include/model.h`)

```bash
cd maintenance_moteur
pip install -r mlops/requirements.txt

# Synthetic dataset generation + training + C++ header export
python3 mlops/run_pipeline.py --synthetic --samples 200 --seed 42 --non-interactive

# Live acquisition over ESP32 serial port
python3 mlops/run_pipeline.py --port /dev/ttyUSB0 --samples 200
```

### 4. Interactive Serial Fault Injection

Once connected at `115200` baud, the non-blocking serial parser supports live fault injection:

- `INJECT_VIB` — Toggle abnormal vibration injection (65 Hz, 3.5 m/s²) → triggers `WARNING` → `ALARM` & motor cutoff
- `INJECT_TEMP` — Toggle thermal drift injection (80.0 °C) → triggers TinyML anomaly & emergency cutoff
- `RESET` — Reset safety FSM and restart motor
- `STATUS` / `HELP` — Print full hardware & software diagnostics

---

## 📚 Documentation

- **[`maintenance_moteur/README.md`](maintenance_moteur/README.md)** — Complete French engineering dossier, pinout, and jury presentation protocol.
- **[`PROJECT.md`](PROJECT.md)** — Detailed architecture specification and component map.
- **[Interactive Simulator (`simulateur-banc-industriel`)](https://tomota113.github.io/simulateur-banc-industriel/)** — Browser-based companion dashboard.
