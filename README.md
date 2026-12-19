# QLiteArmer — HD Armer and Full OSD with Dual‑Core RP2040 Telemetry MSP DisplayPort Processor

![QLiteArmer Custom PCB — Fully Assembled](images/QLiteArmer_Details.png)

QLiteArmer is a dual‑core RP2040‑based telemetry OSD and HD arming system designed for FPV pilots, RC FPV vehicles, RC builders, and embedded developers.  
It provides:

- Full Betaflight‑style OSD for DJI O3/O4 and Walksnail Avatar HD  
- GPS + barometer telemetry processing  
- CRSF/ELRS channel breakout  
- PWM‑based arming (Channel 5)  
- 8‑channel servo expansion  
- Deterministic, non‑blocking architecture  

QLiteArmer is an OSD and arming module — arming is **controlled by RC PWM Channel 5**.

**[Get the QLiteArmer PCB Short Kit Here](https://www.etsy.com/shop/BSRC?section_id=59459029)**

---

![QLiteArmer Custom PCB — Fully Assembled](images/OSD_Sample_01.jpg)

## ✨ Features

### **Full OSD Engine (MSP DisplayPort)**
QLiteArmer includes a complete Betaflight‑compatible OSD renderer supporting:

- Satellite count  
- Pack voltage  
- Cell voltage  
- Vertical speed  
- RC link quality (ELRS LQ)  
- Distance from home  
- Altitude  
- Ground speed  
- Total trip distance  
- Latitude / longitude  
- Home arrow (16‑direction)  
- Ground radar of home  
- Crosshair  
- Flight timer  
- Throttle value  
- Compass heading

Compatible with:

- **DJI O3 / O4 Air Unit**
- **Walksnail Avatar HD (Goggles X / VTX)**

Uses Betaflight character mappings and custom glyphs for home arrow rendering.

---

## 🖼 Betaflight-Compatible Character Map (Walksnail Avatar HD)

This project includes a full custom character map matching Betaflight’s DisplayPort glyph layout, adapted for Walksnail Avatar HD.

<img src="images/first_column_ascii_map.png" alt="Betaflight-Compatible Character Map (Walksnail Avatar HD)" style="background-color: black;">
---

## 🎮 PWM‑Based Arming (Channel 5)

Arming is now **100% PWM‑based**:

- Uses RC Channel 5 (default)
- Arms when the RC Channel 5 value is at least 1700 µs for 150 ms (defaults)
- Disarms when the RC Channel 5 value is below 1600 µs for 150 ms (defaults)

This ensures predictable, pilot‑controlled arming behavior.

---

## 🛰 Telemetry System

### **GPS Telemetry**
- Background baud detection (115200, 9600, 38400, 57600, 19200, 230400, 4800)
- Automatic temporary configuration for modern and legacy u-blox receivers
- Targets 115200 baud and 10 Hz navigation updates, with verified 5 Hz fallback
- Measures actual GGA/NAV-PVT position output rate, including before satellite lock
- Retains existing settings for NMEA receivers without supported u-blox configuration
- Retries automatically for delayed startup or GPS connection loss
- Home position lock  
- Distance from home  
- Bearing to home  
- Ground radar showing home  
- Ground speed  
- Latitude / longitude  
- Total trip distance  
- GPS fix + satellite count  

### **Barometer (BMP280)**
- Altitude (cm)  
- Vertical speed (cm/s)  

### **Battery Monitoring**
- VBAT via ADC  
- Configurable voltage divider  
- Pack voltage displayed in OSD  
- Per cell voltage  

### **Units**
- Metric or Imperial (configurable)

---

## 🧩 Servo Expansion (8‑Channel PWM Output)

QLiteArmer includes a hardware‑accurate servo expander:

- 8 PWM outputs  
- Per‑channel min/max mapping  
- Per‑channel failsafe values  
- Fixed 50 Hz PWM output (20 ms period)  
- CRSF/ELRS channel passthrough  
- Ultra‑stable RP2040 hardware PWM  

Define individual channel range and failsafe in the config.h file:
This example customizes CH6 to an expanded 500–2500 µs range; the default is 988–2012 µs.
```C
static const ChannelMap CH_MAP[8] = {
    {988, 2012, 1500},   // CH1
    {988, 2012, 1500},   // CH2
    {988, 2012, 1000},   // CH3 (Throttle failsafe = 1000)
    {988, 2012, 1500},   // CH4 
    {988, 2012, 1500},   // CH5
    {500, 2500, 1500},   // CH6 (expanded range example)
    {988, 2012, 1500},   // CH7
    {988, 2012, 1500}    // CH8
};
```

---

## ⚠️ ESC Safety and Failsafe Configuration

**Always secure the plane on the bench and remove the propeller before powering the ESC for setup, calibration, firmware testing, or failsafe checks. Remove all propellers on multi-motor aircraft.**

Only **Channel 3** is configured with a **1000 µs throttle failsafe** by default. The other channels default to **1500 µs**, which can command a motor to run on an ESC that uses minimum throttle to stop.

**If you connect an ESC to any channel other than CH3, you must set that channel's `failsafeUs` in `QLiteArmer/config.h` to the correct motor-stopped value for your ESC before powering it.** Configure every ESC output individually, including a second ESC on CH6. QLiteArmer cannot automatically identify which outputs are connected to ESCs.

Each `CH_MAP` entry is `{minUs, maxUs, failsafeUs}`. The third value controls the output during PWM startup and when loss of valid ELRS channel data triggers failsafe. For example, for an ESC on CH6 that uses 1000 µs to stop, replace the CH6 entry with:

```C
    {988, 2012, 1000},   // CH6: ESC with 1000 µs stopped-throttle failsafe
```

Use the range and stopped-throttle value required by your ESC; a bidirectional ESC may require a neutral value instead. Save the configuration, rebuild, and upload the firmware after making changes.

With the propeller removed, verify that the motor remains stopped during startup, when QLiteArmer is restarted while the ESC stays powered, and when the radio link is lost. **Motor outputs now require the stopped-throttle position before release after startup or RC link loss.** Non-motor servo outputs recover immediately when valid channel data returns. Mark every ESC output in `MOTOR_OUTPUT_MASK`; only CH3 is marked by default. Channel 5's HD/VTX arming state does not gate the ESC PWM outputs; do not treat it as a motor safety lock.

---

## v1.06 — RC Control Isolation and Stall Protection

- Dedicated RC core for fast startup and control independent of GPS/OSD initialization.
- Added control-stall failsafe and hardware watchdog protection.
- Added stopped-throttle recovery interlock for configured motor outputs.
- Fixed MSP request parsing bounds and consolidated VTX serial ownership.
- GPS auto-configuration targets 10 Hz with verified 5 Hz fallback; existing OSD layout and heading retention are preserved.

Core 0 exclusively owns CRSF/ELRS reception, PWM updates, and bounded optional receiver-telemetry TX. Core 1 owns GPS, barometer/ADC, MSP/VTX communication, OSD, LEDs, and USB logging. The cores exchange bounded snapshots/telemetry frames through queues with no locks or waiting. A full queue drops optional data; a stopped OSD core does not request a reset of a working RC core. Each core has a separate 8 KB stack.

A dedicated hardware timer interrupt checks control progress every 5 ms. Missing valid RC channel frames for 100 ms applies every output's configured `failsafeUs`. A control-loop gap of 100 ms latches a control fault and applies failsafe at the next alarm check, nominally within 100-105 ms if interrupts can run. The control loop cannot restore normal outputs after this fault. Only a completed RC/PWM pass services the 500 ms hardware watchdog; the timer interrupt never services it. If the RC core cannot progress, the watchdog resets the processor even if interrupts have stopped. These are configured thresholds, not measured end-to-end motor-stop times: the PWM period is 20 ms, and ESC behavior during missing pulses/reset depends on the ESC and must be checked.

On every boot (including watchdog recovery) and after RC link loss, outputs marked in `MOTOR_OUTPUT_MASK` remain at their configured failsafe values until all marked channels are held within 100 microseconds of their configured stopped-throttle values for 200 ms with fresh RC data. Non-motor outputs can respond while motors remain inhibited. The default mask is CH3 only. For a second ESC on CH6, use `(1u << 2) | (1u << 5)` and configure **both** ESC failsafe values. A neutral-stop bidirectional ESC needs its correct neutral value. No watchdog or interlock can infer which outputs actually have motors connected.

The MSP parser rejects requests longer than 64 bytes, consumes request payloads without storing them, checks checksums, and abandons partial packets after a 30 ms byte gap. VTX reception uses one parser rather than two competing readers. The OSD renderer, compass/home-arrow retention, unit selection, and layout are unchanged. GPS auto-configuration targets 10 Hz with verified 5 Hz fallback; unknown receivers with unsupported configuration commands keep their existing settings.

### v1.06 firmware downloads — Waveshare RP2040 Zero

- [Imperial — QLiteArmer.ino.v1.06_imperial.uf2](QLiteArmer.ino.v1.06_imperial.uf2)
- [Metric — QLiteArmer.ino.v1.06_metric.uf2](QLiteArmer.ino.v1.06_metric.uf2)

Copy only the selected UF2 file to the board's `RPI-RP2` bootloader drive. Both variants include the v1.06 RC safety changes. The older v1.05 files do not include these protections. When building from source, select the desired units with `OSD_UNITS` in `QLiteArmer/config.h`.

---

## ⚙ Pin Map

| Function | Pin(s) | Notes |
| --- | --- | --- |
| **CRSF / ELRS UART** | GP8 (TX), GP9 (RX) | Primary RC link |
| **MSP UART (VTX)** | GP0 (TX), GP1 (RX) | DJI / Walksnail |
| **I²C (BMP280)** | GP4 (SDA), GP5 (SCL) | Barometer |
| **VBAT ADC** | GP26 | Voltage divider |
| **PWM CH1–CH8** | 13, 12, 11, 10, 7, 6, 3, 2 | Servo/motor outputs |
| **RGB LED** | GP16 | Onboard WS2812 |
| **GPS** | GP14 (TX), GP15 (RX) | 4‑wire GPS |

---
## Software & Environment Setup

This project is built for the Raspberry Pi Pico / RP2040 / RP2350 architecture using the Arduino IDE. Follow the steps below to configure your development environment.

### 1. Install the Board Support Package (BSP)
You must use the Arduino Pico core maintained by Earle F. Philhower, III. 

1. Open the Arduino IDE.
2. Navigate to **File** -> **Preferences**.
3. Locate the **Additional Boards Manager URLs** field and paste the following URL:
   ```
   https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json
   ```
4. Click **OK**.
5. Go to **Tools** -> **Board** -> **Boards Manager...**
6. Search for `Pico` or `Philhower` and install **Raspberry Pi Pico/RP2040/RP2350** by *Earle F. Philhower, III*.
7. Once installed, go to **Tools** -> **Board** -> **Raspberry Pi Pico/RP2040** and select **Waveshare RP2040 Zero**.

### 2. Install Required Libraries
Open the Arduino Library Manager (**Tools** -> **Manage Libraries...** or press `Ctrl+Shift+I` / `Cmd+Shift+I`) to search for and install:

* **Adafruit BMP280 Library** (by Adafruit)
* **NeoPixelBus** (by Makuna)

> 💡 **Note:** When installing the `Adafruit BMP280` library, the IDE will ask to install required dependencies (like `Adafruit BusIO` and `Adafruit Unified Sensor`). Make sure to select **Install All** so everything compiles successfully.
---

## 🛠 Hardware Overview

### **QLiteArmer Custom PCB**
![QLiteArmer Custom PCB — Bare Board](images/QLiteArmer_board_00.png)

### **QLiteArmer Custom PCB — Fully Assembled**
![QLiteArmer Custom PCB — Fully Assembled](images/QLiteArmer_board_01.png)

## 🧰 Parts List (with Affiliate Links)

These are the recommended components for building a complete QLiteArmer module.  
All links are affiliate links that help support the project at no additional cost.

### **Core Components**
- **QLiteArmer PCB Board by Qrome**  
  https://www.etsy.com/shop/BSRC?section_id=59459029

- **RP2040‑Zero**  
  https://amzn.to/4v0oCKq

- **M100-5883 GPS (115200 bps 5Hz - 10Hz)**  
  https://amzn.to/4weRRKt

- **HGLRC ExpressLRS 915 MHz Receiver**  
  https://amzn.to/4w56T5E

- **BMP280‑3.3 Atmospheric Pressure Sensor**  
  https://amzn.to/44y8Onq

### **Power & Regulation**
- **3A Mini DC‑DC Buck Converter (5.5–30 V → 5 V)**  
  https://amzn.to/4wcNi3h

### **Passive Components**
- **30 kΩ Resistor (¼ W)**  
  https://amzn.to/3StSnWB

- **7.5 kΩ Resistor (¼ W)**  
  https://amzn.to/440p8Nx

- **0.1 µF (100 nF) Ceramic Capacitors (104)**  
  https://amzn.to/4xO8TAQ

- **1000 µF 25 V Electrolytic Capacitor (optional)**  
  https://amzn.to/4vtyai8

### **Headers & Connectors**
- **Pin Header, 2.54mm 40Pin Male and Female Header Pins**  
  https://amzn.to/4oQfh6B

### **Other Recommended Items**
- **RADIOMASTER TX15 Max**  
  https://amzn.to/4vCAtQa

- **Walksnail Avatar HD FPV Goggles X**  
  https://amzn.to/4f2cXWN

- **Walksnail Avatar GT2 Kit – Air Unit**  
  https://amzn.to/4geaycN  


[![QLiteArmer OSD and HD Armer Detailed Build - RP2040 Zero FPV System](https://img.youtube.com/vi/8tNotUI8HCQ/0.jpg)](https://www.youtube.com/watch?v=8tNotUI8HCQ)

---

## 🚀 How It Works (High‑Level)

1. **Boot**
   - System initializes dual‑core architecture  
   - Blue LED indicates boot state  

2. **Telemetry Acquisition**
   - Core 1 handles GPS, barometer, battery, and OSD  
   - Core 0 handles CRSF/ELRS and PWM output  

3. **OSD Rendering**
   - MSP DisplayPort frames generated in real time  
   - Betaflight‑compatible glyphs  
   - Home arrow computed from GPS bearing  

4. **Arming**
   - PWM Channel 5 controls arming  
   - Red LED is holding and ready to arm  
   - Green LED is armed with high power and recording  
   - Amber LED no VTX detected

5. **Servo Expansion**
   - CRSF channels mapped to PWM outputs  
   - Failsafe values applied on link loss  

---

## 🧠 System Architecture (Technical)

### **Core 0 (Time‑Critical)**
- CRSF/ELRS UART  
- PWM output generation  
- Bounded optional CRSF telemetry transmission  
- Independent control-stall alarm and hardware watchdog  
- Channel mapping  
- Failsafe handling  

### **Core 1 (Telemetry + OSD)**
- Sole owner of the MSP/VTX UART, parser, and heartbeat  
- MSP DisplayPort  
- GPS parsing  
- Barometer updates  
- Battery ADC  
- OSD composition  
- State machine  
- LED driver  

### **SerialPIO Notes**
- SerialPIO is used for GPS  
- Requires careful initialization order  
- LED initialization must occur before SerialPIO  
- GPS uses a 1024-byte receive buffer for high-baud message bursts

### **GPS Connection and Automatic Configuration**

Connect GPS **TX to GP15 (RX)** and GPS **RX to GP14 (TX)**, with common ground and the supply required by the module. Both serial wires are needed for automatic configuration.

GPS discovery runs in the background and does not require a satellite fix. The driver checks NMEA and UBX checksums, polls u-blox receiver identification, and probes configuration capabilities rather than relying on the module's product name. It supports modern `CFG-VALSET` and legacy `CFG-PRT`/`CFG-MSG`/`CFG-RATE` commands. This is intended to cover u-blox-based M10/M100, BN-180, BN-220, and similar modules; the actual receiver firmware determines support. Other manufacturers' NMEA receivers can be received, but their proprietary configuration commands are not implemented.

For supported receivers, the driver requests 115200 baud, confirms communication, enables GGA/RMC, and disables common unused NMEA messages after the required messages are acknowledged. The current source defaults to a 10 Hz target, selected in `QLiteArmer/config.h`:

```C
#define GPS_TARGET_RATE_HZ 10  // Choose 5 or 10
```

The driver measures unique position epochs over four seconds after a one-second settling period. A rejected or unacknowledged 10 Hz request, or a measured rate below 9 Hz, triggers a 5 Hz request and another measurement. Receivers with no position timestamps yet are allowed to finish acquisition before the rate is judged. Setting `GPS_TARGET_RATE_HZ` to `5` skips the 10 Hz request. At a retained baud below 38400, output is capped at 5 Hz, or 1 Hz below 9600. The final measured rate is reported even if the receiver cannot reach 5 Hz. No satellite constellations or dynamic flight models are changed.

The v1.06 Imperial and Metric UF2 files linked above include the restored 10 Hz target and automatic 5 Hz fallback. Increasing navigation update rate does not itself increase the number of satellites used in the position solution.

All configuration is temporary: modern commands select **RAM only**, and no legacy save command is sent. A receiver reset can restore its saved settings, at which point the driver reconnects and configures it again. A failed baud switch triggers rediscovery and a fallback that avoids repeating the same baud switch; at retained low baud rates the requested output rate is limited to fit the serial link. If required message configuration is not acknowledged, the existing navigation rate is retained.

### **RP2040 vs RP2350**
- Both fully supported  
- LED color order differs between boards (red and green are swapped)  
- Auto‑detected via compile‑time selection  

---

## 🔧 Configuration Reference

### **PWM Channel Mapping**
Each channel has:
- `minUs`
- `maxUs`
- `failsafeUs`

Example (from config.h):
```C
static const ChannelMap CH_MAP[8] = {
    {988, 2012, 1500},   // CH1
    {988, 2012, 1500},   // CH2
    {988, 2012, 1000},   // CH3 (Throttle failsafe = 1000)
    {988, 2012, 1500},   // CH4 
    {988, 2012, 1500},   // CH5
    {988, 2012, 1500},   // CH6
    {988, 2012, 1500},   // CH7
    {988, 2012, 1500}    // CH8
};
```

### **Arming Settings**
- `PWM_ARM_CHANNEL = 4` (Channel 5 -- ZERO based mapping)  
- `PWM_ARM_THRESHOLD = 1700`  
- `PWM_NO_SIGNAL_US = 900`  

### **Battery Divider**
Default:
- R1 = 30k  
- R2 = 7.5k  

### **Telemetry Rates**
- CRSF battery, altitude, and vario telemetry: scheduled at 10 Hz
- Barometer sampling: scheduled at 20 Hz
- Battery ADC sampling: scheduled at 50 Hz

These are firmware scheduling rates; sensor reads, radio delivery, and OSD refresh can occur at different rates.

### **Units**
- Metric or Imperial  

### **Timing**
- VTX detection timeout: 5 minutes  
- Heartbeat: 200 ms  

### **LED**
- LED pin: GP16  
- LED count: 1  
- RP2040/RP2350 color order handled internally  

### **Home Arrow Glyph Table**
Rows 96–111  
16 directions  
22.5° increments  
CCW orientation  

---

## 🧪 Tested Hardware

- RP2040‑Zero  
- RP2350-Zero  
- DJI O3 / O4 Air Unit  
- Walksnail Avatar HD  
- ELRS receivers  
- BMP280 barometer  
- Standard GPS modules  

---

## 📄 License

MIT License — free to modify, extend, and integrate. See [LICENSE](LICENSE) for the full terms.

