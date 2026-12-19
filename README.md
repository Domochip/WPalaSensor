![GitHub Release](https://img.shields.io/github/v/release/Domochip/WPalaSensor)
![Home Assistant](https://img.shields.io/badge/home_assistant-2024.11+-blue.svg?logo=homeassistant)

# WPalaSensor

**WPalaSensor** is a Wi-Fi adapter (based on a D1 Mini) that replaces the room temperature sensor of stoves using a **Fumis controller** (Palazzetti, Jotul, Godin, ...) by an electronic simulator.

It pushes your home automation temperature to the stove, so you keep the native modulation of the stove: power is reduced automatically when the desired temperature is reached, using the temperature of the room you choose.

![WPalaSensor presentation](img/presentation.png)

- 🌡️ Room temperature from your home automation: Home Assistant, Jeedom, Fibaro (HTTP) or any MQTT topic
- 🛟 Built-in DS18B20 sensor used as fallback when the home automation temperature is not received
- 🎯 Stove feedback (WPalaControl/ConnectionBox or MQTT) to correct the temperature so the stove reads exactly the one you want
- 🔧 Automatic calibration (with a WPalaControl/ConnectionBox) or manual calibration to match the thermistor of your stove
- 🖥️ Web interface: live signal path (inputs, correction, temperature sent to the stove)
- 📡 MQTT with Home Assistant auto-discovery
- ⬆️ Online firmware update from GitHub (also as a Home Assistant Update entity)
- 💾 Configuration backup and restore
- 🔒 Optional password protection of the web interface

## Contents

- [WPalaSensor](#wpalasensor)
  - [Contents](#contents)
  - [Quick start](#quick-start)
  - [How it works](#how-it-works)
  - [Stove compatibility](#stove-compatibility)
  - [Home Automation compatibility](#home-automation-compatibility)
  - [Get your adapter](#get-your-adapter)
  - [Connect it to the stove](#connect-it-to-the-stove)
  - [First boot](#first-boot)
  - [Web interface](#web-interface)
    - [Overview](#overview)
    - [Settings](#settings)
      - [WiFi](#wifi)
      - [System](#system)
      - [Output to the stove](#output-to-the-stove)
      - [Calibration](#calibration)
      - [Home Automation sensor](#home-automation-sensor)
      - [Stove feedback](#stove-feedback)
      - [MQTT](#mqtt)
      - [Backup \& Restore](#backup--restore)
      - [Maintenance](#maintenance)
    - [Firmware](#firmware)
  - [MQTT topics](#mqtt-topics)
  - [Home Assistant](#home-assistant)
  - [Troubleshooting](#troubleshooting)
  - [Recovery Mode](#recovery-mode)

## Quick start

1. Check that your stove has a [Fumis controller](#stove-compatibility)
2. Connect the module in place of the stove room temperature sensor, **respecting the [polarity](#connect-it-to-the-stove)**
3. Connect to the `WPalaSensor` Wi-Fi network (password: `password`)
4. In **Settings**, enter your Wi-Fi credentials and click **Save & apply**
5. Open <http://wpalasensor.local>, run the [Calibration](#calibration), then configure the [Home Automation sensor](#home-automation-sensor)

## How it works

The stove measures the room temperature with a thermistor (a resistance that changes with temperature). WPalaSensor simulates this resistance with a DAC, so the stove reads the temperature chosen by WPalaSensor.

Every "Refresh period":

1. **Input**: the temperature received from your home automation is used. If none was received during the "No response timeout", the built-in DS18B20 sensor is used instead (fallback)
2. **Correction** (optional, with [Stove feedback](#stove-feedback)): the temperature really read by the stove (`T1`) is compared with the temperature sent, and a correction is adjusted by (temperature sent − temperature read by the stove) / 2.5, limited to ±5 °C
3. **Output**: input + correction is converted into a resistance (using the [Steinhart-Hart coefficients](#output-to-the-stove)) and applied to the stove

## Stove compatibility

WPalaSensor works with stoves using the **Fumis controller**, used by many manufacturers:

Palazzetti / Jotul / TurboFonte / Godin / Fonte Flamme / Invicta / Casatelli / Alpis / Faizen / HETA / ...

To check if your stove is compatible, look for one of these control panels or motherboards:

<img src="img/fumis2.png" alt="Fumis control panel" height="165"> <img src="img/fumis-premium.png" alt="Fumis Premium touchscreen control panel" height="165"> <img src="img/fumis-premium-xl.png" alt="Fumis Premium XL touchscreen control panel" height="165"> <img src="img/fumis.png" alt="Fumis motherboard" height="165">

## Home Automation compatibility

| Source of the room temperature | Protocol | What to configure |
| --- | --- | --- |
| <img src="https://www.home-assistant.io/images/home-assistant-logo-vertical.svg" alt="Logo Home Assistant" height="64"> Home Assistant | HTTP (REST API) | Long-lived access token + temperature entity id |
| <img src="https://raw.githubusercontent.com/jeedom/core/master/core/img/logo-jeedom-petit-nom-couleur-256x256.png" alt="Logo Jeedom" height="64"> Jeedom | HTTP (Virtual) | API key + command id |
| Fibaro | HTTP | Username/password + device id |
| Any (Home Assistant, Node-RED, Zigbee2MQTT, ...) | MQTT | Topic (raw value or JSON key) |

The [Stove feedback](#stove-feedback) works with a [WPalaControl](https://github.com/Domochip/WPalaControl) or a Palazzetti ConnectionBox, over HTTP or MQTT.

## Get your adapter

- 🔧 **Build it yourself**: schematic, PCB, box and firmware are described in [BUILD](BUILD.md)
- 🛍️ We produced a small batch of this adapter for test/debugging and our personal use. If you are interested, please PM.

## Connect it to the stove

WPalaSensor replaces the room temperature sensor of the stove: unplug the original sensor from the Fumis motherboard and plug WPalaSensor in its place.

> [!WARNING]
> You need to be **very careful about the polarity**. Here is the polarity of the two possible temperature sensor connectors on the Fumis motherboard:

![WPalaSensor polarity](img/polarityOfTempSensors.png)

> [!NOTE]
> At power on, before the firmware starts, the DAC already simulates **20 °C** (value stored in its EEPROM), so the stove always reads a sensible temperature.

## First boot

On first boot, the module creates its own Wi-Fi network (AP mode):

| Firmware | SSID | Password |
| --- | --- | --- |
| 4.1.1 and higher | `WPalaSensor` | `password` |
| 4.1.0 and lower | `WirelessPalaXXXX` | `PasswordPala` |

You should be redirected to the module page automatically. If not, go to <http://192.168.4.1>.

Once the module is connected to your Wi-Fi network, it is reachable at 👉 <http://wpalasensor.local> 👈

> [!NOTE]
> The access point is only started when the module is not connected to your Wi-Fi network (first boot, wrong settings, network down).

## Web interface

The web interface has three pages (**Overview**, **Settings** and **Firmware**) and works on phones. It follows the light or dark theme of your device; the button at the top right switches it.

### Overview

![Overview page](img/overview.png)

The **Sensor** section shows the **signal path**, updated live at each refresh:

1. **Live**: values update by themselves. When a newer page takes the live updates, this one shows **Paused**: click **Resume** to get them back
2. **Home Automation**: last temperature received, protocol, connection state (HTTP response code or MQTT state) and age of the value. Marked **used**, or **timed out** when the "No response timeout" has elapsed
3. **Built-in sensor**: temperature of the DS18B20 on the module. Marked **fallback** (not used), **fallback used** (Home Automation timed out) or **used** (no Home Automation configured)
4. **Correction**: current correction from the [Stove feedback](#stove-feedback) (`+0.00` without feedback)
5. **Sent to the stove**: temperature applied to the stove, with the emulated thermistor resistance and the DAC value. During a calibration it shows the calibration value and the time left (for the automatic one, which temperature of 7); if an automatic calibration stopped, the reason is shown until the next restart
6. **Stove reads**: temperature read by the stove (`T1`), when the stove feedback is configured
7. **MQTT**: broker connection state, what uses it (Home Automation sensor, Stove feedback) and the connection count (shown when MQTT is used)

Below, the **Device** cards show the module **System** (firmware, serial number, uptime, local time, free heap, logged crashes with Download and Clear buttons) and **Network** (connection, signal, IP address, MAC, access point).

### Settings

Settings are grouped into **Device**, **Application** and **Maintenance** (list on the left on wide screens). Changed settings are kept until you click **Save & apply** in the bar at the bottom of the page (or **Discard**).

![Settings page: Device](img/settings-device.png)

#### WiFi

- **Network**: nearby networks (strongest signal first). Click one to fill in the SSID
- **SSID & Password**: credentials of your Wi-Fi network
- **Hostname**: name of the module on the network
- **Static IP**: use a fixed IP configuration instead of DHCP
  - **IP address, Netmask, Gateway, DNS 1 & 2**: fixed IP configuration (IP address is required)

Leave the SSID empty to keep the module in AP mode (reachable at <http://192.168.4.1>).

#### System

- **Timezone**: your timezone, used for the module local time (default: Europe/Paris)
- **NTP server**: time server used by the module (IP or DNS name). Leave empty to use `pool.ntp.org` (default)
- **Web password**: protects the web interface with a password (user: `admin`). Leave empty to disable authentication (default). The password is never requested from devices connected to the module's own Wi-Fi network (AP mode). After setting a new password, the page reloads and asks for it

![Settings page: Application](img/settings-application.png)

#### Output to the stove

- **Refresh period**: how often the temperature sent to the stove is updated (15 to 300 seconds, default 30)
- **Calibration**: see [below](#calibration). The **Coefficients** button shows the Steinhart-Hart coefficients A, B and C used to convert a temperature into the resistance of the stove thermistor. Default values match the standard Fumis sensor; the calibration sets them for your stove. Type them in only to put known values back (e.g. after replacing the module)

#### Calibration

Each stove reads the simulated thermistor slightly differently. Calibrate once, so that your stove reads exactly the temperature sent. The status at the top of the calibration shows:

- **Calibrated**: coefficients from a calibration, with its method, date and number of temperatures
- **Not calibrated**: default coefficients, or coefficients **set with an earlier firmware** (they are still used, but where they come from is unknown: calibrate again to be sure)
- **Typed in**: coefficients typed in the **Coefficients** fields

![Calibration](img/calibration.png)

**Automatic** (recommended, about 11 minutes): WPalaSensor sends 7 temperatures from 10° to 30° one after the other and reads what the stove measures (`T1`) from your [WPalaControl](https://github.com/Domochip/WPalaControl) or ConnectionBox.

1. Turn the stove off, and make sure no chrono program or timer will turn it on during the next 20 minutes
2. Click **Auto calibrate** and confirm. The WPalaControl/ConnectionBox IP of the [Stove feedback](#stove-feedback) is used; without it, type the IP (used for this calibration only, not saved)
3. About 11 minutes later, the coefficients are saved and the correction is reset to 0. The table shows, for each temperature, what the stove measured and the error before and after

You can leave the page during the calibration: the **Overview** and the Home Assistant **Calibration** sensor show its progress. It stops without changing anything if the WPalaControl/ConnectionBox stops answering, the stove is turned on, the stove temperature doesn't follow the temperature sent (or is more than 5° off), doesn't settle within 3 minutes, the settings are saved, or you click **Abort**.

**Manual** (5 to 11 minutes, at the stove): you type the temperature the stove displays.

1. Click **Set** next to a temperature: it's sent to the stove
2. Wait until the stove display stops changing (a countdown shows the usual time)
3. Type the temperature the stove displays, then **OK**
4. Do at least 10°, 20° and 30° (up to 7 temperatures), then **Calculate and save**

> [!TIP]
> During a manual calibration the stove receives the calibration values instead of the room temperature. The room temperature comes back when you close the Manual panel, leave the page, save the settings, or 10 minutes after the last **Set**.

#### Home Automation sensor

- **Protocol**: source of the room temperature sent to the stove: **Disabled** (built-in sensor only), **HTTP** or **MQTT**
- **No response timeout**: in seconds (default 300). Without a temperature from Home Automation for this time, the built-in sensor is used

With **HTTP**, the module requests the temperature at each refresh:

- **Type**: **Jeedom Virtual**, **Fibaro** or **Home Assistant**
- **Hostname**: IP or DNS name of your home automation server, followed by `:port` if it doesn't use the default one (e.g. `192.168.1.10:8124`). For Home Assistant without SSL/TLS, `:8123` is added if no port is given
- **SSL/TLS**: use HTTPS (the certificate is not verified)
- Jeedom: **API key** and **Temperature id** (command id)
- Fibaro: **Username**, **Password** and **Temperature id** (device id)
- Home Assistant: **Long-lived access token** (created in your Home Assistant user profile, Security tab) and **Temperature entity id** (e.g. `sensor.living_room_temperature`)

With **MQTT**, the module subscribes to a topic and uses each value received (the broker is set in the [MQTT](#mqtt) card):

- **Temperature topic**: topic publishing the room temperature (e.g. `zigbee2mqtt/living_room_sensor`)
- **JSON payload**: enable if the temperature is a value inside a JSON message
  - **Temperature key**: key of the temperature in the JSON (e.g. `temperature` for `{"temperature":20.5,"humidity":48}`)

#### Stove feedback

Optional: the temperature really read by the stove (`T1`) is used to correct the temperature sent (see [How it works](#how-it-works)).

- **Protocol**: **Disabled**, **WPalaControl/ConnectionBox** (HTTP) or **MQTT**
- **No response timeout**: in seconds (default 300). Without a stove temperature for this time, the correction is reset until a new value is received
- **WPalaControl/ConnectionBox IP**: IP address of your [WPalaControl](https://github.com/Domochip/WPalaControl) or ConnectionBox (requested at each refresh with `GET TMPS`)
- **Stove T1 topic**: MQTT topic publishing the stove `T1` temperature, raw value or JSON containing `T1` (e.g. `WPalaControl/T1` with WPalaControl in Generic MQTT type)

#### MQTT

Used when the Home Automation sensor or the Stove feedback uses MQTT.

- **Broker, Port, Username, Password**: MQTT broker details (username and password are optional)
- **Base topic**: prefix of all WPalaSensor topics (placeholders: `$sn$`, `$mac$`, `$model$`, default `$model$`)
- **Home Assistant discovery**: enable/disable Home Assistant auto-discovery (see [Home Assistant](#home-assistant))

![Settings page: Maintenance](img/settings-maintenance.png)

#### Backup & Restore

- **Backup**: downloads the configuration in a JSON file named after the module serial number, firmware version and date (e.g. `WPalaSensor_1a2b3c4d_5.2.0_20261201-1015.json`). WiFi settings are not included
- **Restore**: select a backup file, check the summary of the settings that will be replaced, then confirm. The module restarts with the restored configuration; its WiFi settings are kept as they are

> [!WARNING]
> The backup contains the **Web password** and the other secrets (MQTT password, Home Assistant token, Jeedom API key, Fibaro password): keep the file in a safe place. Restoring it also replaces the current Web password, or removes it if the backup has none.

#### Maintenance

- **Restart**: restart the module
- **Recovery Mode**: reminder of how to start the module in [Recovery Mode](#recovery-mode)
- **Reset configuration**: erase all settings (System, WiFi, Application) and restart the module with its default configuration (after a confirmation). The module then starts its own Wi-Fi network (AP mode, see [First boot](#first-boot)) and is reachable at <http://192.168.4.1>

### Firmware

![Firmware page](img/firmware.png)

- **Installed / Available**: version installed on the module and latest release published on [GitHub](https://github.com/Domochip/WPalaSensor/releases), with its title, date, summary and link
  - **Check again**: check GitHub again for the latest release
  - **Update**: download and install the latest release (shown as **Up to date** when there is no newer version)
- **Manual update**: drop a firmware file downloaded from the [releases page](https://github.com/Domochip/WPalaSensor/releases), or click to browse, then confirm
  - Expected file name: `WPalaSensor.x.y.z.bin`
  - Older `WirelessPalaSensor.*.bin` files are also accepted

> [!CAUTION]
> Do not power off the module during the update. It reboots automatically when the update is done.

- ℹ️ Online update requires Internet access from the module (not available in AP mode). If you configured a static IP, make sure Gateway and DNS are set (not needed with DHCP).
- 🏠 With MQTT and Home Assistant discovery enabled, a firmware **Update** entity is also available in Home Assistant (checked once a day).

## MQTT topics

MQTT is used when the [Home Automation sensor](#home-automation-sensor) or the [Stove feedback](#stove-feedback) uses MQTT. The module then publishes:

| Topic | Content |
| --- | --- |
| `{baseTopic}/connected` | `0`: not connected / `1`: connected |
| `{baseTopic}/Core` | Module status in JSON (manufacturer, model, sn, version, uptime in seconds, localtime, freeheap), refreshed every "Refresh period" |
| `{baseTopic}/WiFi` | Wi-Fi status in JSON (apmode, stationmode, stationip, bssid, rssi, ...), refreshed every "Refresh period" |
| `{baseTopic}/App` | WPalaSensor status in JSON, refreshed every "Refresh period" (see below) |
| `{baseTopic}/update` | Latest available firmware update information |
| `{baseTopic}/update/install` | Command topic to trigger a firmware update (used by Home Assistant) |

Main values of `{baseTopic}/App`:

| Key | Meaning | Unit |
| --- | ------- | ---- |
| `pushedtemp` | Temperature sent to the stove (input + correction) | °C |
| `pushedtempage` | Age of the temperature sent | s |
| `onewiretemp` | Built-in DS18B20 temperature | °C |
| `onewiretempused` | `Yes` when the built-in sensor is used (fallback), `No` when the Home Automation temperature is used | |
| `halasttemp`, `halasttempage` | Last Home Automation temperature and its age | °C, s |
| `hahttplastrespcode` / `hamqttstatus` | Home Automation HTTP response code / MQTT state | |
| `cboxlasttemp`, `cboxlasttempage` | Last stove temperature (`T1`) received from the stove feedback and its age | °C, s |
| `cboxhttplastrespcode` / `cboxmqttstatus` | Stove feedback HTTP response code / MQTT state | |
| `stovedelta` | Current correction | °C |
| `shsrc` | Origin of the coefficients: `0` default, `1` automatic calibration, `2` manual calibration, `3` typed in, `4` set with an earlier firmware | |
| `autocal`, `autocalpoint`, `autocalfail` | Automatic calibration: `1` running (`autocalpoint`: temperature 1 to 7), `2` done, `3` stopped (`autocalfail`: reason). Sent during and after an automatic calibration, until the next restart | |
| `dac` | DAC value | 1-4095 |

## Home Assistant

With MQTT and **Home Assistant discovery** enabled (Home Assistant 2024.11 or newer), a **WPalaSensor** device is created automatically (device discovery) with:

- module entities: connectivity, Wi-Fi signal, BSSID, Wi-Fi and MQTT connection counts and last disconnection reasons, firmware **Update**
- **Temperature Fallback**: problem sensor, on when the built-in sensor is used because no Home Automation temperature was received during the "No response timeout"
- **Calibration**: diagnostic sensor: **Not calibrated**, **Calibrated (automatic)**, **Calibrated (manual)**, **Typed in**, or during an automatic calibration **Running · N of 7**, then **Failed: reason** if it stopped

Discovery data and states are published again when Home Assistant restarts.

To send the room temperature from Home Assistant without MQTT, use the [HTTP](#home-automation-sensor) protocol with a long-lived access token.

## Troubleshooting

| Problem | What to check |
| --- | --- |
| The stove displays a wrong temperature (e.g. a few degrees off) | Run the [Calibration](#calibration). For a perfect match, configure the [Stove feedback](#stove-feedback) |
| Automatic calibration: "the stove temperature doesn't follow" | WPalaSensor is not connected to the stove, or the IP is the one of another stove's WPalaControl/ConnectionBox |
| Automatic calibration: "stopped answering" or "No answer" | Check the WPalaControl/ConnectionBox IP and that it is reachable |
| Automatic calibration: "the stove was turned on" | The stove must stay off during the whole calibration: check its chrono program and timers, then run it again |
| The stove displays an error or an extreme temperature | Check the [polarity](#connect-it-to-the-stove) of the connection |
| **Overview** shows the built-in sensor used (**fallback used**) | The Home Automation temperature was not received during the "No response timeout": check the HTTP response code or MQTT state on the **Overview** (HTTP `401`: wrong token/API key, `404`: wrong entity id, negative value: server unreachable) |
| `wpalasensor.local` does not open | Some devices (e.g. Android, some Windows setups) don't support mDNS: use the module IP address (shown in your router) |
| Wrong Wi-Fi settings, module unreachable | If it can't connect, the module starts its own access point: connect to it and go to <http://192.168.4.1>. You can also press the RST button 3 times to start in [Recovery Mode](#recovery-mode) |
| Web Password forgotten | Press the RST button 3 times to start in [Recovery Mode](#recovery-mode): the password is not requested, so you can change it in **Settings** → **System** |
| Online Update fails | The module needs Internet access. If you configured a static IP, make sure Gateway and DNS are set (not needed with DHCP) |
| MQTT not connected | **Overview** → **MQTT** shows the connection state. When the broker can't be reached, the module tries again after 20 seconds, then waits 20 seconds more after each failed attempt (up to 2 minutes) |

## Recovery Mode

Recovery Mode gives you access to the module when you can't reach it normally, without losing its configuration. Use it when:

- the module can't be reached after a Wi-Fi settings change (wrong SSID, password or static IP)
- you forgot the **Web Password**

**Enter Recovery Mode**:

- press the **RST** button of the D1 Mini **3 times in a row**, each press within 5 seconds of the previous one
- only presses of the RST button are counted: unplugging/replugging the module does not trigger Recovery Mode

**In Recovery Mode**:

- the module does not connect to your Wi-Fi network: it only starts its own (SSID and password in [First boot](#first-boot)). Connect to it and go to <http://192.168.4.1>
- the **Web Password** is not requested
- the stored configuration is loaded but not modified: nothing is erased

**Leave Recovery Mode**:

- save the settings (e.g. **Settings** → **WiFi** or **Settings** → **System**), after a confirmation: the module goes back to normal operation immediately (connection to your Wi-Fi network, **Web Password** if set). Reconnect your device to your Wi-Fi network and open the module address
- or reboot the module: it starts normally with its stored configuration
