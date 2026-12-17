# watch_winder
3D printed watch winder, using 28BYJ and ESP32C3

## Building

This project uses PlatformIO with the standard `src/main.cpp` layout.

```powershell
platformio run -e esp32-c3-devkitm-1
```

The PlatformIO configuration installs the `AccelStepper` library automatically.

## Configuration

On first boot, or if Wi-Fi cannot connect, the firmware starts a setup access point named `WatchWinder-Setup`.
Connect to that network and open:

```text
http://192.168.4.1/
```

The configuration page lets you set:

- Wi-Fi SSID
- Wi-Fi password
- Rotation direction: clockwise, counter clockwise, or both
- Turns per day (TPD)
- Active RPM, default `6`
- Turns per burst, default `10`
- Rest minutes between bursts, default `5`
- Steps per full rotation, default `4098`
- Centering speed for long-touch position 0 calibration
- Whether the motor is disabled during rest
- Whether manual starts count toward the daily TPD limit
- Automatic daily winding

The page also includes quick action buttons:

- `Run one turn` starts a one-turn test without consuming the daily TPD counter.
- `Return to center` moves to the nearest position 0 and stops.
- `Reset today's turns` clears the completed-turn counter for the current day.
- `Pause for today` stops the winder and prevents automatic daily restarts until the next daily reset.

Three watch profile slots can save and restore the winding settings for different watches. Profiles store direction, TPD, RPM, turns per burst, rest minutes, and steps per full rotation. They do not change Wi-Fi settings.

With `Both` selected, each burst runs half its turns clockwise and half counterclockwise, then rests. A 5-turn burst runs 2.5 turns each way and counts as 5 turns toward the daily target. The same split applies to a shorter final burst and to the one-turn test. If a half-turn falls between motor steps, the winder rounds both directions equally and alternates rounding up and down across completed odd bursts to keep the watch centered.

After saving settings, the ESP32-C3 restarts automatically so Wi-Fi and winding behavior are applied. The serial log prints the config page IP address after connection.

Automatic daily winding uses local Mountain time and requires Wi-Fi so the ESP32-C3 can sync time with NTP. When enabled, the winder runs in slow bursts until the daily TPD target is reached. On the next local day, the daily counter resets and automatic winding can start again.

Touch-started manual runs use the same burst/rest behavior as automatic runs. By default they also use the daily TPD counter, but that can be changed on the configuration page. Touch again to stop a manual run. Once the configured TPD target has been completed for the local day, automatic starts wait until the next daily reset.

## Calibrating steps per rotation

With the winder in standby, open **Settings → Calibrate steps per rotation**. Save any other settings first. The wizard uses the saved calibration and active RPM.

1. Select **Begin calibration**. Align the holder with a fixed mark using the 100, 10, or 1 step buttons. Finish with a clockwise movement to take up gear play.
2. Select **Run 10 clockwise turns**. Watch the holder and count the rotations. The progress bar tracks commanded steps, so use the physical mark to judge the actual tenth turn.
3. Correct any drift using the same buttons. If you overshoot, back up slightly and approach the mark clockwise again. Compare the saved and proposed steps per rotation before selecting **Save**.

The wizard divides the total motor steps, including the signed correction, by ten and rounds to the nearest whole step. For example, adding 30 steps to a test at 4098 gives 4101. Saving updates the active calibration and sets the aligned position as center. Saved profiles keep their own values.

Calibration pauses automatic winding and does not count toward the daily target. Reopen the wizard to resume. Cancel, touch the sensor, or leave it idle for 10 minutes to return to the nearest center using the previous calibration.

## Firmware Updates

After a firmware version with web updates has been installed over USB, future updates can be installed from the configuration site.

Build the firmware:

```powershell
platformio run -e esp32-c3-devkitm-1
```

Open the winder's configuration page, choose `Firmware update`, and upload:

```text
.pio/build/esp32-c3-devkitm-1/firmware.bin
```

The ESP32-C3 restarts after a successful update. Keep USB upload available as a fallback if Wi-Fi or the web server is not working.

### Wiring Schematic
![SCHEMATIC](https://github.com/user-attachments/assets/371eaa53-4a67-41c6-b905-31f8d02fc284)
