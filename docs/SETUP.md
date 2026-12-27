# Setup: firmware, PC and Condor

Windows only.

## 1. Firmware

1. Open `firmware/launch_box/launch_box.ino` in the [Arduino IDE](https://www.arduino.cc/en/software).
2. Board: Arduino Nano. Processor: ATmega328P. If the upload fails, choose "ATmega328P (Old Bootloader)".
3. Upload. With the LCD wired, the screen shows LAUNCH BOX.

If Windows does not see a clone, it needs the CH340 driver.

## 2. PC program

1. Install [vJoy 2.2.2.0](https://github.com/BrunnerInnovation/vJoy/releases). In "Configure vJoy", device 1 needs the axes X, Y, Z, Rz and Slider, and at least 5 buttons.
2. Install [Python 3](https://www.python.org/downloads/), 64-bit.
3. In the `app` folder:

```
python -m pip install -r requirements.txt
python test_inputs.py 60
python launch_box_app.py --calibrate
python launch_box_app.py
```

`test_inputs.py` shows the raw reading of every control: use it to check the wiring. The calibration asks you to let go of everything for 2 seconds, then to move every control to both ends. It saves `stick_config.json`.

If the app does not find the Nano, or finds two, look up the port in Device Manager and add it, also when you calibrate: `--port COM5`.

Start `launch_box_app.py` before Condor and leave its window open.

**Something moves the wrong way?** Open `stick_config.json` and change `invert` for that control. Left/right and fore/aft swapped? Change `swap_stick`. Controls not quite still in the middle? Raise `dead` a little.

### The filters

The parts are cheap, so the app cleans every reading before Condor sees it. It only corrects the hardware: it does not fly for you.

| Control | What the app does |
|---|---|
| All | Drops single wrong readings. If a wire comes loose, it holds the last good value, eases the control to a safe place (stick and rudder centred, airbrake closed) and shows for example `CHECK AIRBRAKE` on the LCD |
| Stick, rudder | Calms a shaky hand, with 20 to 40 ms of delay. Softer near the centre. Takes the centre again at every start, so let go of them when you start the app |
| Airbrake | Locks shut near the closed end, and is fully open a little before the end stop |
| Trim | Ignores jumps and glides to the new setting. The LCD shows the trim while you change it |

To change them, close the app and edit `stick_config.json`:

- `"expo"`: how soft roll, pitch and rudder are near the centre. 0 is a straight line, 0.35 is the default for the stick.
- `"trim_points"`: only for a trim pot that is uneven or partly worn. Give the readings for full one way, neutral and full the other way, going up: `[[115, -1], [270, 0], [520, 1]]`.
- `"filters": false` turns everything off.

If these lines are not in the file yet, run the calibration once. `python test_filters.py` checks the filters without the hardware.

## 3. Condor

1. Assign the axes and buttons of "vJoy Device":

| Control | vJoy |
|---|---|
| Roll, pitch | X, Y |
| Airbrake | Z |
| Rudder | Rz |
| Trim | Slider |
| PTT, VIEW, GEAR, REL, stick click | Buttons 1 to 5 |

Assign the buttons too: Condor does nothing with GEAR or REL until you do. VIEW works by itself, through the app.

Condor has its own non-linearity setting for each control. It adds to the app's `expo`, so use one or the other.

2. For the LCD, open `Settings\UDP.ini` in the folder where Condor is installed (normally `C:\Condor3`) and set:

```
[General]
Enabled=1

[Connection]
Host=127.0.0.1
Port=55278
```

If another program already listens on that port, let it forward the data and start the app with `--udp-port`.

The LCD shows airspeed and altitude, then vario and yaw string.

## 4. Looking around (optional)

While you hold VIEW, the rocker turns your head up to 120 degrees and the view stays level with the horizon. The app keeps the yaw string straight with the rudder in the meantime.

This part needs [opentrack](https://github.com/opentrack/opentrack/releases): input "UDP over network" on port 4242, output "freetrack 2.0 Enhanced". Start tracking before the flight. It is only tested on the bench: if the view or the rudder goes the wrong way, change the matching sign (`look_yaw_sign`, `look_pitch_sign`, `look_roll_sign`, `bank_sign`, `pitch_sign`, `yaw_sign`) from 1 to -1 in `stick_config.json`.

opentrack can also follow your head with a webcam: input "neuralnet tracker", same output. Then you do not need VIEW.

## Tests without the box

```
python look_and_rudder.py
python test_app.py
```

The second one needs vJoy and `python -m pip install pygame`. It moves the virtual joystick by itself: close Condor first.
