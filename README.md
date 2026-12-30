# LAUNCH BOX

A compact, wired, 3D-printed joystick for [Condor 3](https://www.condorsoaring.com/), made to fit in a laptop bag.

![LAUNCH BOX, rendered from the CAD files, with painted controls and the screen on](docs/images/0_cover.jpg)

- Stick with a real grip (roll and pitch) that unscrews for travel
- Rudder rocker, brought back to the middle by a rubber band
- Airbrake lever and trim wheel
- Four buttons: push to talk, look around, gear, release. The stick clicks too
- LCD with airspeed, altitude, vario and yaw string, live from Condor
- Filters that hide the weak points of cheap pots and a short thumbstick: steady when held still, quick when moved, no jumps from a bad contact
- A cover that holds the grip and the USB cable

The box is 180 x 100 x 42 mm. With the travel cover on it is 184 x 104 x 69 mm, with the grip and cable inside.

## Photos

| Flying in Condor | The controls |
|---|---|
| <img src="docs/photos/photo_3_flying.jpg" alt="LAUNCH BOX in front of a laptop running Condor" width="380"> | <img src="docs/photos/photo_1_launch_box.jpg" alt="The box with the screen on, next to the laptop" width="420"><br><br><img src="docs/photos/photo_4_trim_on_screen.jpg" alt="The LCD showing speed, altitude and trim" width="420"> |
| **Packed for travel** | **Grip and USB cable inside the cover** |
| <img src="docs/photos/photo_6_cover.jpg" alt="The closed travel cover" width="380"> | <img src="docs/photos/photo_5_packed.jpg" alt="The open cover with the grip and the cable" width="420"> |

This is my own box, with painted levers and buttons. Its trim wheel is slightly different from the one in these files, see [below](#please-read-first).

## CAD renderings

| Ready to fly | Packed for travel |
|---|---|
| ![The box from the pilot's side](docs/images/1_pilot_view.png) | ![With the travel cover on](docs/images/2_travel_cover.png) |
| **Inside the lid:** screen and Nano in green, pots in blue, levers and wheel in orange | **Inside the cover:** the grip and the USB cable have their own places |
| ![Inside the lid](docs/images/3_inside_the_lid.png) | ![Inside the cover](docs/images/7_cover_inside.png) |
| **Trim wheel and its pot** | **Base with the thumbstick** |
| ![Trim wheel and pot](docs/images/4_trim_close_up.png) | ![Base](docs/images/6_base.png) |

These show the version in these files, with three standard B10K pots.

## Please read first

- **The trim in these files has not been printed yet.** My own box uses a different trim potentiometer. For this version I redesigned the trim round a third standard B10K, so all three pots are the same. The lid, base and trim wheel here are checked in CAD and sliced, but nobody has built them. The other controls work the way they do in my box.
- If you want to be careful, print the base and the small parts first and try your pots, buttons and screen on them before the lid.
- Cheap parts vary. Measure yours against the sizes in the [parts list](docs/BOM.md).
- The look-around button and its automatic rudder are tested on the bench, not in long flights. See the [setup guide](docs/SETUP.md).

## How it works

```
controls -> Arduino Nano -> USB -> launch_box_app.py -> vJoy -> Condor
LCD      <- Arduino Nano <- USB <- launch_box_app.py <- UDP  <- Condor
```

The Nano cannot act as a USB joystick by itself, so a small Python program on the PC passes the controls to vJoy, a free virtual joystick. Windows only.

## Build it

1. Buy the parts: [docs/BOM.md](docs/BOM.md)
2. Print: [docs/PRINTING.md](docs/PRINTING.md). Bambu Studio project: [print/launch_box.3mf](print/launch_box.3mf)
3. Wire and assemble: [docs/BUILD.md](docs/BUILD.md). Wiring sheets to print: [docs/wiring.pdf](docs/wiring.pdf)
4. Set up the PC and Condor: [docs/SETUP.md](docs/SETUP.md)

## What is in here

| Folder | Content |
|---|---|
| `print/` | Bambu Studio project and all STL files |
| `cad/` | STEP file of every part, and the script that draws them in Rhino 8 |
| `firmware/` | Arduino sketch for the Nano |
| `app/` | PC program, input test and self-tests |
| `docs/` | Parts list, print, build and setup guides, wiring sheets |

The stick's thread is only in the STL files. In the STEP file those two surfaces are plain.

## Licence

[Creative Commons BY-NC 4.0](https://creativecommons.org/licenses/by-nc/4.0/): you may build it, share it and change it, as long as you credit AndreyPerbosky and do not use it commercially. The full text is in [LICENSE](LICENSE).

This is a hobby project, not connected with Condor. Build it at your own risk.
