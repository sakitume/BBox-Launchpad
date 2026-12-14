<h1 align="center">
  <img src="pics/BBox-Launchpad-social.png" alt="BBox Launchpad" width="640">
</h1>

> BBox Launchpad is designed to help you launch your next hotend toolchanger build with minimal hassle and provide useful tools for using it once it is off the ground.

BBox Launchpad is a software package I created to make setting up and using the BBox Rocket (hotend toolchanger) as easy as possible. It is a complete package consisting of a Klipper extension and custom web interface (that can integrate with Mainsail/Fluidd). It does all of the heavy lifting for you. 

## Where did this come from?
The beginnings of the BBox Launchpad came about as I was experimenting and prototyping hotend toolchangers starting in late January 2026. It is currently December 2026 as I write this and over this time period I have performed *many* hotend toolchanger experiments and built numerous toolchanger prototypes. Often times I'll even rebuild them with new or updated parts. This means I have to configure them, calibrate them, and also setup all of the Klipper configuration files and macros, etc.

I very quickly realized that developing my own custom Klipper extension would make things easier for me, and open up many more possibilities as well as make things more robust. So that's how the original BBox KTC (Klipper tool changer) extension came to be. With this extension I developed numerous commands and utilities that could be invoked via the console to help with calibrating, configuring, testing and controlling the toolchanger. But that was just a stepping stone as the next step was to provide a user interface to avoid having to use the console and just make everything that much easier. This started as a separate web page but very quickly I was also able to integrate it within Mainsail/Fluidd.

This suite of tools is based on nearly 11 months of real world hands-on development: experimentation, prototyping and iteration. I now call this package the "BBox Launchpad" and I am happy to share this with the community as an open Beta.

## But wait...there's more
Yes, there *is* more. While experimenting and developing the BBox Rocket hotend toolchanger, a few other hotend toolchanger designs became available (YUDX, CxChanger, EMNA) and there are also several currently in development and close to being released (DragonsDen, A4T-C, Chimera). And don't forget that there were those before I even started such as MedusaHC from Sergei Irbis, and Quindec from Srin. *Special thanks go out to Srin for letting me join the Quindec beta team where I acquired a wealth of experience with hotend toolchangers.*

In September 2026 I was lucky enough to acquire one of the first available YUDX toolchanger kits and found I was able to adapt my BBox Launchpad to work with YUDX. Similarly I have been actively participating on some of the other toolchanger project Discord servers and have been working to expand support for some of them.

> I'm happy to announce that in addition to the BBox Rocket the BBox Launchpad will now be able to support YUDX and CxChanger. I would be happy to add support for other hotend toolchanger designs if requested and hardware and/or beta testers are available.

## BBox Launchpad is currently in open beta

Please be mindful that it is still considered to be in a beta state. In some ways it may even be more of an alpha for some toolchanger types. So keep in mind that it is subject to change and may have bugs/issues that need attention. 

Being in open beta means I am asking for your patience as well as help. Patience because there may be bugs as well as areas of the user interface that are still rough around the edges. I focus on functionality first, and then afterward perform a polish pass. So helpful suggestions are welcome.

Your help can come in the form of suggestions and bug reports but it can also be in helping me verify or provide support for various printer setups. There are so many ways a printer can be setup (both hardware as well as software) so the number of cases to test and provide support for can be fairly large and require a bit of time and energy.

> Please join my Discord server to discuss and share: [Sakitume's Workshop](https://discord.gg/PfbZZuteMy)

## What you need

* A printer that already runs Klipper (2024 or later; the Z switch calibration needs v0.13 or newer) with Mainsail or Fluidd.
* CoreXY or Cartesian motion with X and Y endstops. Y must home **away** from the tool docks: with docks at the back, the Y endstop is at the front. (Docks at the front have only been tested in software so far.)
* A working `[extruder]` section. The extra tools are added alongside it.
* No `[gcode_macro T0]`, `[gcode_macro T1]` and so on of your own, and no other toolchanger or macro pack that renames `M104`, `M109`, `M106`, `M107` or `TURN_OFF_HEATERS`.

## Installation

Run this on your Klipper host over SSH:

```
wget -O - https://raw.githubusercontent.com/sakitume/BBox-Launchpad/main/install.sh | bash
```

This will go through a series of steps to install BBox Launchpad onto your Klipper host. You will be asked for permission for several of these steps. You can hit your "Enter" key to accept the default or enter "Y" or "N" to accept or decline. After it completes Klipper will be restarted. At this point you should see several warnings and/or errors in the Mainsail/Fluidd console. These will tell you that there are a few settings that still need to be set up before you can use your toolchanger.

> For details on what the installer will do check out the [Installation Details](Installation-Details.md).

## Updating

Run the installer again over SSH and choose **Update**:

```
cd ~/BBox-Launchpad && ./install.sh
```

The Update button in Mainsail or Fluidd also works: it updates the software and the control panel (reload the page afterward). When a release says it adds new files, run the installer as above as well.

## BBox Launchpad Control Panel

There are different ways to view the control panel depending on whether you use Mainsail or Fluidd

### Method 1 using the /bbox URL (works with both Mainsail and Fluidd)
To access the control panel point your web browser to the same URL you are using for Mainsail or Fluidd. For example I have a printer named `bbox235.local` and I use `http://bbox235.local` to view Mainsail. I would then edit that URL by appending `/bbox` to it so it becomes `http://bbox235.local/bbox` and then hit the enter key. This will take you to the BBox Launchpad control panel. Try this now using your printer's address.

### Method 2, view it within Mainsail/Fluidd

The control panel can be viewed directly within Mainsail and Fluidd.

For Mainsail check the sidebar menu for a "BBOX LAUNCHPAD" entry to show the panel as a full page inside Mainsail. 
![sidebar](./pics/mainsail-sidebar.png)


Fluidd has no way to add a sidebar entry, so for Fluidd expand the "Camera" (or "Cameras") panel on the dashboard and within it you will find the Launchpad control panel.

Similarly you can view it within Mainsail by expanding the "Webcam" panel.

![Mainsail Webcam](./pics/mainsail-webcam.png)

## Setup your toolchanger
Most of the setup is done in the Launchpad control panel, on its **Setup** pages. The **Checklist** page lists what is still missing or needs attention and provides you a button that takes you to the page that fixes it. The control panel saves your changes into configuration files under `bt_config/` (mostly `bt_customize.cfg`) and optionally restarts Klipper if needed. You will likely never need to hand edit these configuration files and can instead use the control panel for all of your configuration and calibration needs.

Below is a short list of the things to do when setting up your toolchanger.

* Review the checklist and address all the errors and problems it shows you
* Configure the type of toolchanger you will be using
  * This will configure the correct docking/undocking procedure to use
  * Make sure you specify what side your tool docks are located at (front of the printer at min Y or back of the printer at max Y).
* Configure your hotend tools
  * Set their heater and sensor pins then be sure to test each of them
    * Testing will briefly activate a heater and make sure its temperature is rising. If the test fails then you can check to see if you may have entered an incorrect pin or if the wiring might be incorrect.
  * Configure what type of hotend cooling fan setup you are using
    * Fans are mounted on the hotend tools?
    * Or is there a toolhead hotend fan for when a tool is mounted, and each docking bay has a fan for when its tool is docked.
* Calibrate the position of each docking bay
  * After you've set the position, perform a slow undock test
  * After all of your docking bays are calibrated, try performing a cycle test to ensure toolchanges are working well
* Setup your sensors
  * If at all possible try and use a tool detection switch/sensor and configure it
    * Launchpad makes this easy to configure and also test!

As you can probably tell there is a lot of stuff to check and configure when setting up a hotend toolchanger. But hopefully the BBox Launchpad will simplify this for you and get your project up and running in no time.

## Explore all of the other useful features of the Launchpad
BBox Launchpad doesn't just help you launch your toolchanger build. It helps you easily operate and maintain it after it's off the ground.
* Check out the various tool offset calibration methods it provides.
* Try out the filament remapping feature so that you don't have to re-paint or re-map with the slicer
* Turn on the Prime tools module (**Setup > Modules**) so that only the tools used by a print will emit a purge strip at the start of the print
* Configure your toolchanger's Z switch (**Setup > Z Switch**) so you can use it to safely compute Z offset or perform Z tilt or QGL
  * It will error out if a tool is inserted when you do this and prevent a bed->tool crash
  * The [Z Setup Guide](z-setup-guide.md) explains what it does and how to set it up
* Compare your print start and end macros with the [example PRINT_START / PRINT_END](print-macros-example.md), which also explains the slicer's start G-code

## Credits
The BBox Launchpad was developed by Sakitume (Sock-it-to-me).

The nozzle-probe XYZ tool-offset calibration code in this project is adapted
from prior open-source work:

- [Klipper](https://github.com/Klipper3d/klipper) itself (Kevin O'Connor and
  contributors) — GPL-3.0.
- [ben5459/Klipper_ToolChanger](https://github.com/ben5459/Klipper_ToolChanger)'s
  `probe_multi_axis.py`, itself adapted from code by Kevin O'Connor and
  Martin Hierholzer.
- [viesturz/klipper-toolchanger](https://github.com/viesturz/klipper-toolchanger)'s
  `tools_calibrate.py` (GPL-3.0) — `bbox_nozzle_probe.py` is directly
  adapted from it: we dropped `TOOL_CALIBRATE_SAVE_TOOL_OFFSET` in favor of
  our own `BT_SAVE_TOOL_OFFSET` persistence, and fixed a
  stale-position bug in `locate_sensor()`.

## License

This repo carries two licenses, scoped by directory:

- **`bbox_toolchanger/`** (the Klipper extras/macros) — GPL-3.0, inherited
  from the Klipper-derived nozzle-probe code credited above. See
  [LICENSE](LICENSE).
- **`bbox-ui-dist/`** (the built web UI) — MIT. It's a separate,
  independently-functioning program that only talks to the toolchanger over
  Moonraker's network API, not GPL-covered code. See
  [bbox-ui-dist/LICENSE](bbox-ui-dist/LICENSE).
