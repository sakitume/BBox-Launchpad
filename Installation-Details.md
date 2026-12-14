## Installation

Run this on your Klipper host over SSH:

```
wget -O - https://raw.githubusercontent.com/sakitume/BBox-Launchpad/main/install.sh | bash
```

Before anything else it checks that the Klipper host has the standard command-line
tools the installer uses (`git`, `curl`, `awk`, `sed`, `grep`, `find`, `systemctl` and
the usual coreutils). They come with Raspberry Pi OS and Debian; on a stripped-down
host the installer stops, lists what is missing and prints the `apt install` line.
`python3` (Mainsail sidebar entry) and `sudo` (Nginx block) are optional: without them
those two steps are skipped with a message.

This will:

1. Clone this repository to `~/BBox-Launchpad`.
2. Symlink the BBox Toolchanger Klipper extension Python files into `~/klipper/klippy/extras/`.
3. Symlink the BBox Launchpad configuration (`.cfg`) files into `~/printer_data/config/bbox_toolchanger/`.
4. Create `~/printer_data/config/bt_config/` and seed it with example config
   from this repo's `examples/` folder — **only for files that don't already
   exist there**, so re-running the installer never overwrites your edits.
   The first time `bt_customize.cfg` is created this way, the installer
   reminds you at the end to set up your hardware from the control panel's
   **Setup** pages (it won't repeat that reminder once the file exists).
   One of the seeded files, `bt_prime_tools.cfg`, is **optional** (a pre-print
   purge of each tool, `BT_PRIME_TOOLS`) and is yours to edit: the installer
   copies it once and never updates it afterward. Turn it on from **Setup > Modules > Prime tools**.
   `bt_customize.cfg` itself is a short template (dock positions and speeds); the
   hand-edit examples for everything else are **not** seeded: they are in
   `bbox_toolchanger/bt_customize_examples.cfg`, which is linked and refreshed on
   every install and update; each block in it names the Setup page that writes it for you.
   Never include that file from `printer.cfg`.
5. Install the web based panel: `~/printer_data/config/bbox-ui` is made a link to
   `~/BBox-Launchpad/bbox-ui-dist`, so an update of the clone updates the panel.
6. Look for your web client's Nginx site config (Mainsail, Fluidd, or both: each has
   its own file and port) and, for each one, after showing you the exact
   change and asking for confirmation, add the `/bbox/` location block
   needed to serve the UI (backing up the file first). If it can't find or
   confidently patch a file, it prints the block for you to add by hand. Any
   site left without the block gets a reminder line at the end of the step.
   The Mainsail sidebar entry and embedded view (a `[webcam]` section in
   `moonraker.conf` and `.theme/navi.json`) are offered after the Nginx step, but
   skipped when only Fluidd is found: Fluidd has no way to add a sidebar entry.
   Before those two, it offers to add an `[update_manager]` entry to
   `moonraker.conf` (see [Updating](#updating)).
7. Look for `printer.cfg` and, after showing you the exact change and
   defaulting to **yes** on confirmation (just press Enter), add the
   required `[include ...]` lines (backing up the file first). If it can't find the file, or finds
   it already partially configured in a way it can't safely reconcile, it
   prints the block for you to add by hand instead.
8. Restart Klipper.

It's safe to re-run at any time — from the existing clone
(`cd ~/BBox-Launchpad && ./install.sh`) or via the one-liner above.
Re-running detects an existing install and offers a small menu instead of
installing again:

- **Update** — Pulls new commits (if any) and re-links/re-patches everything
  above. Anything already configured (Nginx, `moonraker.conf`, `printer.cfg`)
  is left alone.
- **Uninstall** — reverses everything this script added: the `printer.cfg`
  block, the Nginx block, the `moonraker.conf` entry (each confirmed and
  backed up first, same as installing them), the extras/config symlinks, and
  the installed UI. You're asked separately whether to keep `bt_config/`,
  since it may hold your hand-edited customizations. If Setup changed the
  wiring of your first tool (`[extruder]`), it also offers to turn your
  original lines back on. The clone at
  `~/BBox-Launchpad` itself is left in place — remove it yourself
  (`rm -rf ~/BBox-Launchpad`) if you don't plan to reinstall.

### Required `printer.cfg` includes

```
#--[ Begin: BBox Launchpad config files ]-----------------------------------------------
[include bbox_toolchanger/bt_base.cfg]
[include bbox_toolchanger/bt_utils.cfg]

# The Setup pages in the BBox Launchpad panel fill in bt_config/bt_customize.cfg (open Setup > Checklist)
[include bt_config/bt_customize.cfg]

# Machine-written calibration results (tool offsets, eddy baselines). Created on
# demand by the first calibration save - do not create it by hand. The '*' is what
# lets Klipper tolerate the file not existing yet: a plain missing include is fatal,
# a glob matching nothing is not. It must stay AFTER bt_customize.cfg, because a
# later include overrides an earlier one.
[include bt_config/bt_tool_offsets*.cfg]

[bbox_toolchanger]
#--[ End: BBox Launchpad config files ]-------------------------------------------------
```

The `[include bt_config/bt_customize.cfg]` is where your printer's settings live. You don't edit it
to get started: the **Setup** pages in the Launchpad panel write it for you. Open **Setup > Checklist** to see
what is still to do. The docking bay locations come from **Setup > Docks** (Docking Bay Calibrate),
and the tool-detect mcu pin from **Setup > Sensors**. If you prefer to edit by hand, see
`bbox_toolchanger/bt_customize_examples.cfg`.

`bt_config/bt_prime_tools.cfg` is optional and is not part of the block above. To use it, open **Setup > Modules > Prime tools**
in the Launchpad panel and choose **Turn on…**: that adds the include for you. Set its purge-row layout for your
bed (the rows and park point must be in front of the docks) and call `BT_PRIME_TOOLS TOOLS=1,1,0,0,0,0` from your own start macro
(`PRINT_START` or `START_PRINT`). The installer never updates your copy. If you uninstall and remove `bt_config/`,
delete that include line from `printer.cfg` if you added it by hand outside the Launchpad block, or Klipper won't start.

### Nginx (if you skipped the automatic step, or aren't using Mainsail's or Fluidd's Nginx)

Add this inside the `server { }` block of **each** web client's Nginx site config (Mainsail and
Fluidd have separate files and ports), then run
`sudo nginx -t && sudo systemctl reload nginx`:

```nginx
location = /bbox {
    return 301 /bbox/;
}
location = /bbox/index.html {
    alias /home/YOUR_USER/printer_data/config/bbox-ui/index.html;
    add_header Cache-Control "no-cache";
}
location /bbox/ {
    alias /home/YOUR_USER/printer_data/config/bbox-ui/;
    index index.html;
    try_files $uri $uri/ /bbox/index.html;
}
```

The UI is then available at `http://<your-printer>.local/bbox/`, or with the web client's port when
it is not 80: Fluidd is often on port 81, so `http://<your-printer>.local:81/bbox/`.

A web client without this block shows **itself** at `/bbox/` instead of the Launchpad panel (Fluidd answers
every unknown path with its own page). That matters if you also use the embedded view: Moonraker's
webcams are shared, so Fluidd lists the Launchpad view in its camera card too, and the card shows Fluidd
inside Fluidd until Fluidd's site has the block.

The `index.html` rule matters after an update: that file names the current UI bundle, so without
the rule a browser can keep running the old UI until it is hard-reloaded. If you set up the
`/bbox/` block earlier without it, `install.sh`'s Update offers to add it; by hand, add the
`location = /bbox/index.html` block above next to yours.

### Mainsail sidebar entry and embedded view (by hand)

The installer finds your web clients by the `apiserver` upstream that KIAUH writes into each nginx site file. A
site that proxies Moonraker some other way (for example straight to `127.0.0.1:7125`) is not found, and if the only
site found is Fluidd the Mainsail entries are skipped. To add them yourself:

1. Add this section to `moonraker.conf` and restart Moonraker. Moonraker's webcams are shared, so Fluidd
   (if you also use it) lists this view in its camera card too:

   ```
   [webcam BBox Launchpad]
   enabled: True
   service: iframe
   stream_url: /bbox/?embed=1
   aspect_ratio: 4:3
   location: printer
   icon: mdiPrinter3dNozzle
   ```

2. Create `~/printer_data/config/.theme/navi.json` (or add the entry to the array already in it) and hard-reload
   Mainsail in your browser:

   ```json
   [
     {
       "title": "BBox Launchpad",
       "href": "/cam",
       "position": 35,
       "icon": "M11.99 1C11.86 1.08 11.77 1.08 11.6 1.24C11.42 1.41 11.21 1.58 10.94 1.98C10.67 2.37 10.24 3 9.95 3.62C9.66 4.24 9.38 5.04 9.22 5.71C9.06 6.38 8.99 6.85 8.99 7.63C8.99 8.41 9.05 9.41 9.22 10.41C9.39 11.4 9.75 12.55 10.02 13.62C10.54 13.61 11.04 13.59 11.56 13.57C11.62 12.99 11.66 12.17 11.73 11.82C11.8 11.47 11.9 11.59 11.99 11.47C12.08 11.59 12.19 11.47 12.26 11.82C12.33 12.17 12.37 12.99 12.43 13.57C12.94 13.59 13.45 13.61 13.97 13.62C14.23 12.55 14.6 11.4 14.77 10.41C14.94 9.41 15 8.41 15 7.63C15 6.85 14.93 6.38 14.77 5.71C14.61 5.04 14.32 4.24 14.04 3.62C13.75 3 13.32 2.37 13.05 1.98C12.77 1.58 12.57 1.41 12.39 1.24C12.21 1.08 12.12 1.08 11.99 1ZM10.7 6.75a1.3 1.3 0 1 1 2.6 0a1.3 1.3 0 1 1 -2.6 0ZM8.61 9.01C8.85 10.21 9.09 11.41 9.34 12.61C8.94 12.85 8.62 12.97 8.15 13.35C7.68 13.72 7.06 14.38 6.51 14.89C6.47 14.81 6.42 15.05 6.4 14.65C6.38 14.24 6.37 13.03 6.41 12.44C6.44 11.85 6.45 11.5 6.61 11.08C6.77 10.67 7.03 10.3 7.36 9.95C7.7 9.61 8.19 9.32 8.61 9.01ZM15.38 9.01C15.14 10.21 14.9 11.41 14.65 12.61C15.05 12.85 15.37 12.97 15.83 13.35C16.31 13.72 16.93 14.38 17.47 14.89C17.51 14.81 17.57 15.05 17.59 14.65C17.6 14.24 17.62 13.03 17.58 12.44C17.55 11.85 17.54 11.5 17.38 11.08C17.21 10.67 16.96 10.3 16.63 9.95C16.29 9.61 15.79 9.32 15.38 9.01ZM10.13 14.86C10.2 14.86 10.29 14.89 10.36 14.9C10.38 14.95 10.38 14.69 10.42 15.04C10.46 15.39 10.52 16.33 10.6 17.02C10.69 17.72 10.85 18.62 10.93 19.23C11 19.83 11.02 20.06 11.04 20.64C11.06 21.22 11.04 22.32 11.03 22.68C11.03 23.03 11 22.75 10.99 22.79C10.95 22.81 11.26 22.82 10.87 22.85C10.47 22.89 9 22.98 8.61 23C8.22 23.02 8.56 22.97 8.53 22.96C8.53 22.92 8.43 23.13 8.53 22.85C8.63 22.56 8.97 21.76 9.13 21.26C9.27 20.77 9.34 20.32 9.43 19.85C9.51 19.38 9.55 19.24 9.62 18.44C9.71 17.63 9.87 15.63 9.93 15.04C9.99 14.46 9.95 14.97 9.96 14.93C10.02 14.91 10.07 14.86 10.13 14.86ZM11.99 14.38C11.79 14.38 11.58 14.39 11.38 14.39C11.34 14.46 11.26 14.1 11.28 14.59C11.3 15.08 11.37 16.24 11.49 17.36C11.6 18.48 11.82 20 11.99 21.31C12.16 20 12.38 18.48 12.5 17.36C12.62 16.24 12.69 15.08 12.71 14.59C12.72 14.1 12.64 14.46 12.61 14.39C12.41 14.39 12.2 14.38 11.99 14.38ZM13.86 14.86C13.79 14.86 13.7 14.89 13.63 14.9C13.61 14.95 13.61 14.69 13.57 15.04C13.53 15.39 13.47 16.33 13.39 17.02C13.3 17.72 13.14 18.62 13.06 19.23C12.99 19.83 12.97 20.06 12.95 20.64C12.93 21.22 12.94 22.32 12.96 22.68C12.96 23.03 12.98 22.75 13 22.79C13.04 22.81 12.72 22.82 13.12 22.85C13.52 22.89 14.99 22.98 15.38 23C15.77 23.02 15.43 22.97 15.46 22.96C15.46 22.92 15.56 23.13 15.46 22.85C15.36 22.56 15.01 21.76 14.86 21.26C14.71 20.77 14.65 20.32 14.56 19.85C14.48 19.38 14.44 19.24 14.36 18.44C14.28 17.63 14.12 15.63 14.06 15.04C14 14.46 14.04 14.97 14.02 14.93C13.97 14.91 13.92 14.86 13.86 14.86Z"
     }
   ]
   ```

   Mainsail shows the embedded view on its Webcam page, and this entry opens that page. Mainsail's own "Webcam"
   entry appears too; hide it under Settings > Interface > Navigation if you only want one.

## Updating

Re-run the install script from the existing clone and choose **Update** when prompted:

```
cd ~/BBox-Launchpad && ./install.sh
```

This pulls any new commits and re-links/re-patches everything, without
needing a manual `git pull` first.

`install.sh` also offers to add the `[update_manager]` entry below to
`moonraker.conf` (showing the exact change and backing up the file first). If
you skip that or want to add it by hand:

```
[update_manager BBox-Launchpad]
type: git_repo
channel: dev
path: ~/BBox-Launchpad
origin: https://github.com/sakitume/BBox-Launchpad.git
managed_services: klipper
primary_branch: main
install_script: install.sh
```

This lists BBox Launchpad in Mainsail's and Fluidd's update manager, so you can
see when there is a new version. Its Update button refreshes the software and the
control panel (reload the page afterward). It does not run `install.sh`, so
**files that a release adds are not linked**: when the release notes say so, also
run `install.sh` as above and choose **Update**.

Klipper and Moonraker restarts go through Moonraker's own REST API
(`/machine/services/restart`), the same mechanism Mainsail's own restart
buttons use — no `sudo` needed for either, regardless of how your printer's
`sudo` is configured. The one place this installer does need `sudo` is
writing the Nginx config during the automatic `/bbox/` setup; if that fails
(e.g. `sudo` requires a password on your system), it fails gracefully and
prints the block for you to add by hand instead of aborting the install.

