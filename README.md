# ELO Operator Trainer

A practice simulator for driving the ELO robot. You drive the robot round a kitchen, put the trash in the
bin and put the dishes in the sink or the dish rack, against the clock. It runs in a web browser, on a computer or in a
Meta Quest headset.

**Start here: https://elorobotics.vercel.app**

That page opens the trainer in your browser, and shows how to run it with a headset.

## Launch page

After installing (see "Run it on your own laptop"), `npm start` opens the same page on your computer,
where each button starts the trainer: headset on a cable, headset over Wi-Fi, this computer, or the web.
Under **Experimental**, another button opens the room scanner (see "Build your own space").
Press `Ctrl + C` in the terminal to stop everything. The steps below do the same by hand.

There are three ways to use it. Pick one.

## 1. Try it now (nothing to install)

1. Open https://elo-kitchen-trainer.vercel.app on a computer.
2. Wait for it to load, then press **Start**.
3. Drive with the keyboard. The keys are listed at the top right of the page and [below](#keyboard).

## 2. Run it on your own laptop

You need a Mac or a Windows PC, with [Node.js](https://nodejs.org) (the current LTS version) and
[Git](https://git-scm.com/downloads) installed.

1. Open a terminal (on Windows: **Command Prompt**) and download the project:
   ```bash
   git clone https://github.com/Forrest404/elo-operator-trainer.git
   ```
   ```bash
   cd elo-operator-trainer
   ```
2. Install it (once):
   ```bash
   npm install
   ```
3. Start it:
   ```bash
   npm run dev:local
   ```
4. Open http://localhost:5174 in your browser and press **Start**.

To stop it, press `Ctrl + C` in the terminal.

On Windows, if PowerShell says "running scripts is disabled on this system", use Command Prompt instead.

## 3. Use it with a Meta Quest

Your laptop does the physics and the headset shows it, so cupboards and drawers open and the headset stays
fast. Do steps 1 and 2 of "Run it on your own laptop" first.

### With a USB cable (one command)

Set up once:

- Turn on developer mode for the headset in the Meta Horizon phone app.
- Install `adb`, the tool that talks to the headset over USB. On a Mac: `brew install android-platform-tools`.
  On Windows: download [platform tools](https://developer.android.com/tools/releases/platform-tools). If you
  have Android Studio, you already have it.

Then, every time:

1. Plug the headset into the laptop and switch it on.
2. Run:
   ```bash
   npm run headset
   ```
3. Put the headset on. The first time, it asks whether to allow USB debugging: choose **Allow**.
4. The trainer opens in the headset's browser by itself. Press **Start**. You are now in the kitchen, in
   front of a menu.
5. Point at **Start** on the menu and pull the trigger.
6. Hold the controllers inside the two glowing hands and press **A**. The drill begins.

Leave the terminal open while you play. Press `Ctrl + C` in it to stop. If the trainer does not open by
itself, open the headset's browser and go to `http://localhost:5174`.

### Over Wi-Fi (no cable)

The laptop and the headset must be on the same Wi-Fi.

1. Run:
   ```bash
   npm run quest
   ```
   On Windows, a firewall box may appear the first time. Choose **Allow**, or the headset cannot reach
   your laptop.
2. Find the line that starts with `Network:` in the terminal. It shows an address like
   `https://192.168.1.20:5173/`. Yours will have different numbers. If there are two such lines, use the
   one that does not start with `127`.
3. Put on the headset, open the Quest browser and type in that address.
4. The browser warns about the certificate. Choose **Advanced**, then continue to the page. (The warning
   appears because the page comes from your own laptop.)
5. Carry on from step 4 of the cable steps above.

Some Wi-Fi networks (universities, cafes) stop devices from reaching each other. If the headset cannot open
the address, use the cable.

The menu shows "Physics on your computer" in green when the headset is connected to your laptop. One
headset can drive at a time.

### Trigger motor (optional)

If you have the spring-back trigger motor from the `quest-haptics` project plugged into the laptop, the
trainer makes it push back harder while the claw squeezes something, so the trigger feels like it is
holding the object. It works whenever your laptop does the physics (both ways above).

1. In the `quest-haptics` folder, start its control program:
   ```
   python3 spring.py
   ```
2. Start the trainer as above. Its window prints `trigger motor: spring is on` when the motor is ready.

While a headset is driving, the trainer sets the motor's maximum torque: light resistance from the start
of the pull while the claw is empty (2.5 V), then more from the moment the jaws touch an object, up to the
hardest (6 V) at a full press, whatever the size of the object. It also keeps the motor's spring
firm and well damped, and starts the spring by itself, always with the claw empty. If one of the motor's
own safety checks switches it off, it is started again the next time the claw is empty. Stop on the
control program's page always works. The motor's firmware eases long hard pushes to 4 V to limit heat.
The settings (which claw, how hard, how soon the torque comes in, stiffness, damping, whether it may
start the motor) are under `HAPTICS` in `src/config.ts`. Without the motor
nothing changes: the trainer prints one line saying it was not found and carries on.

## 4. Build your own space (scan a room with your phone)

*Experimental: it may change, and cluttered or dark rooms may not come out.*

Film a room with your phone and drive the robot round it. This runs on a Mac with Apple silicon
(about 16 GB of memory free), because your computer builds the room from the photos.

Set up once (about 7 GB of downloads):

```bash
brew install uv cloudflared
uv venv --python 3.11 ~/.cache/elo-roomscan/venv
git clone https://github.com/facebookresearch/map-anything ~/.cache/elo-roomscan/src/map-anything
uv pip install --python ~/.cache/elo-roomscan/venv/bin/python -e ~/.cache/elo-roomscan/src/map-anything -r roomscan/pipeline/requirements.txt
```

The 3D model's weights (about 5 GB) download the first time the scanner starts.

Then, every time:

1. Run `npm start` and press **Open the room scanner** under Experimental, or run:
   ```bash
   npm run room
   ```
2. The page http://localhost:8790/room.html opens on this computer (or open it yourself). It shows a QR code. The scanner loads the 3D
   model when it starts (about a minute) and keeps it loaded, using about 5 GB of memory, until you stop
   it with Ctrl-C.
3. Scan the code with your phone's camera and open the link. Press **Start**, hold the phone sideways at
   chest height and walk slowly round the room. The phone uses its widest lens. A ring shows the
   directions you have filmed, and every 20 s or so a map of the room so far shows where the gaps are (in
   orange; tap the map to enlarge it). The line at the top says what to film next. The laptop shows the
   same map. When it says the room looks complete, press **Finish**.
4. Wait about a minute while the computer builds the room, then press **Drive the robot**. The page
   also shows a link for the headset.

The drill in a scanned room is the trash only: put the trash (up to 5 pieces, on the tables and worktops) in the bin. The room you see is
the scan; the robot touches simple boxes lined up with it. Things that are part of the scan (a kettle on
the worktop) cannot be moved, so clear the worktops before filming if you can.

The public link from `npm run room` changes every time and works only while the command runs. Anyone with
it can drive in a room whose link they have. Scans start only on this computer, only the phone that
scanned the code can send photos, and only this computer can list or delete rooms. The photos stay in
the room's folder until you delete the room. Rooms are kept in `~/.cache/elo-roomscan/rooms`.

## The drill

- Put the 5 pieces of trash in the bin.
- Put the 4 dishes in the sink or the dish rack.
- Everything is placed where the robot's claw can reach and grip it, and weighs what it would: a chair
  is heavy, a paper ball is not.
- The clock runs until both are done. Bumping into furniture adds time.

## Controls

### Meta Quest controllers

| Input | What it does |
|---|---|
| Move your hands | The robot's arms follow |
| Triggers | Close that claw. Pull further to squeeze harder |
| Left thumbstick | Drive |
| Right thumbstick, left or right | Turn |
| B / A | Shaft up / down |
| Turn or tilt your head | The robot's head follows |
| Lean forward | The robot leans forward |
| Y | Switch between the robot's view and a view from behind |
| X | Stop and go back to the menu |

### Keyboard

| Key | What it does |
|---|---|
| W A S D | Drive |
| Q / E | Turn |
| R / F | Shaft up / down |
| I J K L | Move the right hand forward, left, back, right |
| U / O | Move the right hand down / up |
| Shift + the same keys | Move the left hand |
| [ ] and , . | Tilt and roll the right hand (with Shift, the left) |
| Hold M / N | Squeeze the right / left claw fully |
| Hold B / Z | Squeeze the right / left claw halfway |
| Hold V | Lean forward |
| Drag with the mouse | Look around |
| C | Switch camera |
| Esc | Back to the menu |

## If something looks wrong

- **The website shows an old version.** Close every tab of the site and open it again.
- **The headset says your computer has a different kitchen or robot loaded.** Stop the command with
  `Ctrl + C`, start it again, and reload the page in the headset.
- **The headset cannot open the address.** Check both are on the same Wi-Fi. On Windows, check the firewall
  allowed Node.js. Otherwise use the USB cable.
- **`npm run headset` says the port is already in use.** Another copy of the trainer is running. Stop it
  with `Ctrl + C` in its window, or run `npm run headset -- 5180`.
- **`npm run headset` keeps waiting for the headset.** Check the cable carries data (some only charge),
  that developer mode is on, and that you chose Allow inside the headset.
- **It runs slowly when you open the website link directly in the headset.** There the headset does the
  physics itself. Use "Use it with a Meta Quest" above so your laptop does it.

## Changing the trainer

Building the kitchen in Blender, the project layout, the tests and how the public site is updated are in
[docs/DEVELOPING.md](docs/DEVELOPING.md).
