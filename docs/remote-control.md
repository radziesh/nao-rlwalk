# Remote control

All the controls send a velocity, `vx` forward, `vy` left and `wz` left turn, several times per second. The module stops walking
**0.5 s after the last packet**, so a closed program, a locked phone or a lost Wi-Fi connection leaves the robot standing in balance.
Touching the head or a fall always makes the motors limp, whatever control is in use.

Speeds at 100 %: forward 0.30, backward 0.12, sideways 0.07 m/s, turning 0.6 rad/s. Keys 1–5 select 20–100 %. At low
levels each held key gives at least 0.04 m/s or 0.16 rad/s, because below that the policy would just stand.

| Key | Action |
|---|---|
| hold W / S | forward / backward |
| hold A / D | sideways left / right |
| hold Q / E | turn left / right |
| W + Q/E, A/D + Q/E | curve / turn while side-stepping (each axis may have its own level on the phone and the PC) |
| 1–5 | speed 20–100 % |
| T | stand up slowly and start the policy (`RLWalk.start`) |
| U | only stand up through ALMotion, without the policy |
| X or space | stop: feet together, sit down, motors off |

## 1. Keyboard in a terminal on the robot (`robot/keys.py`)

```bash
scp robot/keys.py nao@<robot>:/home/nao/
ssh nao@<robot>
python keys.py
```

The keys are the ones in the table above. A terminal does not report released keys, so the robot stops about 0.25 s after a key is released.
Ctrl+C stops the robot and exits.

## 2. PC remote (`client/nao_remote.py`, Windows)

```bat
client\build_link.bat                       :: once, needs VC++ 2010 and the NAOqi SDK (see installation.md)
python client/nao_remote.py <robot address>  :: 127.0.0.1 = a *_naoqi Webots world
```

It connects through NAOqi (port 9559) and sends `RLWalk.setVelocity` 20 times per second. Velocity sources, where the first active one wins:

1. **Keyboard** (window focused): the keys above.
2. **On-screen buttons Q W E A S D**, held with the mouse. As on the phone page, W/S plus Q/E combine into a curve, and any other new
   button replaces the held one.
3. **On-screen pad and bar**, the same as on the phone page. The square pad gives W/S (up/down) and Q/E (left/right), so both can be at full
   deflection at once. Near the centre lines it snaps to exactly straight or to turning in place, and the knob shows the snapped position. The bar
   below it is A/D, the side step. Releasing the mouse button means stand still.
4. **Game pad** (XInput, for example Xbox): left stick = forward/back and sideways, right stick = turn; A = start,
   B = stop and sit down, Y = only stand up.
5. **Pelco-D joystick** over an RS485-to-USB adapter (`pyserial`): tilt = W/S, pan = Q/E, zoom tele/wide = A/D;
   preset 1 = start, 2 = stop and sit down, 3 = only stand up. A move is kept until the joystick sends its stop frame.

## 3. UDP protocol (port 17005)

The keyboard on the robot and the phone page talk to the module directly over **UDP 17005**. If you want to write your own client:

```
PC  -> robot:  "NRL1 <seq> <vx> <vy> <wz> <cmd>"            about 20 times/s; cmd: 0 = walk, 1 = stop and sit, 2 = stand up
robot -> PC:   "NRL1 <state> <vx> <vy> <wz> <tilt_deg> <battery> <temp> <late_%>"
```

After the first packet the module listens only to that sender's IP address. With no packet for 0.5 s, the velocity is zero.

## 4. Phone page (`robot/phone.py`, iPhone, Android, any browser)

The robot itself serves a small web page:

```bash
scp robot/phone.py nao@<robot>:/home/nao/
ssh nao@<robot> "nohup python /home/nao/phone.py > /home/nao/phone.log 2>&1 &"
```

On the phone, on the same Wi-Fi, open `http://<robot>:8090`. In Safari, Share → Add to Home Screen gives a full-screen app.

- **Square pad**: up/down = forward/back, left/right = turn. It snaps to the centre lines, so that walking exactly straight or turning in place is easy.
- **Bottom slider**: side step (A/D). It works together with the pad.
- Q W E / A S D buttons, the speed 20–100 %, and START / STAND UP / STOP.

### As a Choregraphe application

**Ready-made project:** `choregraphe/RLWalk Web Phone Controller.crg` (the same project unpacked, for reading or opening
the `.pml` directly: `choregraphe/RLWalk Web Phone Controller/`). In Choregraphe: *File → Import / Open project*, connect to the robot,
then press *Play* (or install it on the robot as an application and start it from the robot's web page or with the head buttons).
While the behaviour runs, the robot serves the phone page `http://<robot>:8090`. The project starts two boxes together:

- **Phone Controller**: the phone page and the UDP sender, exactly `robot/phone_box.py`.
- **Set Fall Manager (Disable)**: switches the NAOqi Fall Manager off while the behaviour runs and restores the previous state
  when it stops. Switching it off is required (see [robot.md](robot.md#the-naoqi-fall-manager-switching-it-off-is-required)). It takes effect only
  once the consent has been given (`python disable_fall_manager.py` on the robot once, then `nao restart`). Without the consent the Fall Manager stays on.

The project requires NAOqi 2.1.4.13 on a NAO H25. The RLWalk module must be installed. The page's START and STAND UP buttons call `RLWalk.start` / `RLWalk.standUp`. STOP sends a stop over UDP.

To build the same thing by hand: there is nothing to start over ssh. In Choregraphe, create a Python box with inputs `onStart`, `onStop` and output `onStopped`, replace
its script with the whole of `robot/phone_box.py`, and connect it to the behaviour's start. The page is served while the behaviour runs.
`phone_box.py` is generated from `phone.py` by `python robot/make_phone_box.py`, so regenerate it after editing `phone.py`.

## 5. Choregraphe / qicli / your own code

```bash
qicli call RLWalk.start
qicli call RLWalk.setVelocity 0.1 0 0     # repeat at least every 0.5 s
qicli call RLWalk.stop
```

See the [module API](robot.md#module-api-naoqi-module-rlwalk).
