# Controller drive screen (design C) and manifold stances

State-based touchscreen UI for the OAS-Man controller (Waveshare 3.5 in, 480 x 320 or 320 x 480)
plus the manifold support it needs. An interactive WebAssembly demo (the real LVGL screen code compiled with Emscripten, see
`tools/controller-web-sim/`) and a slide deck live beside this file:
`docs/controller-ui/index.html` (self-contained, works offline) and
`docs/controller-ui/air-suspension-controller-ui.pdf`.

## The screen

Three height keys are always on screen: **High**, **Medium**, **Low**. One **action button** appears
only when the car has something to offer, and its colour says what kind:

| Gear | Speed | Action button | Colour | What the car does |
|---|---|---|---|---|
| P | at rest (< 0.5 mph) | Air out (hold 1.5 s) | red | vents every corner to 0 % (level -1) |
| D | standstill (< 0.5 mph) | Cheetah stance | yellow | nose to level 0.25, tail to level 1.5 |
| D | rolling (> 0.5 up to 45 mph) | Axle lift | yellow | nose to level 1.5 (never below the chosen preset), tail stays |
| D | over 45 mph | none | | just the three heights |
| R, N | any | none | | just the three heights |

While a stance is on the button inverts (dark sign, coloured border) and reads **End stance** /
**Lower axle** / **Air up**. Tapping it turns the stance off. Red = Air out, yellow = a temporary stance.
Mode transitions have hysteresis: Highway starts above 45 mph and ends at 42 mph or below; around a
standstill, Moving starts at 0.5 mph or above and Stopped resumes at 0.2 mph or below (0.5/0.2 mph).

The scale between the keys and the button shows where the car is: a line with four detents,
**Air out (-1), Low (0), Medium (1), High (2)**. The two needles show the measured front and rear
heights (commanded preset plus spot twist); they read as one line when the car is level and split in
a stance. The ticks show each end's target height (blue accent marks). A green riser joins the
needles, amber when they split.

**Tools (icons only, no words):** the tool area is reserved in every mode and the action area splits
75 % / 12.5 % / 12.5 %. **Settings** is always available, including while offline or when CAN data is
missing. **Manual** is offered whenever it is safe (offline, in Park, or with NoData — any gear when
CAN data is missing or untrusted) and is hidden only while fresh vehicle data says the car is moving;
the manual screen's motion interlock also refuses to open valves on fresh moving data. In NoData both
screens stay fully usable (Manual drives the valves over BLE only), so the suspension can still be
controlled if the CAN bridge fails.
Landscape (right column 172 x 220 plus the 82 x 76 tool row): the action button is 172 x 220 and two
82 x 76 tool buttons sit under it (8 px gutters).
Portrait (bottom band 296 x 104): the action button is 214 x 104 and two 74 x 48 tool buttons are
stacked beside it (8 px gap).
- **Manual** shows two stacked chevrons (LV_SYMBOL_UP over LV_SYMBOL_DOWN: raise or lower) and opens
  the upstream manual-control screen
  full screen, with a Back button top-left: the six hold-to-move pills (front driver, front axle,
  front passenger / rear driver, rear axle, rear passenger) that drive the valves directly through the
  valve-control characteristic, exactly as the old Home tab did. It works whenever the screen is
  powered, offline included; it is offered from the drive screen except while fresh data says the car
  is moving. In portrait the two axle pills are labelled **Front** and **Rear** (the landscape names
  are Front axle / Rear axle).
- **Settings** opens the legacy Settings screen full-screen with a Back button top-left.
- **Saving a preset:** press and HOLD (about 0.4 s) a height key (High, Medium or Low) while in Park.
  The current sensor heights are saved to that preset (`SAVECURRENTPRESSURESTOPROFILE`) and the screen
  shows "Saved High / Medium / Low". The release that follows a hold does not also load the preset;
  holding does nothing while not in Park, while disconnected, or while a stance (Air out included) is
  on, so a stance height can never overwrite a preset. This replaces the old Save button.

With `ENABLE_DRIVE_UI 1` the old Home/Presets tabs are not built; the manual screen reuses the old
Home pills, and driving heights come from the three keys.

### Levels and heights

Levels are names, not PSI: `-1` air out, `0` Low, `1` Medium, `2` High. Heights interpolate linearly
between the saved presets. The height keys map to manifold profiles **Low = profile 1, Medium =
profile 2, High = profile 3** (0-based; `kPresetLow/Med/High` in `ui_scrDrive.cpp` /
`drive/preset_map.h` and `STANCE_PRESET_*` in `stance.h`). Profile 0 is the manifold's internal
air-out path and profile 4 is spare: this UI never selects, saves or returns to them. If the status
`presetIndex` is 0 or 4 (set by another client), no height key is highlighted. Stances use:

- Cheetah: front `0.25` (a quarter from Low to Medium), rear `1.5` (halfway Medium to High).
- Axle lift: front `1.5`, or the chosen preset when that is already higher (High stays put: lift
  never lowers the nose). Rear stays at the chosen preset.
- Air out: `-1`, which always means **0 %**. Ride height is never negative.

## Look and feel (Apple HIG + OEM+ dark)

Styled after Tesla's native settings screen and guided by Apple's Human Interface Guidelines
(clarity, deference, consistency, restrained colour, legible type, purposeful motion):

- **Canvas and surfaces:** near-black `#0A0B0D` canvas, dark cards `#16181B` with a 1 px hairline
  `#24272B`, corner radius 14. Elevation is a lighter surface, not a shadow.
- **Selection by shape, not hue:** the chosen height key is filled white `#F2F4F6` with ink text
  `#0C0E10`. While a stance sets the heights, the chosen key drops to a 2 px blue `#4C8DFF` outline
  (it is not where the car is).
- **One accent colour:** blue `#4C8DFF` = target ticks and the off-state outline. Colour is never the
  only cue (label + border + fill all change).
- **Semantic colour kept from the road-sign layout, toned to match:** deep red `#C62828` = Air out,
  yellow `#F5C400` = a temporary stance (Cheetah, Axle lift). While a stance is on the button goes
  dark with a 2 px coloured border and coloured text. The hold fill is the same deep red.
- **Scale:** quiet rail `#30353A`, marks `#6A7178`, needles white `#EDEFF1` with ink letters;
  riser neutral `#4A5157`, amber `#FFB020` only while the front and rear are apart in a stance.
- **Type:** Montserrat (SemiBold 30 for keys, action labels and the Manual title; SemiBold 20 for
  needle letters, messages, pill names and values — Drive/Manual labels are >=20 px). Two subset
  Montserrat fonts in `Wireless_Controller/src/ui/fonts/` replace the earlier B612 fonts; the
  24 px tool icons and Manual arrows use LVGL's built-in Montserrat 24.
- **Motion:** none - needle/tick positions, colours and overlays update directly each frame; no
  easing or `prefers-reduced-motion` handling is implemented.
- **Touch:** primary keys are about 31 x 15 mm (portrait 32.6 x 16.6 mm); the tool buttons are
  secondary and sized to the 25 % area budget (13 x 12 mm landscape group).
- **Manual screen:** rebuilt to match the drive screen (`ui_scrManual.*`): own Back pill, centred title,
  six dark pill cards with up/down chevrons and a centre band showing the corner/axle name and live
  value. Sized for the 3.5 in in-car panel: title 30 px, values 20 px SemiBold white, names 20 px
  grey, arrows and Back 24 px (built-in Montserrat). Held arrows turn white. Leaving the
  screen closes all valves.
- **Settings screen:** the existing options page is re-skinned centrally under `ENABLE_DRIVE_UI`:
  default theme palette is the OEM+ one (blue `#4C8DFF`, slate `#2A3038`, near-black `#0A0B0D`), section
  headers are quiet grey, option buttons are dark cards with a hairline border, text fields are dark
  with a hairline border. Its dropdown already used this dark palette. 1 px separators, radius 12.
- **Not yet restyled:** the optional key-fob / Wi-Fi update sub-pages still use the legacy layout, and
  old radio/sand/purple themes in Settings still work (they re-colour the legacy screens only).

## How it works

- **CAN bridge** reads speed and gear (listen-only) and sends CANREPORT to the manifold.
- **Manifold** adds speed, gear, active preset and the current stance (0 none, 1 air out, 2 cheetah,
  3 axle lift) to the StatusPacket it already sends the screen 4 times a second
  (`ESP32_SHARED_LIBS/src/VehicleStatus.h`, args[16..24]).
- **Controller** runs `drive::DriveMode` (`Wireless_Controller/src/drive/drive_mode.*`, pure C++,
  161 host checks) to pick the mode, the slot, the hysteresis, the Air out hold and the tap locks.
- Requests go back as `STANCECMD` (41): `args[0]` = stance id, `args[1]` = on/off.
- **The car owns the stance.** `OASMan_ESP32/src/stance.*` accepts a request only with fresh
  speed/gear data and the right gear/speed, ends it by itself when the rule says so, and hands the
  targets to height hold:

| Stance | May start when | Ends by itself when |
|---|---|---|
| Air out | P, under 0.5 mph | gear leaves P, or P reads moving, or CAN evidence is lost |
| Cheetah | D, under 0.5 mph | speed reaches **5 mph**, or gear leaves D, or CAN evidence is lost |
| Axle lift | D, over 0 up to 45 mph | speed over **45 mph**, or gear leaves D, or CAN evidence is lost |

Ending a stance returns to the preset that was active before it: the active profile is never
changed by a stance. Losing CAN evidence (bridge stale or caution) ends the stance at once; height
hold then drops to its fill-only caution behaviour, so nothing vents on untrusted data.

- **Height hold** (`heightHold.cpp`): while a stance is on, `in.targetPreset` is replaced by the
  stance targets, `in.ignoreTwist` is set (stance targets are absolute, not spot twist + preset),
  and for Air out `minRide` is passed as 0 so the min-ride floor does not lift the car back up. No
  other path is exempt: the floor still applies to normal hold and to the other stances.
- **Stances need height control**: height-sensor mode, maintain pressure on, safety mode off.
  Otherwise the manifold refuses every stance request (the screen may still offer a button; the
  request is ignored). Pressure mode is not supported.
- **Not connected / no speed data**: the screen shows "Not connected" (heights disabled) or
  "No speed data" (no action button, heights still usable). Rejecting stale data can only remove the
  action button, never add one; Settings stays available and Manual stays fail-open.

- **Bluetooth passkey change:** Settings → Config → Bluetooth Passkey (6 digits) accepts values
  from 1 to 999999 (the stored value is an integer, so leading zeros are not significant). While
  connected, the controller does not save the new key immediately: it sets the auth result to
  WAITING, queues an `AUTHPACKET` WAITING auth with the current passkey so the manifold records
  fresh proof, then writes `AUTHPACKET` UPDATEKEY with the new key directly and waits for the write
  to succeed. Only then is the new key saved and a success dialog shown; a failed re-auth or write
  shows "Passkey not changed" and keeps the old key. The manifold accepts UPDATEKEY within 10 s of
  the successful WAITING auth on the same connection and sends no reply to UPDATEKEY; a pending
  change is cleared on disconnect. While disconnected (or to correct a mismatch with the manifold)
  the key is saved locally at once and the auth blacklist is cleared; it takes effect on the next
  connection.

## Build

```bash
# Controller (fonts are converted Montserrat in Wireless_Controller/src/ui/fonts)
version_num=test release_tag_name=build-local pio run -e controller_ws3p5_release
# Manifold
version_num=test release_tag_name=build-local pio run -e manifold_v4_release
```

The controller and manifold builds succeed. Host tests (`OASMan_ESP32/test/run_tests.sh`,
`Wireless_Controller/test/run_tests.sh`) all pass (OASMan 360 checks; Wireless 193 checks),
including 53/53 stance-rule checks and 25/25 motion-interlock checks.

## Not verified yet (needs the car / bench)

Only host tests and builds have run. Nothing here has driven a valve or drawn on the panel.

On-device test plan (each step should FAIL on the old firmware, so the result is meaningful):

1. Power up in Park, bridge connected. Pass: the drive screen appears with Medium filled, needles
   level at Medium; the Air out button is red. Fail: old tab UI, missing needles, or "No speed
   data" with the bridge up.
2. Hold Air out for 1.5 s. Pass: red fill rises while held; car vents to 0 %; button reads Air up;
   the car stays down (height hold does not lift it back). Fail: any lift-back, or a tap airs out.
   Leave Park: pass = ends and returns toward the chosen height.
3. In Drive at a standstill: button reads Cheetah stance. Tap. Pass: nose drops, tail rises, needles
   split, button reads End stance (yellow border). Fail: button does nothing (check height-sensor
   mode / maintain / safety), or heights snap back within a second (height hold not accepting the
   targets).
4. Pull away slowly. Pass: stance holds under 5 mph; at 5 mph the car returns to the preset chosen
   before and the button becomes Axle lift (without touching it). Fail: cheetah ends at 0.5 mph, or
   never ends.
5. While rolling between 0.5 and 45 mph tap Axle lift. Pass: nose rises to halfway Medium-High,
   tail stays, button reads Lower axle. Fail: nothing happens (check gear/speed limits in
   `stanceCanEngage`). Exceed 45 mph: pass = lifts ends and returns to the chosen preset.
6. Shift to N then R: pass = no action button in either. Pass at 0 mph in R/N too.
7. Drive with the CAN bridge powered off (or pull it): pass = action button disappears, "No speed
   data" shows, and any active stance ends without venting. Reconnect: pass = returns to normal and
   a stance returns to its preset height.
8. Open Settings (available in every mode, including offline/NoData), change something, press Back:
   pass = returns to the drive screen.
9. Rotate the device if auto-rotate is on: pass = screen rebuilds in the other orientation.
10. Tap a height key while a stance is on: pass = loads that preset and ends the stance.
11. Park: tap Manual. Pass = the six pills appear (front/rear driver and passenger, plus both axles);
    holding a pill's up or down half moves only that corner / axle and stops on release. Back
    returns to the drive screen. Fail = pills do nothing while connected (valve path), or a pill
    sticks open on release.
12. Park: press and hold High for ~1 s. Pass = "Saved High" appears, nothing loads; release does not
    load High either. Afterwards, moving away and tapping High returns to the heights that were
    shown when held. Repeat on Medium and Low. Fail = saved while moving/disconnected, or the hold
    also loads the preset on release.

## Known gaps / decisions to confirm

- Preset mapping is fixed for this UI: **Low = profile 1, Medium = profile 2, High = profile 3**
  (0-based). Profile 0 stays the manifold's internal air-out path and profile 4 stays spare, so the
  drive keys and hold-to-save only ever send profiles 1/2/3. The base profile default is 2
  (Medium). The manifold's save/load handlers keep their existing 0..4 bounds so upstream clients
  still work; the new UI's key handlers additionally reject any profile outside 1..3.
- Cheetah "returns to the previously set preset": the active profile is never changed by a stance,
  so returning to the active profile is the previous preset. Tapping another key during a stance
  loads that preset and ends the stance (by design).
- The screen also offers buttons in pressure mode where the manifold refuses stances; it could hide
  them once the config flags are checked. Not done.
- Portrait geometry is implemented from the mock but has only been compiled, not seen.
- Old Home/Presets code is still in the tree (compiled out of the flow when `ENABLE_DRIVE_UI 1`).
