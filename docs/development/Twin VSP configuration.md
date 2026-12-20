# Twin VSP firmware configuration

Language: **English** | [Deutsch](Twin%20VSP%20configuration.de.md)

Use the CLI tab of the INAV Configurator. Twin VSP controls two
standard PWM ESCs and four PWM servos without `mmix` or `smix` rules. Both ESCs
receive the same throttle command. Pitch commands fore/aft thrust, roll
commands lateral thrust, and yaw commands rotation in manual mode. Save and reboot after
configuration; save `STANDARD` and reboot to return to the normal mixer.

```text
set platform_type = BOAT
set motor_pwm_protocol = STANDARD
set servo_protocol = PWM
set failsafe_procedure = DROP
set failsafe_min_distance = 0
set fixed_wing_auto_arm = OFF
feature PWM_OUTPUT_ENABLE
feature -REVERSIBLE_MOTORS
set vsp_drive_profile = TWIN_VSP
vsp_preset TRANSVERSE 240
set vsp_1_angle = 90
set vsp_2_angle = 0
set vsp_1_sway_reversed = ON
set vsp_1_ring_limit = 70
get vsp_
save
```

Use `vsp_preset TRANSVERSE <spacing_mm>` to place VSP 1 at port and VSP 2
at starboard, or `vsp_preset LONGITUDINAL <spacing_mm>` to place VSP 1 at the
bow and VSP 2 at the stern. Spacing is the distance between the VSP centres
(2-32000 mm). The command rewrites only `vsp_1_x`, `vsp_1_y`, `vsp_2_x` and
`vsp_2_y`. Edit those four settings for asymmetric installations. Coordinates
are in millimetres relative to the centre of gravity: positive X is forward,
positive Y is starboard. An odd spacing differs by one millimetre between sides
so the total distance stays exact.

Each VSP has a mounting angle in degrees (`0` points forward, `+90` to
starboard), and two independently reversible servo axes, `surge` and `sway`.
The four assignments are distinct zero-based servo channel numbers. Set the
pulse endpoints and centre in the standard servo configuration. The VSP
direction settings are `vsp_*_surge_reversed` and `vsp_*_sway_reversed`, not the
standard servo mixer rate. `vsp_*_ring_limit` stores the intended mechanical
limit (1-100% of the nominal combined deflection).

Use forward-only ESCs supporting standard INAV PWM (400 Hz). Set `min_command`
to their common stop pulse. With low throttle the ESCs stay stopped even when
armed; the servos can still be tested. Disarming or losing the RC link stops
the ESCs and returns all four servos to their configured centres. After a link
loss, disarm and rearm before driving again.

## Transverse installation example: Bauer-Modelle VSP

![Top view of two transversely installed Bauer-Modelle VSP drives with X/Y coordinates and independent mounting angles](assets/twin-vsp-transverse.svg)

The dot inside each drive outline marks the rotor centre, not a servo or motor
shaft. This is an INAV setup example, not a manufacturer's drawing: the 240 mm
spacing and the mounting angles are examples, not product dimensions or
recommendations.

- **Position:** Measure X and Y from the boat's centre of gravity with the
  boat loaded for operation. Positive X points to the bow; positive Y points
  to starboard. For the symmetric layout shown, `vsp_preset TRANSVERSE 240`
  sets VSP 1 to `(0, -120)` and VSP 2 to `(0, +120)` in millimetres. If the
  rotor centres are both 40 mm behind the centre of gravity, set `vsp_1_x`
  and `vsp_2_x` to `-40` after applying the preset.
- **Mounting angle:** Viewed from above with the bow up, measure clockwise
  from the boat's +X direction to the drive's local `+surge` direction (solid blue
  arrow). Enter that angle separately for each drive: `0` is bow, `90`
  starboard, `-90` port, and `180` stern. In the drawing, set
  `vsp_1_angle = 90` and `vsp_2_angle = 0`. The angle describes the installed
  orientation of the control axes, not the rotor's rotation direction or the
  position of the drive in the hull.
- **Servo directions and travel:** Map each servo to its local `surge` or
  `sway` axis. If an axis moves the wrong way, change its `_reversed` setting,
  not the mounting angle. Check both axes together with ESC power disconnected
  and set each `_ring_limit` so the linkage does not bind at diagonal commands.

## Navigation modes

Assign the switches in the INAV Configurator's Modes tab. Switch all navigation
modes off before arming. Calibrate the accelerometer and compass before testing.
All three modes require a compass; the GPS course over ground is not used as
the vessel's heading. Enable and configure GPS before assigning position hold
or waypoint mode.

| Mode in Configurator | Twin VSP behavior |
| --- | --- |
| `NAV COURSE HOLD` | Holds the current bow heading; pitch and roll remain manual. Yaw input lets the pilot turn and sets a new heading when released. |
| `NAV POSHOLD` | Captures the current position and corrects horizontally. Requires a valid GPS fix and position/velocity estimate. Combine with `NAV COURSE HOLD` to hold the bow heading as well. |
| `NAV WP` | Follows a loaded mission of plain `WAYPOINT` actions with a valid GPS fix and position/velocity estimate. Altitude and other action types are not supported. The boat slows near each waypoint and stops at the final one; it does not switch to position hold or RTH. |

Tune with `vsp_nav_max_speed` (default 80 cm/s), `vsp_nav_max_throttle`
(default 35% of throttle travel), and `vsp_nav_heading_full_error`
(default 60 degrees). Zero in any of these settings disables navigation.
The throttle stick remains a second ceiling; low throttle always stops both
ESCs. `nav_wp_radius` and `nav_wp_max_safe_distance` apply to waypoint missions.

`MANUAL` returns control to the pilot. If a required estimate is lost, a
mission is rejected, or the final waypoint is reached, both ESCs stop and
the servos return to neutral. Turn all navigation switches off before
reselecting an automatic mode. The CLI `status` shows the last navigation
stop reason.

## NEXUS X / XR

Leave UART1 unassigned, then select these timer modes in the CLI before saving:

```text
timer_output_mode 0 MOTORS
timer_output_mode 1 SERVOS
timer_output_mode 2 SERVOS
timer_output_mode 3 MOTORS
```

With the default VSP servo assignments, the hardware mapping is:

| Connector | Function |
| --- | --- |
| S1, S2 | VSP 1 surge, sway |
| S3, TAIL | VSP 2 surge, sway |
| ESC, AUX | ESC 1, ESC 2 |

UART1 uses the AUX/SBUS pins, so use the built-in UART5 receiver on the XR or
another free receiver port. Use an external compass for navigation; the
NEXUS X/XR has no onboard compass. Before powering the drives, test arm/disarm,
stick directions, neutral positions and ring limits with ESC power
disconnected. Verify that loss of the transmitter signal returns all four
servos to neutral, then check the ESC stop pulse with propulsion unloaded.
