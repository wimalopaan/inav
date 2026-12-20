# Twin VSP firmware configuration

Use the CLI tab of the INAV Configurator. Twin VSP provides manual control of two
standard PWM ESCs and four PWM servos without `mmix` or `smix` rules. Both ESCs
receive the same throttle command. Pitch commands fore/aft thrust, roll
commands lateral thrust, and yaw commands rotation. Heading hold, position
hold, missions and RTH are not supported in this mode. Save and reboot after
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
another free receiver port. Before powering the drives, test arm/disarm,
stick directions, neutral positions and ring limits with ESC power
disconnected. Verify that loss of the transmitter signal returns all four
servos to neutral, then check the ESC stop pulse with propulsion unloaded.
