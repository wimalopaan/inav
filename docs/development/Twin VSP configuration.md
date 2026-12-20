# Twin VSP firmware configuration

Use the CLI tab of the INAV Configurator. This firmware stores the configuration
but does not drive the VSPs. Saving `TWIN_VSP` blocks arming; save `STANDARD` to
return to the normal mixer and arming behavior.

```text
set platform_type = BOAT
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
