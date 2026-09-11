# capstone_bringup/config

Run-mode configuration lives with the algorithm in `capstone_terrain/config`:

| file | scope |
|---|---|
| `terrain_algorithm.yaml` | shared algorithm parameters, all run modes |
| `device_synthetic.yaml`  | laptop-only synthetic demo assumptions |
| `device_limo.yaml`       | LIMO Pro template, still full of `UNKNOWN_SET_ME` |

Keep device values out of the algorithm file and synthetic assumptions out of
the device files. `limo_onboard.launch.py` refuses to start while
`UNKNOWN_SET_ME` is still present.
