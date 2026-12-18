# Per-arm calibration

For hardware only, export the two LeRobot SO-101 follower calibrations as
`left.json` and `right.json` here, or pass separate paths with
`--left-calibration` and `--right-calibration`. Match each file to the
serial bus it was measured on. These local files are ignored by Git.
Simulation uses the URDF joint limits when these files are absent.
