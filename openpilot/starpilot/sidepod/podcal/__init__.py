"""Pod self-calibration library (design: ppusb/docs/POD_CALIBRATION_DESIGN.md).  Pure Python + numpy; no cereal, no native code.

The daemon `podcalibd` drives `facade.PodCalibrator`: it feeds timestamped inputs and publishes what `step()` returns.
"""
