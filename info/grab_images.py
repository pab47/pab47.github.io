"""Grab 10 images from the first Basler camera found and save them as PNGs.

Tested design target: pylon 8.0 + pypylon on macOS.
Usage:  python3 grab_images.py [num_images] [output_dir]
"""
import os
import sys

import cv2
from pypylon import pylon

NUM_IMAGES = int(sys.argv[1]) if len(sys.argv) > 1 else 10
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = sys.argv[2] if len(sys.argv) > 2 else os.path.join(SCRIPT_DIR, "captures")
WARMUP_FRAMES = 15  # lets continuous auto exposure / gain / white balance settle


def set_enum(cam, name, value):
    """Set an enum feature if the camera has it; otherwise skip with a message."""
    try:
        node = getattr(cam, name)
        if node.IsWritable():
            node.SetValue(value)
            print(f"  {name} = {value}")
        else:
            print(f"  {name}: not writable, skipped")
    except Exception as e:
        print(f"  {name}: not available ({e}), skipped")


def main():
    factory = pylon.TlFactory.GetInstance()
    devices = factory.EnumerateDevices()
    if not devices:
        sys.exit("No Basler camera found. Check the cable/power, and that "
                 "pylon Viewer can see it.")

    print("Cameras found:")
    for i, d in enumerate(devices):
        print(f"  [{i}] {d.GetModelName()}  SN {d.GetSerialNumber()}")

    cam = pylon.InstantCamera(factory.CreateDevice(devices[0]))
    cam.Open()
    print(f"Connected to {cam.GetDeviceInfo().GetModelName()}")

    print("Setting auto features:")
    set_enum(cam, "ExposureAuto", "Continuous")
    set_enum(cam, "GainAuto", "Continuous")
    set_enum(cam, "BalanceWhiteAuto", "Continuous")  # color cameras only

    # Convert anything (Bayer, YUV, ...) to BGR8 for saving
    converter = pylon.ImageFormatConverter()
    converter.OutputPixelFormat = pylon.PixelType_BGR8packed
    converter.OutputBitAlignment.Value = "MsbAligned"

    is_mono = str(cam.PixelFormat.GetValue()).startswith("Mono")

    os.makedirs(OUT_DIR, exist_ok=True)
    cam.StartGrabbingMax(WARMUP_FRAMES + NUM_IMAGES)

    n_warm = 0
    saved = 0
    try:
        while cam.IsGrabbing():
            result = cam.RetrieveResult(5000, pylon.TimeoutHandling_ThrowException)
            try:
                if not result.GrabSucceeded():
                    print(f"Grab failed: {result.ErrorCode} {result.ErrorDescription}")
                    continue
                if n_warm < WARMUP_FRAMES:
                    n_warm += 1
                    continue
                if is_mono:
                    img = result.Array
                else:
                    img = converter.Convert(result).GetArray()
                path = os.path.join(OUT_DIR, f"image_{saved:02d}.png")
                cv2.imwrite(path, img)
                saved += 1
                print(f"Saved {path}  ({result.Width}x{result.Height})")
            finally:
                result.Release()
    finally:
        cam.StopGrabbing()
        cam.Close()

    print(f"Done: {saved} images in {os.path.abspath(OUT_DIR)}")


if __name__ == "__main__":
    main()
