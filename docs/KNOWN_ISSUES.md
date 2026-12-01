# Known issues / open questions

1. **Reference point mismatch.** `geometry.py` measures the angle from the pixel
   (320, 480) but decides forward/backward at y = 240 and the hold zone is around
   y = 200-280. These come from the original script and were kept as is during the
   refactor. Probably the reference should be the image centre; needs a SITL run
   to confirm before changing.
2. **Hard coded pixel constants.** 320 / 480 / 240 assume a 640x480 camera, while the
   tracker scales the frame by 1.2 (768x576). Should be derived from the frame size.
3. **Body frame vs compass names.** Commands use `MAV_FRAME_BODY_OFFSET_NED`, where x is
   forward and y is right. The variables and log labels say north/east.
4. **Camera/vehicle coupling.** No camera intrinsics, no gimbal angle, no altitude
   used. Pixel error is mapped straight to velocity.
5. **Detection every frame re-initialises MOSSE** (after the first 10 frames following
   a lock), so the tracker mostly acts as a fallback when detection drops out.
6. **Model weights (35 MB) are committed to git.** Better to use Git LFS or a download script.
7. **dronekit** compatibility with Python >= 3.10.
