# Calibrated optical fixture

`optical-mixed-v1.jpg` and `optical-mixed-v1.json` describe one synthetic upright frame of the revision 2 portable field. The perspective scene uses two adjacent walls, the GPS strip code from the field map, and the AprilRobotics reference bitmaps. The camera intrinsics are intentionally off-center with different horizontal and vertical focal lengths. Use the image with the intrinsics for repeatable detector and pose tests, and without the intrinsics to exercise the no-fix path. These ideal intrinsics apply to this fixture only. [AprilRobotics tag36h11 reference images](https://github.com/AprilRobotics/apriltag-imgs/tree/master/tag36h11)

- Frame sequence `42` identifies both the raster and the corresponding observations. Coordinates are measured in pixels from the upper left of the upright raster, with field axes and camera orientation defined by the field map and companion protocol.
- The complete wall tags are `101` and `102`. Their corners start at the printed top left of the black border and proceed clockwise. Tags `100` and `103` are clipped and should be rejected.
- The GPS reference spans specify visible column windows on strips `1` and `2`. The corners describe those windows in column order, from the start of the top row clockwise to the start of the bottom row. A detector can report a larger observed span.
- This image omits real lens distortion, lighting, motion blur, and printing tolerances. Field testing with a physical camera and printed tags is still required.
