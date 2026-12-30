# geometry.py

Camera geometry: quaternion to matrix, pixel to table-plane projection and the inverse.

Turning a pixel into a table position needs the camera intrinsics and the camera-to-table transform. Keeping it in a ROS-free file makes the maths testable.

The ray from the pixel is intersected with the plane z = 0 of the `table` frame.
