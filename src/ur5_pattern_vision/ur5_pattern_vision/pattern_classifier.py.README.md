# pattern_classifier.py

OpenCV isolates red pixels and cleans up the mask. A gap inside the largest contour helps distinguish closed outlines from a zigzag. Shape rules use circularity, solidity, extent, triangle fit, hull vertices and convexity defects. The winning score is a confidence measure. Scores below `unknown_below` produce `UNKNOWN`.
