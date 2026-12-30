# pattern_recognizer_node.py

Once the camera settles, the recogniser chooses the most frequent label across fresh frames. It averages confidence over the agreeing frames and takes the median projected X and Y coordinates. If no usable frames arrive before the timeout, it publishes `UNKNOWN`.
