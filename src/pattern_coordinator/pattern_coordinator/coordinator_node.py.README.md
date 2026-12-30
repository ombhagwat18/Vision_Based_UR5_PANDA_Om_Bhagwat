# coordinator_node.py

The coordinator draws labels from a shuffled list and randomises the size, rotation and centre. A round ID prevents late messages from affecting a newer request.

The `_wait_for` helper sets the state and deadline together. Drawing failures and drawing or detection timeouts count as misses. After a detection the coordinator waits for the UR5 to park. If that wait expires, it logs a warning and keeps the result.
