# observation_mover_node.py

The mover reads the arm chain from `/ur5/robot_description` and uses TF to express the observation point in the base frame. It solves for a downward-facing camera pose and sends a joint trajectory.

It publishes `/ur5/observation_ready` on arrival. A detection triggers the return trajectory. A successful return publishes `/ur5/parked`.
