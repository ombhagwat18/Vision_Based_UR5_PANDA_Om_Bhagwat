# bringup.launch.py

The two arms share the same state publisher and spawn helpers. Each robot gets its own namespace and description topic.

The launch file waits three seconds before spawning the robots. Controller spawners run in sequence when earlier processes exit. The drawer starts five seconds after the Panda controller spawner exits. The coordinator has a separate ten-second timer. Process exits alone do not confirm readiness.

Use `gui`, `render_engine`, `use_rviz`, `start_coordinator` and `rounds` to change how the simulation starts.
