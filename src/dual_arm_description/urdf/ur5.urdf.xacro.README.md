# ur5.urdf.xacro

The model loads the arm from `ur_description` and attaches an RGB camera to the wrist. The `ur5_` prefix keeps the frame names distinct. The simulation supplies its own control block and uses absolute mesh paths. The mover reads the expanded description at runtime.
