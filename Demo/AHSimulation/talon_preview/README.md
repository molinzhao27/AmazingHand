# Talon visual preview

Run `python build.py /path/to/deskarm/talon /path/to/deskworld/web` with mujoco, numpy, trimesh and fast-simplification. The generator uses the existing Deskworld web renderer up to its server section and writes amazing.html and amazing.bin. Open /amazing.html on the running Deskworld server. The viewer takes one snapshot of the desk and never sends commands. Use the wrist slider or orbit with the pointer. The back view hides the laptop for visibility.

The arm uses a fixed display pose with J5 retained. A cylindrical placeholder joins the five-digit hand to the roll cup. The palm shell and palm pad are omitted. Finger pose is settled in the standalone hand model. The combined assembly has no contact, strength or fit validation.
