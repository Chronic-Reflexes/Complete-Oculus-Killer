"""Start the de-oculus SteamVR dashboard menu (floor calibration)."""
import os
import runpy

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
runpy.run_path(os.path.join(HERE, "driver", "deoculus", "deoculus_menu.py"), run_name="__main__")
