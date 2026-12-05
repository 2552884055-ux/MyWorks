"""Run the production loop backend with passive wall-clock instrumentation."""
import json
import os
from pathlib import Path
import sys
from time import perf_counter

sys.path.insert(0, str(Path(sys.argv.pop(1)).resolve().parent))
from loop_backend import LoopBackend, rospy

output = Path(os.environ["THESIS_LOOP_PROFILE"])

class ProfiledBackend(LoopBackend):
    def optimize(self):
        start = perf_counter()
        result = super().optimize()
        elapsed = (perf_counter() - start) * 1000
        with output.open("a") as file:
            file.write(json.dumps(dict(stamp_s=self.frames[-1].stamp.to_sec(),
                                       keyframes=len(self.frames), optimization_ms=elapsed))+"\n")
        return result

rospy.init_node("loop_backend")
backend = ProfiledBackend()

def finish():
    with output.open("a") as file:
        file.write(json.dumps(dict(final_keyframes=len(backend.frames)))+"\n")

rospy.on_shutdown(finish)
rospy.spin()
