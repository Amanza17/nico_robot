"""Script adjunto a /Campus: arranca el trafico al pulsar Play. Detecta los robots (articulaciones) de la escena."""
import sys
from pathlib import Path

import omni.usd
try:
    from omni.behavior.scripting.core import BehaviorScript   # Isaac Sim 6
except ImportError:
    from omni.kit.scripting import BehaviorScript             # versiones anteriores
from pxr import Usd, UsdPhysics


class CampusBehavior(BehaviorScript):
    def on_init(self):
        self.control = None

    def on_play(self):
        layer = next((l.realPath for l in self.stage.GetUsedLayers() if l.realPath.endswith('urjc_fuenlabrada.usda')), None)
        if layer is None:
            return
        sys.path.insert(0, str(Path(layer).parent))
        from campus_controller import CampusController
        root = str(self.prim_path)
        robots = [str(p.GetPath()) for p in self.stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):   # nunca ensucia la escena guardada
            self.control = CampusController(self.stage, root, robots)
        self.clock = 0.

    def on_update(self, current_time, delta_time):
        if self.control:
            self.clock += delta_time
            with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
                self.control.update(self.clock)

    def on_stop(self):
        self.control = None

    def on_destroy(self):
        self.control = None
