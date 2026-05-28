from typing import Optional
from .configs import WorkflowConfig

CONFIG: Optional[WorkflowConfig] = None



def set_config(cfg: WorkflowConfig):
    global CONFIG
    CONFIG = cfg
    print("global_config loaded:", __file__)