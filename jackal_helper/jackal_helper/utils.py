import os
from os.path import dirname
from ament_index_python.packages import get_package_share_directory

def get_pkg_src_path(jackal_pkg = False):
    # hack to get ws/src/The-Barn-Challenge-Ros2(/jackal_helper)
    workspace_path = dirname(dirname(dirname(dirname(get_package_share_directory("jackal_helper")))))
    BARN_challenge_src_path = os.path.join(workspace_path, "src", "The-Barn-Challenge-Ros2")
    if jackal_pkg:
        return os.path.join(BARN_challenge_src_path, "jackal_helper")
    return BARN_challenge_src_path


def parse_world_idx(world_idx:str)->str:
    world_idx = int(world_idx)
    if world_idx < 300:  # static environment from 0-299
        world_name = f"BARN/world_{world_idx}.world" 
        GOAL_DIST = 10 
    elif world_idx < 600:  # static environment from 0-299
        world_name = f"BARN_hidden/world_{world_idx - 300}.world" 
        GOAL_DIST = 10 
    # elif world_idx < 360:  # Dynamic environment from 300-359
    #     world_name = f"DynaBARN/world_{world_idx - 300}.world"
    #     GOAL_DIST = 20 
    else:
        raise ValueError(f"World index {world_idx} does not exist")

    return world_name, GOAL_DIST