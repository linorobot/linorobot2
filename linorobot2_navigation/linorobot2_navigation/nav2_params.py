# Copyright (c) 2021 Juan Miguel Jimeno
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Build the Nav2 parameter file from layered YAML files.

The layers, merged in this order (later files override earlier ones):

1. config/nav2/common.yaml: parameters that are the same on every release.
2. config/nav2/distro/<release>.yaml: only the parameters that differ on
   that release. If a release has no file, the nearest older release's file
   is used; Rolling uses the newest file.
3. The robot's parameters: the file given by the nav2_robot_params launch
   argument, or config/nav2/robots/${LINOROBOT2_BASE}.yaml if it exists.

Dictionaries are merged key by key. Any other value, including a list,
replaces the earlier one. See docs/evolution.md for why it is done this way.
"""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, Substitution
from launch.logging import get_logger
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions


def deep_merge(base, override):
    """Return base with override merged into it. Neither input is modified."""
    if not isinstance(base, dict) or not isinstance(override, dict):
        return override
    merged = dict(base)
    for key, value in override.items():
        merged[key] = deep_merge(base[key], value) if key in base else value
    return merged


def select_distro_file(distro_dir, distro):
    """Return the release file for distro, or None if there is none.

    Uses <distro>.yaml if it exists. Otherwise uses the newest file for
    Rolling, and the nearest older release for any other release (ROS 2
    release names are in alphabetical order).
    """
    names = sorted(
        f[:-len('.yaml')] for f in os.listdir(distro_dir) if f.endswith('.yaml')
    )
    if not names:
        return None
    if distro in names:
        chosen = distro
    elif distro == 'rolling':
        chosen = names[-1]
    else:
        older = [n for n in names if n < distro]
        if not older:
            return None
        chosen = older[-1]
    return os.path.join(distro_dir, f'{chosen}.yaml')


def nav2_param_files(config_dir, distro, robot_params='', robot_base=''):
    """Return the list of YAML files to merge, in order."""
    nav2_dir = os.path.join(config_dir, 'nav2')
    files = [os.path.join(nav2_dir, 'common.yaml')]

    distro_file = select_distro_file(os.path.join(nav2_dir, 'distro'), distro)
    if distro_file is None:
        raise RuntimeError(
            f"linorobot2_navigation has no Nav2 parameters for ROS_DISTRO '{distro}'"
        )
    files.append(distro_file)

    if robot_params:
        if not os.path.isfile(robot_params):
            raise RuntimeError(f'nav2_robot_params file not found: {robot_params}')
        files.append(robot_params)
    elif robot_base:
        robot_file = os.path.join(nav2_dir, 'robots', f'{robot_base}.yaml')
        if os.path.isfile(robot_file):
            files.append(robot_file)
    return files


def merge_nav2_params(files):
    """Merge the YAML files in order and return the result as a dict."""
    merged = {}
    for path in files:
        with open(path, 'r', encoding='utf-8') as f:
            merged = deep_merge(merged, yaml.safe_load(f) or {})
    return merged


class MergedNav2Params(Substitution):
    """Launch substitution that writes the merged Nav2 parameters to a file.

    Performs to the path of a temporary file, which can be passed to
    nav2_bringup as params_file or to RewrittenYaml as source_file.
    """

    def __init__(self, robot_params=''):
        super().__init__()
        self.__robot_params = normalize_to_list_of_substitutions(robot_params)

    def describe(self):
        return 'MergedNav2Params()'

    def perform(self, context: LaunchContext):
        config_dir = os.path.join(
            get_package_share_directory('linorobot2_navigation'), 'config'
        )
        files = nav2_param_files(
            config_dir,
            distro=os.environ.get('ROS_DISTRO', ''),
            robot_params=perform_substitutions(context, self.__robot_params),
            robot_base=os.environ.get('LINOROBOT2_BASE', ''),
        )
        get_logger('linorobot2_navigation').info(
            'Nav2 parameters merged from: ' + ', '.join(files)
        )
        out = tempfile.NamedTemporaryFile(
            mode='w', prefix='linorobot2_nav2_', suffix='.yaml', delete=False
        )
        with out:
            yaml.safe_dump(merge_nav2_params(files), out, sort_keys=False)
        return out.name
