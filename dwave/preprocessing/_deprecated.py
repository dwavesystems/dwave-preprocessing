# Copyright 2026 D-Wave
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#   http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import importlib
import warnings

# The dimod module to import each deprecated name from
_DIMOD_MODULES = {
    'cyPresolver': 'dimod.presolve.cypresolve',
    'Feasibility': 'dimod.presolve',
    'InvalidModelError': 'dimod.presolve',
    'Presolver': 'dimod.presolve',
    'roof_duality': 'dimod.presolve.lower_bounds',
    'TechniqueFlags': 'dimod.presolve',
}


def deprecated_getattr(module, names):
    """Create a module-level ``__getattr__`` for names moved to dimod.

    Python calls it for names the module doesn't define, so the module
    must not import ``names`` itself or they won't warn.
    """
    def __getattr__(name):
        if name not in names:
            raise AttributeError(f"module {module!r} has no attribute {name!r}")

        source = _DIMOD_MODULES[name]
        warnings.warn(f"{module}.{name} is deprecated, use {source}.{name} instead.",
                      DeprecationWarning, stacklevel=2)
        return getattr(importlib.import_module(source), name)

    return __getattr__
