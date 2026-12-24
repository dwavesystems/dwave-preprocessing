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

import pickle
import subprocess
import sys
import unittest

import dimod
import dimod.presolve.cypresolve
import dimod.presolve.lower_bounds

import dwave.preprocessing
import dwave.preprocessing.lower_bounds
import dwave.preprocessing.presolve.cypresolve


class TestReExports(unittest.TestCase):
    def test_names(self):
        presolve = dimod.presolve
        cypresolve = dimod.presolve.cypresolve
        lower_bounds = dimod.presolve.lower_bounds

        names = {
            dwave.preprocessing: {
                'Feasibility': presolve, 'InvalidModelError': presolve, 'Presolver': presolve,
                'TechniqueFlags': presolve, 'roof_duality': lower_bounds},
            dwave.preprocessing.lower_bounds: {'roof_duality': lower_bounds},
            dwave.preprocessing.presolve: {
                'Feasibility': presolve, 'InvalidModelError': presolve, 'Presolver': presolve,
                'TechniqueFlags': presolve},
            dwave.preprocessing.presolve.cypresolve: {
                'cyPresolver': cypresolve, 'Feasibility': presolve, 'TechniqueFlags': presolve},
            dwave.preprocessing.presolve.exceptions: {'InvalidModelError': presolve},
            dwave.preprocessing.presolve.pypresolve: {
                'Feasibility': presolve, 'Presolver': presolve, 'TechniqueFlags': presolve},
        }

        for module, sources in names.items():
            for name, source in sources.items():
                with self.subTest(module=module.__name__, name=name):
                    message = (f'^{module.__name__}.{name} is deprecated, '
                               f'use {source.__name__}.{name} instead.$')
                    with self.assertWarnsRegex(DeprecationWarning, message) as cm:
                        obj = getattr(module, name)
                    self.assertIs(obj, getattr(source, name))
                    self.assertEqual(cm.filename, __file__)  # the caller's line

    def test_missing_name(self):
        with self.assertRaisesRegex(AttributeError, "'dwave.preprocessing' has no attribute 'a'"):
            dwave.preprocessing.a

    def test_star_import(self):
        namespace = {}
        with self.assertWarns(DeprecationWarning):
            exec('from dwave.preprocessing import *', namespace)
        self.assertIs(namespace['roof_duality'], dimod.presolve.lower_bounds.roof_duality)
        self.assertIs(namespace['ScaleComposite'], dwave.preprocessing.ScaleComposite)

    def test_no_warning_on_package_import(self):
        # A new process: this one has already imported the package
        subprocess.run([sys.executable, '-W', 'error:dwave.preprocessing:DeprecationWarning',
                        '-c', 'import dwave.preprocessing'], check=True)

    def test_pickles_naming_cypresolve(self):
        # Protocol 0 pickles that name
        # dwave.preprocessing.presolve.cypresolve as the enums' module
        module = b'cdwave.preprocessing.presolve.cypresolve\n'
        pickles = [
            (module + b'Feasibility\np0\n(I0\ntp1\nRp2\n.',
             dimod.presolve.Feasibility.Infeasible),
            (module + b'TechniqueFlags\np0\n(I2\ntp1\nRp2\n.',
             dimod.presolve.TechniqueFlags.RemoveSmallBiases),
        ]

        for pickled, member in pickles:
            with self.subTest(member=member):
                with self.assertWarns(DeprecationWarning):
                    self.assertIs(pickle.loads(pickled), member)

    def test_presolver(self):
        cqm = dimod.ConstrainedQuadraticModel()
        i = dimod.Integer('i', lower_bound=-5, upper_bound=5)
        j = dimod.Integer('j', lower_bound=5, upper_bound=10)
        cqm.set_objective(i + j)
        cqm.add_constraint(j <= 5)  # fixes j

        with self.assertWarns(DeprecationWarning):
            presolver = dwave.preprocessing.Presolver(cqm)
        self.assertTrue(presolver.apply())
        self.assertEqual(presolver.detach_model().num_variables(), 1)

    def test_roof_duality(self):
        bqm = dimod.BinaryQuadraticModel.from_ising({'a': 1.0}, {})
        with self.assertWarns(DeprecationWarning):
            result = dwave.preprocessing.roof_duality(bqm)
        self.assertEqual(result, (-1.0, {'a': -1}))
