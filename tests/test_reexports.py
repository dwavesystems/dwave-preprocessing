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
import unittest

import dimod
import dimod.presolve.cypresolve
import dimod.presolve.lower_bounds

import dwave.preprocessing
import dwave.preprocessing.lower_bounds
import dwave.preprocessing.presolve.cypresolve


class TestReExports(unittest.TestCase):
    def test_names(self):
        for module in [dwave.preprocessing, dwave.preprocessing.presolve]:
            for name in ['Feasibility', 'InvalidModelError', 'Presolver', 'TechniqueFlags']:
                with self.subTest(module=module.__name__, name=name):
                    self.assertIs(getattr(module, name), getattr(dimod.presolve, name))

        for module in [dwave.preprocessing, dwave.preprocessing.lower_bounds]:
            with self.subTest(module=module.__name__, name='roof_duality'):
                self.assertIs(module.roof_duality, dimod.presolve.lower_bounds.roof_duality)

        module = dwave.preprocessing.presolve.cypresolve
        for name in ['cyPresolver', 'Feasibility', 'TechniqueFlags']:
            with self.subTest(module=module.__name__, name=name):
                self.assertIs(getattr(module, name), getattr(dimod.presolve.cypresolve, name))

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
                self.assertIs(pickle.loads(pickled), member)

    def test_presolver(self):
        cqm = dimod.ConstrainedQuadraticModel()
        i = dimod.Integer('i', lower_bound=-5, upper_bound=5)
        j = dimod.Integer('j', lower_bound=5, upper_bound=10)
        cqm.set_objective(i + j)
        cqm.add_constraint(j <= 5)  # fixes j

        presolver = dwave.preprocessing.Presolver(cqm)
        self.assertTrue(presolver.apply())
        self.assertEqual(presolver.detach_model().num_variables(), 1)

    def test_roof_duality(self):
        bqm = dimod.BinaryQuadraticModel.from_ising({'a': 1.0}, {})
        self.assertEqual(dwave.preprocessing.roof_duality(bqm), (-1.0, {'a': -1}))
