import unittest
from dataclasses import replace
import numpy as np
from iit_mandi_navigation import Config, LocalTerrain


class HeadingConstraints(unittest.TestCase):
    def test_diagonal_traverse_and_rejected_boundaries(self):
        axis = np.linspace(-16.,16.,161)
        x,y = np.meshgrid(axis,axis)
        cloud = np.column_stack([x.ravel(),y.ravel(),.65*x.ravel()])
        config = replace(Config(),recovery=True,heading_aware=True)
        terrain = LocalTerrain(cloud,cloud,np.ones(len(cloud),bool),np.zeros(3),config)
        # Straight uphill/downhill exceeds pitch, cross-slope exceeds roll.
        self.assertTrue(np.all(terrain.margins(np.zeros((3,2)),[0,np.pi,np.pi/2]) < 0))
        # Both body-axis limits are met when traversing diagonally.
        self.assertTrue(np.all(terrain.margins(np.zeros((2,2)),[np.pi/4,5*np.pi/4]) > 0))
        self.assertLess(terrain.margins([0,0])[0],0)
        self.assertLess(terrain.margins([30,30],np.pi/4)[0],0)


if __name__ == "__main__":
    unittest.main()
