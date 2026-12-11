import unittest
from types import SimpleNamespace as NS
import numpy as np
from dataclasses import replace
from iit_mandi_navigation import ARENA_SCALE, Config, LocalTerrain, to_world, Navigator
from mentorpi_shadow import depth_xyz, fresh_pair, laser_xyz, prepare_inputs


class SensorTests(unittest.TestCase):
    def test_pair_age_includes_older_sensor_and_planning_time(self):
        stamps = (1_000_000_000, 1_080_000_000)
        self.assertTrue(fresh_pair(stamps, 1_500_000_000, .5))
        self.assertFalse(fresh_pair(stamps, 1_500_000_001, .5))
        self.assertFalse(fresh_pair(stamps, 1_079_999_999, .5))

    def test_padded_big_endian_cloud(self):
        buf=bytearray(80)
        pts=np.ndarray((2,2,3),dtype=">f4",buffer=buf,strides=(40,16,4))
        pts[:]=[[[1,2,3],[2,4,6]],[[1,np.nan,2],[7,8,9]]]
        msg=NS(fields=[NS(name=n,count=1,datatype=7,offset=i*4) for i,n in enumerate("xyz")],
               height=2,width=2,is_bigendian=True,point_step=16,row_step=40,data=buf)
        np.testing.assert_allclose(depth_xyz(msg,1),[[1,2,3],[2,4,6],[7,8,9]])

    def test_laser_and_coordinate_frames(self):
        msg=NS(ranges=[np.inf,1.,np.nan,.05,2.],range_min=.1,range_max=2.,angle_min=0.,angle_increment=np.pi/2)
        hits=laser_xyz(msg)
        np.testing.assert_allclose(hits,[[0,1,0],[2,0,0]],atol=1e-12)
        optical=np.array([[0,0,1],[-1,0,0],[0,-1,0]])
        camera=(optical,np.array([1,2,.2]));body=(np.eye(3),np.array([1,2,0]))
        xyz,sensor,state,obs=prepare_inputs(np.array([[0,0,1.]]),hits,camera,body,body)
        np.testing.assert_allclose(to_world(xyz,sensor)/ARENA_SCALE,[[2,2,.2]])
        np.testing.assert_allclose(obs/ARENA_SCALE,[[1,3],[3,2]],atol=1e-12)
        np.testing.assert_allclose(state,[30,60,0])

    def test_planar_hits_only_remove_support(self):
        axis=np.linspace(-14,14,141);x,y=np.meshgrid(axis,axis)
        xyz=np.c_[x.ravel(),y.ravel(),np.zeros(x.size)]
        c=replace(Config(),recovery=True,heading_aware=True)
        args=(xyz,xyz,np.ones(len(xyz),bool),np.zeros(3),c)
        open_field=LocalTerrain(*args);blocked=LocalTerrain(*args,obstacle_xy=np.array([[1.,0.]]))
        self.assertGreater(open_field.margins([0.,0.],0)[0],0)
        self.assertLess(blocked.margins([0.,0.],0)[0],0)
        sensor=np.array([0.,0.,2.,0.])
        nav=Navigator(np.array([15.,0.]),"adaptive",c)
        u,_=nav.act(to_world(xyz,-sensor),sensor,np.zeros(3),obstacle_xy=np.array([[1.,0.]]))
        self.assertEqual(u[0],0.)
