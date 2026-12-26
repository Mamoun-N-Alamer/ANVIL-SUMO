import math, pathlib, sys, unittest
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]/"scripts"))
from strategy import choose_command, IR_NAMES, EDGE_NAMES
class TestStrategy(unittest.TestCase):
    def setUp(self):
        self.ir = dict.fromkeys(IR_NAMES, math.inf)
        self.edge = dict.fromkeys(EDGE_NAMES, False)
    def test_search(self): self.assertEqual(choose_command(self.ir,self.edge)[2],"SEARCH")
    def test_forward(self):
        self.ir["front"] = .3
        self.assertGreater(choose_command(self.ir,self.edge)[0],0)
        self.assertEqual(choose_command(self.ir,self.edge)[2],"PUSH")
    def test_left_align(self):
        self.ir["left"] = .3
        self.assertGreater(choose_command(self.ir,self.edge)[1],0)
    def test_right_align(self):
        self.ir["right"] = .3
        self.assertLess(choose_command(self.ir,self.edge)[1],0)
    def test_front_edge_before_opponent(self):
        self.ir["front"] = .1
        self.edge["front_left"] = True
        self.assertLess(choose_command(self.ir,self.edge)[0],0)
    def test_rear_edge(self):
        self.edge["rear_right"] = True
        self.assertGreater(choose_command(self.ir,self.edge)[0],0)
    def test_both_edges(self):
        self.edge["front_left"]=self.edge["rear_right"]=True
        self.assertEqual(choose_command(self.ir,self.edge)[:2],(0.,0.))
    def test_missing(self):
        self.ir.pop("left")
        self.assertEqual(choose_command(self.ir,self.edge)[:2],(0.,0.))
    def test_invalid(self):
        self.ir["left"]=math.nan
        self.assertEqual(choose_command(self.ir,self.edge)[:2],(0.,0.))
if __name__=="__main__": unittest.main()
