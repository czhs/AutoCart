import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
# END_EFFECTOR so100: the chain generator / kinematics (autocart_so100, pure Python) - source tree when not installed
_SO = os.path.join(os.path.dirname(os.path.dirname(HERE)), 'autocart_so100')
if os.path.isdir(_SO):
    sys.path.append(_SO)
