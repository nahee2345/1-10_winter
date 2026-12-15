"""Check the clamp-only change and reject an unexpected source."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from prepare_fast_drive import modify,OLD,NEW,clamp_for
def run():
    source='before\n'+OLD+'\nafter'
    assert modify(source)=='before\n'+NEW+'\nafter'
    assert modify(source,6)=='before\n'+NEW+'\nafter'
    assert modify(source,8)=='before\nstd::clamp(msg.linear().x(),-8./3.6,8./3.6)\nafter'
    assert modify(source,10)=='before\nstd::clamp(msg.linear().x(),-10./3.6,10./3.6)\nafter'
    assert modify(source,11)=='before\nstd::clamp(msg.linear().x(),-11./3.6,11./3.6)\nafter'
    for speed in (3,7,9,12):
        try:clamp_for(speed)
        except ValueError:pass
        else:raise AssertionError('unsupported speed accepted')
    for bad in ('no clamp',OLD+OLD):
        try:modify(bad)
        except ValueError:pass
        else:raise AssertionError('invalid source accepted')
    print('experimental drive clamp isolation PASS')
if __name__=='__main__':run()
