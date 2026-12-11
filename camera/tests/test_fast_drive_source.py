"""Check the clamp-only change and reject an unexpected source."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from prepare_fast_drive import modify,OLD,NEW
def run():
    source='before\n'+OLD+'\nafter'
    assert modify(source)=='before\n'+NEW+'\nafter'
    for bad in ('no clamp',OLD+OLD):
        try:modify(bad)
        except ValueError:pass
        else:raise AssertionError('invalid source accepted')
    print('experimental drive clamp isolation PASS')
if __name__=='__main__':run()
