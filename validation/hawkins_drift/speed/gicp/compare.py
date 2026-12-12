"""Compare all recorded jobs, correspondences, KISS proposals, fits and retained poses."""
from pathlib import Path
import sys
folder=Path(__file__).resolve().parent
def compare(a,b):
    def parts(label):return (folder/(label+'.txt')).read_text().split()
    one,two=parts(a),parts(b)
    assert len(one)==len(two)>0
    maximum=0
    for x,y in zip(one,two):
        if x!=y:
            assert not (x.isdigit() or y.isdigit()),(x,y)
            diff=abs(float(x)-float(y))
            assert diff<1.e-8,(x,y)
            maximum=max(maximum,diff)
    print(a,b,'PASS',len(one),'tokens, maximum absolute difference',maximum)
if __name__=='__main__':
    for name in sys.argv[1:]:compare('old',name)
