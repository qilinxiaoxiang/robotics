"""Fail if any two label leaders cross or a leader passes within 10 px of another label's anchor dot."""
import re, sys
from shapely.geometry import LineString, Point
h = open(sys.argv[1]).read()
L = [tuple(map(float, m)) for m in re.findall(r'<line class="leader" x1="([\d.]+)" y1="([\d.]+)" x2="([\d.]+)" y2="([\d.]+)"', h)]
S = [LineString([(a, b), (c, d)]) for a, b, c, d in L]; bad = 0
for i in range(len(S)):
    for j in range(i + 1, len(S)):
        if S[i].crosses(S[j]): print('cross', L[i], L[j]); bad += 1
    for j in range(len(S)):
        if j != i and S[j].distance(Point(L[i][0], L[i][1])) < 10: print('dot near', L[i][:2], L[j]); bad += 1
print(f'{len(L)} leaders, {bad} problems'); sys.exit(1 if bad else 0)
