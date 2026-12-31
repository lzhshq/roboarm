"""Compare only with the read-only design baseline; never feed it to fitting."""
import json
import os
from pathlib import Path
root=Path(__file__).resolve().parents[1]
a=json.loads((root/'browser-check/src/identification/offline.json').read_text())['results']
evidence=Path(os.environ.get('EVIDENCE_DIR',root/'evidence/统一平台'))
b=json.loads((evidence/'validate.json').read_text())['result']['scores']
index={(r['trajectory'],r['scope'],r['joint']):r for r in b}
maxima=[0.,0.]
for i,t in enumerate(['v1_slow','v2_fast_signed_scale','v3_reverse','held_out_pooled']):
 for k,s in enumerate(['rollout','same_state_sliding','same_state_low_sliding']):
  for j,axis in enumerate([f'J{x+1}' for x in range(7)]+['all']):
   n,x,y,_=a[i][k][j];r=index[t,s,axis];assert n==r['samples']
   for z,(actual,expected) in enumerate(zip([r['linear_rmse_nm'],r['two_step_rmse_nm']],[x,y])):
    maxima[z]=max(maxima[z],abs(actual-expected))
assert max(maxima)<1e-6,maxima
result={'rows':len(b),'max_rmse_diff_nm':maxima,'tolerance_nm':1e-6,'passed':True}
(evidence/'baseline-comparison.json').write_text(json.dumps(result,indent=2))
print(result)
