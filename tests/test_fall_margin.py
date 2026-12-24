"""Is the fall detection too sensitive? Pushes with the detection off: how far robots that saved themselves tilted, and what each rule would have done.
  python tests/test_fall_margin.py build/a"""
import pathlib, subprocess, sys
R0 = pathlib.Path(__file__).resolve().parent.parent; sys.path[:0] = [str(R0), str(R0 / 'tests')]
import numpy as np, test_wsadqe as W
from nao.scenario import velocity
from concurrent.futures import ProcessPoolExecutor
B = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else 'build/webots').resolve(); D = str(B / 'nofall/policy.dll')
def job(a):
    m,k,J,th,s=a; W.KEYS=[(0,(0,0,0)),(3,tuple(velocity(k))),(8,(0,0,0)),(12,(0,0,0))]; W.PUSH=[(5+.17*s,J,th)]; r=W.run((D,m,'wsadqe',0,0,s)); h=r[5]; I=W.I
    A=np.radians(h[:,[I['roll'],I['pitch']]]); w=np.radians(h[:,[I['gx'],I['gy']]]); ok=r[4] is None and h[-1,0]>11.9 and np.abs(A[-100:]).max()<.35
    return ok,h[:,0],A,w
def rule(A,w,lim,lo,pred,T): return ((np.abs(A)>lim)|((np.abs(A)>lo)&(A*w>0)&(np.abs(A+T*w)>pred))).any(1)
if __name__=='__main__':
    (B / 'nofall').mkdir(exist_ok=True); c = (B / 'nao_policy.c').read_text(); a = 'API int nao_fallen(const float *raw) {'; assert a in c
    (B / 'nofall/nao_policy.c').write_text(c.replace(a, a + ' if (1) return fabsf(raw[6]) > 1.3f || fabsf(raw[7]) > 1.3f;')); (B / 'nofall/policy_weights.h').write_text((B / 'policy_weights.h').read_text())
    subprocess.check_call([sys.executable, '-m', 'ziglang', 'cc', '-O3', '-std=gnu99', '-shared', str(B / 'nofall/nao_policy.c'), '-o', D])
    J=[(m,k,j,t,s) for m in ('full','resonance') for k in ('','W','S','WE') for j in (2.5,3.,3.5,4.) for t in np.arange(8)*np.pi/4 for s in range(3)]
    with ProcessPoolExecutor(12) as ex: R=list(ex.map(job,J,chunksize=8))
    S=[x for x in R if x[0]]; F=[x for x in R if not x[0]]; print('runs',len(R),'saved',len(S),'fell',len(F)); pk=np.degrees([np.abs(x[2]).max() for x in S]); print('largest tilt of the robots that saved themselves [deg]: p50 %.0f p95 %.0f p99 %.0f max %.0f'%(*np.percentile(pk,[50,95,99]),pk.max()))
    for n,q in {'old 45/11/50 0.1s':(.785,.2,.873,.1),'now 50/25/60 0.1s':(.873,.436,1.047,.1),'55/30/65 0.1s':(.96,.524,1.134,.1),'60/35/70 0.1s':(1.047,.61,1.22,.1),'60 only':(1.047,9,9,0)}.items():
        fa=sum(rule(x[2],x[3],*q).any() for x in S); t=[]
        for x in F:
            z=rule(x[2],x[3],*q); g=np.abs(x[2]).max(1)>np.radians(75)
            if z.any() and g.any(): t.append(x[1][g.argmax()]-x[1][z.argmax()])
        print('  rule %-18s false alarms %d of %d saved | detected before 75 deg by: median %.0f ms, shortest %.0f ms'%(n,fa,len(S),1000*np.median(t),1000*min(t)))
