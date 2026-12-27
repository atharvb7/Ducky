# Clearer versions of voice 3 "very ducky".  Usage: python make_duck_voice_clear.py <folder>
# Crackling came from hard clipping and a rasp that chopped the sound; here nothing is clipped and the rasp is a smooth wobble.
import sys,re,numpy as np,wave
src=open(__file__.replace('_clear','')).read(); exec(src[:src.index('norm=lambda')])        # speech, faster, band, nasal, quack
norm=lambda x:x/np.abs(x).max()*.8
T="Quack! Hello, I am your little duck. Do you want to see me dance?"
def wobble(x,hz,d):                                        # smooth rasp: never closes completely
    t=np.arange(len(x))/sr; return x*(1-d/2+d/2*np.sin(2*np.pi*np.cumsum(hz*(1+.08*np.sin(2*np.pi*5*t)))/sr))
def level(x,ms=25,amt=.45):                                # evens out loud and quiet parts slowly, instead of clipping
    n=int(sr*ms/1000); e=np.sqrt(np.convolve(x**2,np.hanning(n)/np.hanning(n).sum(),'same'))+.02*np.abs(x).max(); return x*(e/e.max())**-amt
def duckthroat(x,f0=250,shift=1.12,order=22):              # keeps the mouth shapes of the speech, swaps the human voice for a duck's buzz
    n=int(.03*sr); h=n//4; w=np.hanning(n); x=np.append(x[0],x[1:]-.9*x[:-1]); out=np.zeros(len(x)+n); rng=np.random.default_rng(1); f=np.fft.rfftfreq(n,1/sr)
    t=np.arange(len(x)+n)/sr; glide=f0*(1+.10*np.sin(2*np.pi*1.7*t)+.03*np.sin(2*np.pi*6*t)); ph=np.cumsum(glide)/sr
    buzz=sum(np.sin(2*np.pi*k*ph)/k**.5 for k in range(1,28)); noise=rng.normal(size=len(buzz))*2.2
    for i in range(0,len(x)-n,h):
        s=x[i:i+n]*w; p=np.abs(np.fft.rfft(s)); c=np.fft.irfft(np.log(p+1e-4)); c[order:-order]=0; env=np.exp(np.fft.rfft(c).real); env=np.interp(f/shift,f,env)
        zc=np.mean(np.abs(np.diff(np.sign(s)))>0); u=np.clip((zc-.18)/.12,0,1)                                              # s, t, sh stay noisy: that is what makes words clear
        e=(buzz[i:i+n]*(1-u)+noise[i:i+n]*u)*w; E=np.fft.rfft(e); out[i:i+n]+=np.fft.irfft(E*env,n)*w
    return out[:len(x)]
a=faster(say(T,112,50,95),1.22)
new={'3a_clear':level(nasal(wobble(a,70,.45))*.6+a*.4), '3b_duck_throat':level(band(duckthroat(a),250,6500),25,.3)}
old=np.tanh(4*rasp(band(nasal(faster(say(T,115,45,99),1.25)),500,3600),85,.85)) if len(sys.argv)>2 else None
def bands(x,m=300):
    n=512; F=np.abs(np.array([np.fft.rfft(x[int(i):int(i)+n]*np.hanning(n)) for i in np.linspace(0,len(x)-n,m)])); f=np.fft.rfftfreq(n,1/sr); e=[200,400,700,1100,1700,2500,3600,5000,7500]
    return np.log(np.array([F[:,(f>=lo)&(f<hi)].sum(1) for lo,hi in zip(e,e[1:])])+1e-2*F.max())
ref=bands(norm(a)); clear=lambda x:np.mean([np.corrcoef(p,q)[0,1] for p,q in zip(ref,bands(norm(x)))])
flat=lambda x:100*np.mean(np.abs(x)>.9*np.abs(x).max())
if old is not None: print('old voice 3: clarity %.2f, clipped %.1f%%'%(clear(old),flat(old)))
g=np.zeros(int(.1*sr))
for k,x in new.items():
    print(k,': clarity %.2f, clipped %.1f%%'%(clear(x),flat(x)))
    x=norm(x); q=np.concatenate([norm(quack(.2,235))*.7,g,norm(quack(.16,255))*.7,g,g]); x=np.concatenate([q,x,g,norm(quack(.24,215))*.7,g])
    w=wave.open(f'{sys.argv[1]}/duck_{k}.wav','wb'); w.setparams((1,2,sr,0,'NONE','')); w.writeframes((x*32767).astype('<i2').tobytes()); w.close()
