# Makes the duck voice samples offline: espeak-ng speech, then higher, nasal and raspy.  Usage: python make_duck_voice.py <folder>
import ctypes,ctypes.util,glob,numpy as np,wave,sys
lib=next(iter(glob.glob('/usr/lib/*/libespeak-ng.so*')),None) or ctypes.util.find_library('espeak-ng')
print('lib',lib); e=ctypes.CDLL(lib)
sr=e.espeak_Initialize(2,500,None,0); print('rate',sr)
buf=[]
CB=ctypes.CFUNCTYPE(ctypes.c_int,ctypes.POINTER(ctypes.c_short),ctypes.c_int,ctypes.c_void_p)
def cb(w,n,ev):
    if w and n>0: buf.append(np.ctypeslib.as_array(w,(n,)).copy())
    return 0
cb=CB(cb); e.espeak_SetSynthCallback(cb)
def say(t,speed=150,pitch=55,rng=70):
    buf.clear(); e.espeak_SetVoiceByName(b'en-us'); e.espeak_SetParameter(1,speed,0); e.espeak_SetParameter(3,pitch,0); e.espeak_SetParameter(4,rng,0)
    b=t.encode(); e.espeak_Synth(b,len(b)+1,0,0,0,1,None,None); e.espeak_Synchronize(); return np.concatenate(buf).astype(float)/32768
def faster(x,k): return np.interp(np.arange(0,len(x)-1,k),np.arange(len(x)),x)          # higher and shorter
def band(x,lo,hi):
    F=np.fft.rfft(x); f=np.fft.rfftfreq(len(x),1/sr); return np.fft.irfft(F*np.exp(-np.maximum(0,lo-f)/120-np.maximum(0,f-hi)/500),len(x))
def nasal(x):
    F=np.fft.rfft(x); f=np.fft.rfftfreq(len(x),1/sr); g=.35+1.6*np.exp(-((f-1150)/300)**2)+1.1*np.exp(-((f-2500)/450)**2); return np.fft.irfft(F*g,len(x))
def rasp(x,hz,d):
    t=np.arange(len(x))/sr; ph=np.cumsum(hz*(1+.15*np.sin(2*np.pi*6*t)))/sr; return x*(1-d+d*(2*np.abs(ph%1-.5))**.7*1.6)
def quack(dur=.2,f0=230):
    n=int(dur*sr); t=np.arange(n)/sr; f=f0*(1.15-.4*t/dur); ph=np.cumsum(f)/sr
    s=2*(ph%1)-1; s=np.tanh(3*nasal(s)); return s*np.minimum(1,t/.012)*np.minimum(1,(dur-t)/.07)*.6
norm=lambda x:x/np.abs(x).max()*.85
gap=np.zeros(int(.09*sr)); T="Quack! Hello, I am your little duck. Do you want to see me dance?"
a=faster(say(T,125,60,80),1.35)
raw={'1_cute':norm(nasal(a)*.5+a*.5),
     '2_ducky':norm(np.tanh(2.2*rasp(nasal(faster(say(T,120,50,90),1.3)),62,.55))),
     '3_very_ducky':norm(np.tanh(4*rasp(band(nasal(faster(say(T,115,45,99),1.25)),500,3600),85,.85)))}
for k,x in raw.items():
    q=quack(); x=np.concatenate([q,gap,quack(.16,250),gap,gap,x,gap,quack(.24,210),gap]); x=norm(x)
    w=wave.open(f'{sys.argv[1]}/duck_{k}.wav','wb'); w.setparams((1,2,sr,0,'NONE','')); w.writeframes((x*32767).astype('<i2').tobytes()); w.close(); print(k,round(len(x)/sr,1),'s rms',round(float(np.sqrt((x**2).mean())),2))
