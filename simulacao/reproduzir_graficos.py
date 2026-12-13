"""Reproduz a resposta ao degrau e o lugar das raízes do modelo ideal."""
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from scipy import signal
from scipy.optimize import linear_sum_assignment

OUT = Path(__file__).resolve().parents[1] / "assets"
OUT.mkdir(exist_ok=True)
m, l, g = 0.0085, 0.29, 9.81
J, q = m*l*l, m*g*l
K, z = 0.015601, 5.9888
kp, ki, kd = K*z, 1.5*K*z*z, K
num = [kd, kp, ki]
den = [J, kd, kp-q, ki]
poles = np.roots(den)
zeros = np.roots(num)
t = np.linspace(0, 12, 120001)
t, y = signal.step((num, den), T=t)
i = np.argmax(y)
outside = np.flatnonzero(abs(y-1) > 0.02)
ts = t[outside[-1]+1] if len(outside) and outside[-1] < len(t)-1 else np.nan
print("Ganhos PID:", kp, ki, kd)
print("Polos fechados:", poles, "Zeros:", zeros)
print(f"Pico={y[i]:.6f}; tp={t[i]:.4f}s; Mp={(y[i]-1)*100:.4f}%; Ts={ts:.4f}s")

bg, ink, purple, gold = "#f7f4fa", "#302b3b", "#7952a3", "#a77d38"
plt.rcParams.update({"font.family":"DejaVu Sans", "font.size":11, "axes.labelcolor":ink,
                     "text.color":ink, "xtick.color":ink, "ytick.color":ink,
                     "axes.edgecolor":"#c9bfd5", "axes.titleweight":"bold"})
def finish(fig, name):
    fig.savefig(OUT/name, dpi=160, facecolor=bg, bbox_inches="tight", pad_inches=.2)
    plt.close(fig)

fig, ax = plt.subplots(figsize=(9,4.35), facecolor=bg)
fig.subplots_adjust(top=.83, left=.10, right=.97, bottom=.15)
fig.text(.10,.93,"Resposta ao degrau normalizado",fontsize=18,weight="bold")
fig.text(.10,.875,"Função de transferência completa de malha fechada • modelo ideal",fontsize=10)
ax.axhspan(.98,1.02, color="#cdbadf", alpha=.55, label="Faixa de ±2%")
ax.axhline(1,color="#6f687a",ls="--",lw=1)
ax.plot(t,y,color=purple,lw=2.2,label="Resposta teórica")
ax.scatter(t[i],y[i],color=gold,zorder=5)
ax.annotate(f"Sobressinal: {(y[i]-1)*100:.2f}%".replace(".",","),xy=(t[i],y[i]),xytext=(.72,1.49),
            arrowprops={"arrowstyle":"-","color":gold},color="#805c25",fontsize=10)
ax.axvline(ts,color=gold,ls=":",lw=1.8)
ax.text(ts+.1,.37,f"Acomodação: {ts:.2f} s".replace(".",","),color="#805c25",fontsize=10)
ax.set(xlim=(0,6),ylim=(0,1.65),xlabel="Tempo (s)",ylabel="Resposta normalizada")
ax.grid(alpha=.18); ax.legend(loc="lower right",frameon=False)
finish(fig,"resposta_degrau.png")

gains = np.r_[0,np.geomspace(1e-7,2,2500)]
branches = np.empty((len(gains),3),complex)
branches[0] = np.roots([J,0,-q,0])
for n,k in enumerate(gains[1:],1):
    r=np.roots([J,k,k*z-q,1.5*k*z*z])
    rows,cols=linear_sum_assignment(abs(branches[n-1,:,None]-r[None,:]))
    branches[n,rows]=r[cols]
fig,ax=plt.subplots(figsize=(9,4.7),facecolor=bg)
fig.subplots_adjust(top=.81,left=.11,right=.97,bottom=.14)
fig.text(.11,.93,"Lugar geométrico das raízes",fontsize=18,weight="bold")
fig.text(.11,.875,"Variação de K com z fixo • destaque para a sintonia utilizada",fontsize=10)
for n in range(3):
    ax.plot(branches[:,n].real,branches[:,n].imag,color=purple,lw=1.8,label="LGR" if n==0 else None)
ax.scatter(branches[0].real,branches[0].imag,marker="x",s=75,color=ink,label="Polos em malha aberta",zorder=3)
ax.scatter(zeros.real,zeros.imag,facecolors="none",edgecolors=purple,s=75,lw=1.8,label="Zeros do PID",zorder=4)
ax.scatter(poles.real,poles.imag,color=gold,marker="D",s=52,label="Polos na sintonia adotada",zorder=5)
ax.axvline(0,color="#77717d",lw=1,ls="--"); ax.axhline(0,color="#77717d",lw=.8)
ax.set(xlim=(-25,8),ylim=(-11,11),xlabel="Eixo real (s⁻¹)",ylabel="Eixo imaginário (rad/s)")
ax.grid(alpha=.18); ax.legend(loc="upper left",fontsize=9,frameon=False)
finish(fig,"lugar_raizes.png")
