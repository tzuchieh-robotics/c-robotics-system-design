import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv("pf_log.csv")
L = df[df.kind == "L"]
T = df[df.kind == "T"]
P = df[df.kind == "P"]

for k in sorted(P.step.unique()):
    plt.cla()
    p = P[P.step == k]
    t = T[T.step <= k]
    plt.scatter(p.x, p.y, s=8, alpha=0.5, zorder=3, label="particles")
    plt.scatter(L.x, L.y, marker="*", s=150, label="landmarks")
    plt.plot(t.x, t.y, "k-", label="true path")
    plt.plot(p.x.mean(), p.y.mean(), "rx", ms=10, mew=2, label="estimate")
    plt.xlim(0, 10)
    plt.ylim(0, 10)
    plt.gca().set_aspect("equal")
    plt.title(f"step {k}")
    plt.legend(loc="upper right")
    plt.pause(0.05)

plt.show()
