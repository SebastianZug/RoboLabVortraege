"""Erzeugt die gemeinsamen Assets (CSV, Einzelbilder, MP4) der PID-Sprungantwort."""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FFMpegWriter

OUT = Path(__file__).parent
DT, T_END = 0.05, 10.0
T1, T2 = 1.0, 0.5  # PT2-Strecke

CONTROLLERS = {
    "y_p":   dict(kp=2.0, ki=0.0, kd=0.0, label="P"),
    "y_pi":  dict(kp=2.0, ki=2.0, kd=0.0, label="PI"),
    "y_pid": dict(kp=3.0, ki=2.0, kd=0.8, label="PID"),
}
COLORS = {"y_p": "#b0b0b0", "y_pi": "#e07b39", "y_pid": "#0069b4"}  # PID in TUBAF-Blau


def simulate(kp, ki, kd, **_):
    n = int(round(T_END / DT)) + 1
    x1 = x2 = integ = 0.0
    e_prev = 1.0
    y = np.zeros(n)
    for k in range(1, n):
        e = 1.0 - x2
        integ += e * DT
        u = kp * e + ki * integ + kd * (e - e_prev) / DT
        e_prev = e
        # Euler: zwei PT1-Glieder in Reihe
        x1 += DT * (u - x1) / T1
        x2 += DT * (x1 - x2) / T2
        y[k] = x2
    return y


def main():
    t = np.linspace(0, T_END, int(round(T_END / DT)) + 1)
    ys = {k: simulate(**c) for k, c in CONTROLLERS.items()}

    np.savetxt(OUT / "pid_step.csv", np.column_stack([t, *ys.values()]),
               delimiter=",", header="t," + ",".join(ys), comments="", fmt="%.4f")

    fig, ax = plt.subplots(figsize=(6.4, 3.6), dpi=150)
    lines = {}
    ax.axhline(1.0, color="black", lw=0.8, ls="--")
    for k, c in CONTROLLERS.items():
        lines[k], = ax.plot([], [], color=COLORS[k], lw=2.2, label=c["label"])
    ax.set(xlim=(0, T_END), ylim=(0, 1.5), xlabel="Zeit t in s", ylabel="Regelgröße y(t)",
           title="Sprungantwort einer PT2-Strecke")
    ax.legend(loc="lower right")
    fig.tight_layout()

    def draw(i):
        for k, line in lines.items():
            line.set_data(t[:i + 1], ys[k][:i + 1])

    frames_dir = OUT / "frames"
    frames_dir.mkdir(exist_ok=True)
    for old in frames_dir.glob("step_*.png"):
        old.unlink()
    idx = np.linspace(0, len(t) - 1, 30).astype(int)
    for j, i in enumerate(idx):
        draw(i)
        fig.savefig(frames_dir / f"step_{j:03d}.png")

    writer = FFMpegWriter(fps=25, codec="libx264", extra_args=["-pix_fmt", "yuv420p"])
    with writer.saving(fig, OUT / "pid_step.mp4", dpi=150):
        for i in range(0, len(t), 1):
            draw(i)
            writer.grab_frame()
        for _ in range(25):  # Endbild 1 s halten
            writer.grab_frame()

    fig.savefig(OUT / "pid_step.png")
    for k, y in ys.items():
        print(f"{k}: max={y.max():.3f} end={y[-1]:.3f}")


if __name__ == "__main__":
    main()
