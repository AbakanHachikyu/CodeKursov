import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import math
import random
from datetime import datetime


class TargetTrajectory:
    @staticmethod
    def straight(t, v, x0, y0, phi):
        return x0 + v * t * math.cos(phi), y0 + v * t * math.sin(phi)

    @staticmethod
    def circular(t, v, x0, y0, radius, omega=None):
        if omega is None: omega = v / radius if radius != 0 else 0
        return x0 + radius * math.cos(omega * t), y0 + radius * math.sin(omega * t)

    @staticmethod
    def random_maneuvers(t, v, x0, y0, history, dt, last_phi, change_interval):
        phi = last_phi
        if len(history) > 0 and len(history) % int(change_interval / dt) == 0:
            phi += random.uniform(-0.5, 0.5)
        return x0 + v * t * math.cos(phi), y0 + v * t * math.sin(phi), phi

    @staticmethod
    def jerks(t, v, x0, y0, history, dt, last_phi, jerk_interval):
        phi = last_phi
        if len(history) > 0 and len(history) % int(jerk_interval / dt) == 0:
            phi += math.pi / 2 * random.choice([-1, 1])
        return x0 + v * t * math.cos(phi), y0 + v * t * math.sin(phi), phi