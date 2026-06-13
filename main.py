import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import math
import random
from datetime import datetime

from app import PursuitApp # импорт модуля интерфейса 


def close_app():
    if messagebox.askyesno("Выход", "Вы действительно хотите выйти?"):
        root.destroy()

if __name__ == "__main__":
    root = tk.Tk()
    app = PursuitApp(root)

    # root.bind('<Escape>', close_app)
    # Принудительно вызываем destroy() при закрытии окна
    root.protocol("WM_DELETE_WINDOW", close_app) 

    root.mainloop()