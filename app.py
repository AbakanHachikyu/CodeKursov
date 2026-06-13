import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import math
import random
from datetime import datetime

# импорт модуля метода преследования
from methods import PursuitMethods 

# импорт модуля траектории цели
from trajectory import TargetTrajectory 

class PursuitApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Система моделирования преследования")
        self.root.geometry("1200x800")
        self.root.minsize(900, 700)

        self.is_running = False
        self.sim_data = []
        self.history_c = []
        self.history_p = []
        self.sim_time = 0.0
        self.dt = 0.1
        self.after_id = None
        
        # инициализация стартовых координат ДО первого вызова _update_debug()
        self.cx0, self.cy0 = 0.0, 0.0 # 0, 0
        self.px0, self.py0 = 0.0, 0.0 # 50, 0
        
        self.start_dist = 50.0
        self.v_target = 10.0
        self.v_pursuer = 15.0
        self.capture_dist = 2.0

        self._build_ui()

        self.ax.set_xlim(-200, 250)
        self.ax.set_ylim(-200, 200)
        self.ax.set_aspect('equal', 'box')


        self._update_debug()

    # создание интерфейса
    def _build_ui(self):
        main_frame = ttk.Frame(self.root, padding=10)
        main_frame.pack(fill=tk.BOTH, expand=True)

        # Область настроек 
        settings_frame = ttk.LabelFrame(main_frame, text="Настройки", padding=10) 
        settings_frame.grid(row=0, column=0, padx=5, pady=5, sticky="nsew")

        # Область выбора траектории цели
        ttk.Label(settings_frame, text="Траектория цели:").grid(row=0, column=0, sticky="w", pady=2)
        self.cmb_target = ttk.Combobox(settings_frame, values=["Прямолинейная", "Циркуляционная", "Случайные маневры", "Рывки"], state="readonly")
        self.cmb_target.current(0)
        self.cmb_target.grid(row=0, column=1, sticky="we", pady=2)

        # Область выбора скорости цели
        self.v_target_var = tk.StringVar(value="10.0")
        ttk.Label(settings_frame, text="Скорость цели (м/с):").grid(row=1, column=0, sticky="w", pady=2)
        self.ent_v_target = ttk.Entry(settings_frame, textvariable=self.v_target_var)
        self.ent_v_target.grid(row=1, column=1, sticky="we", pady=2)

        # Область выбора метода преследования
        ttk.Label(settings_frame, text="Метод преследования:").grid(row=2, column=0, sticky="w", pady=2)
        self.cmb_method = ttk.Combobox(settings_frame, values=["Чистая погоня"], state="readonly")
        self.cmb_method.current(0)
        self.cmb_method.grid(row=2, column=1, sticky="we", pady=2)

        # Область установки начальной дистанции
        self.start_dist_var = tk.StringVar(value="50.0")
        ttk.Label(settings_frame, text="Начальная дистанция (м):").grid(row=3, column=0, sticky="w", pady=2)
        self.ent_start_dist = ttk.Entry(settings_frame, textvariable=self.start_dist_var)
        self.ent_start_dist.grid(row=3, column=1, sticky="we", pady=2)

        # Область настроек сохранения в файл
        self.save_file_var = tk.BooleanVar(value=False)
        self.chk_save = ttk.Checkbutton(settings_frame, text="Сохранять в файл", variable=self.save_file_var)
        self.chk_save.grid(row=4, column=0, columnspan=2, sticky="w", pady=5)

        # Область запуска преследования
        self.btn_start = ttk.Button(settings_frame, text="Запустить", command=self.start_simulation) 
        self.btn_start.grid(row=5, column=0, columnspan=2, sticky="we", pady=5)

        # Область прерывания преследования
        self.btn_interrupt = ttk.Button(settings_frame, text="⏹ Прервать", command=self.interrupt_simulation, state=tk.DISABLED)
        self.btn_interrupt.grid(row=6, column=0, columnspan=2, sticky="we", pady=5)

        # Область отображения происходящего преследования
        display_frame = ttk.LabelFrame(main_frame, text="Визуализация", padding=5) 
        display_frame.grid(row=0, column=1, padx=5, pady=5, sticky="nsew")

        self.fig, self.ax = plt.subplots(figsize=(6, 5))
        self.canvas = FigureCanvasTkAgg(self.fig, master=display_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.ax.set_xlabel("X, м")
        self.ax.set_ylabel("Y, м")
        self.ax.set_title("Траектории движения")
        self.ax.grid(True)
        self.ax.set_aspect('equal')

        # Область логирования происходящего преследования 
        debug_frame = ttk.LabelFrame(main_frame, text="Отладочная информация", padding=10) #📝
        debug_frame.grid(row=1, column=0, columnspan=2, padx=5, pady=5, sticky="nsew")

        self.debug_text = tk.Text(debug_frame, height=12, state=tk.DISABLED, font=("Consolas", 10))
        scrollbar = ttk.Scrollbar(debug_frame, command=self.debug_text.yview)
        self.debug_text.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.debug_text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        main_frame.columnconfigure(0, weight=1)
        main_frame.columnconfigure(1, weight=2)
        main_frame.rowconfigure(0, weight=3)
        main_frame.rowconfigure(1, weight=1)

    # Метод блокировки/разблокировки интерфейса при выполнении преследования
    def _toggle_ui(self, running):
        state = tk.DISABLED if running else tk.NORMAL
        for w in [self.cmb_target, self.ent_v_target, self.cmb_method, self.ent_start_dist, self.chk_save, self.btn_start]:
            w.configure(state=state)
            self.btn_interrupt.configure(state=tk.NORMAL if running else tk.DISABLED)

    # Метод обновления 
    def _update_debug(self, tx=None, ty=None, px=None, py=None, dist=None, t_est=None):
        self.debug_text.configure(state=tk.NORMAL)
        self.debug_text.delete(1.0, tk.END)
        
        v_c = float(self.v_target_var.get()) if self.v_target_var.get() else 0.0
        v_p = self.v_pursuer
        t_type = self.cmb_target.get()
        m_type = self.cmb_method.get()
        
        formulas = {
            "Прямолинейная": "Цель: x=x0+v·t·cos(φ), y=y0+v·t·sin(φ)\nПреследователь: Чистая погоня (вектор на цель)",
            "Циркуляционная": "Цель: x=x_c+R·cos(ωt), y=y_c+R·sin(ωt)\nПреследователь: Чистая погоня",
            "Случайные маневры": "Цель: φ меняется стохастически\nПреследователь: Чистая погоня",
            "Рывки": "Цель: φ=φ±90° через интервалы\nПреследователь: Чистая погоня"
        }
        
        info = f"Точка старта цели: ({self.cx0:.2f}, {self.cy0:.2f})\n" 
        info += f"Точка старта преследователя: ({self.px0:.2f}, {self.py0:.2f})\n" 
        info += f"Формулы:\n{formulas.get(t_type, formulas['Прямолинейная'])}\n\n" 
        
        if dist is not None:
            info += f"Текущая дистанция: {dist:.2f} м\n" 
            info += f"Текущее время: {self.sim_time:.1f} с\n" 
            info += f"Расчетное время до цели: {t_est if t_est else '∞'}\n" 
            info += f"Скорость цели: {v_c:.1f} м/с | Скорость преследователя: {v_p:.1f} м/с" 
        
        self.debug_text.insert(tk.END, info)
        self.debug_text.configure(state=tk.DISABLED)

    # Метод постоения графика
    def _plot(self):
        self.ax.clear()
        
        self.ax.grid(True, alpha=0.7)
        self.ax.set_xlabel("X, м", fontsize=10)
        self.ax.set_ylabel("Y, м", fontsize=10)
        self.ax.set_title("Траектории движения", fontsize=11, pad=10)
        #self.ax.set_aspect('equal', fontsize=10, pad=10)
        
        if self.history_c and self.history_p:
            all_x = [p[0] for p in self.history_c] + [p[0] for p in self.history_p]
            all_y = [p[1] for p in self.history_c] + [p[1] for p in self.history_p]

            min_x, max_x = min(all_x), max(all_x)
            min_y, max_y = min(all_y), max(all_y)

            padding_x = max((max_x - min_x)*0.1, 10)
            padding_y = max((max_y - min_y)*0.1, 10)

            self.ax.set_xlim(min_x - padding_x, max_x + padding_x)
            self.ax.set_ylim(min_y - padding_y, max_y + padding_y)

        else:
            self.ax.set_xlim(-100, 150)
            self.ax.set_ylim(-100, 100) 


        if self.history_c:
            cx, cy = zip(*self.history_c)
            self.ax.plot(cx, cy, '--r', label="Цель", linewidth=2, alpha=0.8)
            self.ax.plot(cx[-1], cy[-1], 'or', markersize=8, label='Старт цели' if len(cx)==1 else'')

        if self.history_p:
            px, py = zip(*self.history_p)
            self.ax.plot(px, py, '-b', label="Преследователь", linewidth=2.5, alpha=0.8)
            self.ax.plot(px[-1], py[-1], 'sb', markersize=8, label='Старт преслед.' if len(cx)==1 else'')
        
        self.ax.legend(loc='upper right', fontsize=9)
        self.ax.set_aspect('equal', 'box')
        self.fig.tight_layout()
        self.canvas.draw()
        self.canvas.flush_events()

    # Метод запуска погони для построения графика 
    def start_simulation(self):
        try:
            self.v_target = float(self.v_target_var.get())
            self.start_dist = float(self.start_dist_var.get())
            if self.v_target <= 0 or self.start_dist <= 0:
                raise ValueError("Скорость и дистанция должны быть > 0")
            
            self.v_pursuer = max(self.v_target * 1.2, 15.0)
            
            self.cx0, self.cy0 = 0.0, 0.0
            self.px0, self.py0 = 0.0, self.start_dist #self.start_dist

            #self.px0, self.py0 = self.start_dist, 0.0 # преследователь стартует справа и движится навстречу цели
            #self.px0, self.py0 = -self.start_dist, 0.0 # преследователь стартует слева от цели и движится за целью
            #self.px0, self.py0 = 0.0, self.start_dist # преследователь стартует сбоку от цели и движится на цель

            
            self.history_c = [(self.cx0, self.cy0)]
            self.history_p = [(self.px0, self.py0)]
            self.sim_data = []
            self.sim_time = 0.0
            self.is_running = True
            self.last_phi = 0.0
            self.rng_state = {"phi": 0, "next_change": random.uniform(2.0, 5.0)}
            
            self._toggle_ui(True)
            self._plot()
            self._update_debug()
            
            self.after_id = self.root.after(50, self._step)
            
        except Exception as e:
            messagebox.showerror("Ошибка ввода", f"Проверьте параметры:\n{e}")

    # Метод выбора типа движения цели 
    def _step(self):
        if not self.is_running:
            return
        try:
            self.sim_time += self.dt
            t = self.sim_time
            
            t_type = self.cmb_target.get()
            cx, cy = self.history_c[-1]
            if t_type == "Прямолинейная":
                cx, cy = TargetTrajectory.straight(t, self.v_target, self.cx0, self.cy0, 0)
            elif t_type == "Циркуляционная":
                cx, cy = TargetTrajectory.circular(t, self.v_target, self.cx0, self.cy0, self.start_dist)
            elif t_type == "Случайные маневры":
                cx, cy, self.last_phi = TargetTrajectory.random_maneuvers(t, self.v_target, self.cx0, self.cy0, self.history_c, self.dt, self.last_phi, self.rng_state["next_change"])
            elif t_type == "Рывки":
                cx, cy, self.last_phi = TargetTrajectory.jerks(t, self.v_target, self.cx0, self.cy0, self.history_c, self.dt, self.last_phi, self.rng_state["next_change"])
            self.history_c.append((cx, cy))
            
            px, py = self.history_p[-1]
            if self.cmb_method.get() == "Чистая погоня":
                px, py, dist = PursuitMethods.pure_pursuit(px, py, cx, cy, self.v_pursuer, self.dt)
            self.history_p.append((px, py))
            
            current_dist = math.hypot(cx - px, cy - py)
            
            # Расчетное время
            dx, dy = cx - px, cy - py
            los_angle = math.atan2(dy, dx)
            pursuer_angle = math.atan2(py - self.history_p[-2][1], px - self.history_p[-2][0]) if len(self.history_p) > 1 else los_angle
            closing_v = self.v_pursuer - self.v_target * math.cos(los_angle - pursuer_angle)
            t_est = f"{current_dist / max(0.1, closing_v):.1f} с" if closing_v > 0.1 else "∞ (Не догонит)"
            
            self.sim_data.append({
                "cx": cx, "cy": cy, "px": px, "py": py,
                "v_c": self.v_target, "v_p": self.v_pursuer,
                "t": self.sim_time, "d": current_dist
            })
            
            self._update_debug(cx, cy, px, py, current_dist, t_est)
            self._plot()
            
            if current_dist <= self.capture_dist:
                self.finish_simulation(success=True)
            else:
                self.after_id = self.root.after(50, self._step)
                
        except Exception as e:
            self.interrupt_simulation()
            messagebox.showerror("Ошибка симуляции", f"Прервано из-за ошибки:\n{e}")

    # Метод прерывания выполнения построения преследования цели
    def interrupt_simulation(self):
        self.is_running = False
        if self.after_id:
            self.root.after_cancel(self.after_id)
        self._toggle_ui(False)
        self._update_debug()
        self.ax.set_title("Преследование прервано пользователем")
        self.canvas.draw()


    # Метод завершения построения цели
    def finish_simulation(self, success=False):
        self.is_running = False
        if self.after_id:
            self.root.after_cancel(self.after_id)
        self._toggle_ui(False)
        
        msg = "Цель догнана!" if success else "⏹ Преследование завершено" #🎉 
        self.ax.set_title(msg)
        self.canvas.draw()
        if self.save_file_var.get():
            self._save_results(success)

    # Метод сохранения результатов погони в файл 
    def _save_results(self, success):
        try:
            path = filedialog.asksaveasfilename(defaultextension=".txt",
                                                filetypes=[("Текстовые файлы", "*.txt")],
                                                initialfile=f"pursuit_{datetime.now().strftime('%Y%m%d_%H%M%S')}.txt")
            if not path: return
            
            with open(path, "w", encoding="utf-8") as f:
                status = "Догнал" if success else "Нет"
                f.write(f"Тип траектории цели, метод преследования, исходная дистанция, суммарное время на преследования, Догнал/Нет\n")
                f.write(f"{self.cmb_target.get()}, {self.cmb_method.get()}, {self.start_dist}, {self.sim_time:.1f}, {status}\n\n")
                
                for i, d in enumerate(self.sim_data):
                    f.write(f"Координаты цели (x{i+1}, y{i+1})\n{d['cx']:.3f} {d['cy']:.3f}\n")
                    f.write(f"Скорость цели v{i+1}\n{d['v_c']:.1f}\n")
                    f.write(f"Координаты преследователя (a{i+1}, b{i+1})\n{d['px']:.3f} {d['py']:.3f}\n")
                    f.write(f"Скорость преследователя w{i+1}\n{d['v_p']:.1f}\n")
                    f.write(f"Время\nt{i+1}\n{d['t']:.1f}\n")
                    f.write(f"Дистанция\nd{i+1}\n{d['d']:.3f}\n\n")
            messagebox.showinfo("Сохранение", f"Результаты сохранены в:\n{path}")
        except Exception as e:
            messagebox.showerror("Ошибка сохранения", str(e))


    # Метод закрытия окна  
    def __del__(self, root):
        if messagebox.askyesno("Выход", "Вы действительно хотите выйти?"):
            self.root.destroy()