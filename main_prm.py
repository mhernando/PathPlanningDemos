'''PRM planner demonstrations: Tkinter control panel + Pygame map.
Same structure as main_new.py (cooperative loop with tk.after, no threads)'''
from enum import Enum
from time import perf_counter

import pygame
import tkinter as tk
from tkinter import filedialog
from tkinter import messagebox

from PRMdemos import *


# ---------------------------------------------------------------------
# Application configuration
# ---------------------------------------------------------------------
TARGET_FPS = 30
FRAME_PERIOD_MS = round(1000 / TARGET_FPS)


class State(Enum):
    PLAY = 1
    PAUSE = 2
    STOP = 3


context = {
    "planner": None,
    "map": None,
    "state": State.STOP,
    "end": False,
    "time": 0.0,        #computation time of the current planner
}

# (name, value, class). Lazy PRM and Visibility PRM will be added here
planners = [
    ("(1) Basic PRM", 0, PRM),
]

# (label, key, default, min, max, increment)
parameters = [
    ("Number of nodes", "num_nodes", 500, 10, 5000, 50),
    ("Connection radius", "radius", prm_proximity_radius, 10, 1000, 10),
    ("Max connections per node", "max_connections", prm_num_connections, 1, 100, 1),
    ("Speed (samples per frame)", "speed", 5, 1, 1000, 1),
]


# ---------------------------------------------------------------------
# Planner creation
# ---------------------------------------------------------------------
def get_parameter(key):
    '''reads a parameter from the GUI. Returns None if it is not a valid integer'''
    try:
        return int(context["param_" + key].get())
    except (ValueError, tk.TclError):
        return None

def create_selected_planner():
    values = {key: get_parameter(key) for _, key, *_ in parameters}
    for label, key, _, vmin, vmax, _ in parameters:
        if values[key] is None or not vmin <= values[key] <= vmax:
            messagebox.showerror("Error", f"{label} must be an integer in [{vmin}, {vmax}]")
            return None
    planner_class = planners[context["sel_planner"].get()][2]
    map_ = context["map"]
    map_.draw()
    context["planner"] = planner_class(map_, init, goal, values["num_nodes"],
                                       values["radius"], values["max_connections"])
    context["time"] = 0.0
    return context["planner"]


# ---------------------------------------------------------------------
# GUI callbacks
# ---------------------------------------------------------------------
def play():
    if context["state"] == State.STOP and not create_selected_planner():
        return
    context["state"] = State.PLAY
    update_UI_states()

def pause():
    if context["state"] == State.PLAY:
        context["state"] = State.PAUSE
        update_UI_states()

def stop():
    context["state"] = State.STOP
    update_UI_states()

def frame_state(frame, state):
    for child in frame.winfo_children():
        try:
            child.configure(state=state)
        except tk.TclError:
            frame_state(child, state)   #frames inside frames


# ---------------------------------------------------------------------
# Map handling
# ---------------------------------------------------------------------
def redraw_map():
    map_ = context["map"]
    map_.draw()
    map_.draw_init_and_goal(init, goal)
    context["planner"] = None

def set_map(index):
    global init, goal
    if context["state"] != State.STOP: return
    if index == -1:
        context["map"].createRandomMap(num_objects, [init, goal])
    else:
        init, goal = maps[index].init, maps[index].goal
        context["map"].loadMap(maps[index].map, [init, goal])
    redraw_map()

def load_map():
    global init, goal
    if context["state"] != State.STOP: return
    file_name = filedialog.askopenfilename(defaultextension=".map",
                    filetypes=[("Map files", "*.map")], title="Load map from file...")
    if not file_name: return
    try:
        init, goal = context["map"].load_map_from_file(file_name)
        redraw_map()
    except Exception as error:
        messagebox.showerror("Error", f"Could not load the map:\n{error}")

def save_map():
    if context["state"] != State.STOP: return
    file_name = filedialog.asksaveasfilename(defaultextension=".map",
                    filetypes=[("Map files", "*.map")], title="Save map as...")
    if not file_name: return
    try:
        context["map"].save_map_to_file(file_name, init, goal)
    except Exception as error:
        messagebox.showerror("Error", f"Could not save the map:\n{error}")


# ---------------------------------------------------------------------
# GUI state and initialization
# ---------------------------------------------------------------------
def update_UI_states():
    state = context["state"]
    context["play"]["state"] = "disabled" if state == State.PLAY else "normal"
    context["pause"]["state"] = "normal" if state == State.PLAY else "disabled"
    context["stop"]["state"] = "disabled" if state == State.STOP else "normal"
    controls = "normal" if state == State.STOP else "disabled"
    for frame in ("frame_planners", "frame_params", "frame_map"):
        frame_state(context[frame], controls)

def on_close():
    if context["end"]: return
    context["end"] = True
    if context.get("after_id") is not None:
        try: context["gui"].after_cancel(context["after_id"])
        except tk.TclError: pass
    try: pygame.quit()
    except pygame.error: pass
    try: context["gui"].destroy()
    except tk.TclError: pass

def init_gui_window():
    context["gui"] = root = tk.Tk()
    root.title("PRM planner demonstrations")
    root.protocol("WM_DELETE_WINDOW", on_close)

    # Planner types
    context["sel_planner"] = tk.IntVar(value=0)
    context["frame_planners"] = frame = tk.Frame(root, borderwidth=2, relief=tk.GROOVE)
    for option, value, _ in planners:
        tk.Radiobutton(frame, text=option, padx=20, value=value,
                       variable=context["sel_planner"]).pack(anchor=tk.W)
    frame.pack(padx=5, pady=5, fill=tk.X)

    # Parameters
    context["frame_params"] = frame = tk.Frame(root, borderwidth=2, relief=tk.GROOVE)
    for row, (label, key, default, vmin, vmax, inc) in enumerate(parameters):
        tk.Label(frame, text=label).grid(row=row, column=0, padx=5, pady=2, sticky="w")
        context["param_" + key] = var = tk.StringVar(value=str(default))
        tk.Spinbox(frame, from_=vmin, to=vmax, increment=inc, width=7,
                   textvariable=var).grid(row=row, column=1, padx=5, pady=2)
    frame.pack(padx=5, pady=5, fill=tk.X)

    # Control buttons
    frame = tk.Frame(root)
    for name, command in (("PLAY", play), ("PAUSE", pause), ("STOP", stop)):
        context[name.lower()] = button = tk.Button(frame, text=name, command=command)
        button.pack(side=tk.LEFT, padx=4, pady=10)
    frame.pack(padx=5, pady=5)

    # Status output
    context["output"] = tk.StringVar(value="...")
    tk.Label(root, textvariable=context["output"], font=("Arial", 8), fg="blue",
             bd=1, relief="sunken", anchor="w", justify="left",
             wraplength=300).pack(fill=tk.X, padx=10, pady=10, ipady=10)

    # Maps
    context["frame_map"] = frame = tk.Frame(root, borderwidth=2, relief=tk.GROOVE)
    tk.Button(frame, text="Load Random map", command=lambda: set_map(-1)).pack(fill=tk.X)
    for index, map_description in enumerate(maps):
        tk.Button(frame, text=map_description.description,
                  command=lambda i=index: set_map(i)).pack(fill=tk.X)
    tk.Button(frame, text="SAVE MAP", command=save_map).pack(fill=tk.X, pady=(8, 0))
    tk.Button(frame, text="LOAD MAP", command=load_map).pack(fill=tk.X)
    frame.pack(padx=5, pady=5, fill=tk.X)

    tk.Label(root, text="Mouse on map (STOP): left=init, right=goal",
             font=("Arial", 8)).pack(padx=5, pady=5)
    update_UI_states()


# ---------------------------------------------------------------------
# Pygame events, status and main loop
# ---------------------------------------------------------------------
def process_pygame_events():
    global init, goal
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            on_close()
            return
        if context["state"] == State.STOP and event.type == pygame.MOUSEBUTTONDOWN:
            if event.button == 1: init = event.pos
            elif event.button == 3: goal = event.pos
            else: continue
            redraw_map()

def update_output_text():
    planner = context["planner"]
    if planner is None:
        status = "Press PLAY"
    else:
        roadmap = planner.roadmap
        status = (f"Nodes: {len(roadmap.vertices)}  Edges: {roadmap.num_edges()}  "
                  f"Samples: {planner.iterations}  T: {context['time']:.2f} s")
        if planner.finished:
            if planner.path: status += f"\nSOLUTION  L: {path_length(planner.path):.2f}"
            else: status += "\nNO SOLUTION"
    context["output"].set(status)
    if planner is not None:
        context["map"].show_text(f"Nodes: {len(planner.roadmap.vertices)}")

def application_tick():
    if context["end"]: return
    frame_start = perf_counter()
    process_pygame_events()
    if context["end"]: return

    planner = context["planner"]
    if context["state"] == State.PLAY and planner:
        t = perf_counter()
        finished = planner.iterate(get_parameter("speed") or 1)
        context["time"] += perf_counter() - t
        if finished: stop()

    context["map"].draw_init_and_goal(init, goal)
    update_output_text()
    try:
        pygame.display.flip()
    except pygame.error:
        on_close()
        return

    elapsed_ms = (perf_counter() - frame_start) * 1000.0
    delay_ms = max(1, round(FRAME_PERIOD_MS - elapsed_ms))
    try:
        context["after_id"] = context["gui"].after(delay_ms, application_tick)
    except tk.TclError:
        context["end"] = True


# ---------------------------------------------------------------------
# Program entry point
# ---------------------------------------------------------------------
if __name__ == "__main__":
    pygame.init()
    init_gui_window()
    context["map"] = BaseMap(*map_size)
    context["map"].loadMap(map1, [init, goal])
    redraw_map()
    pygame.display.flip()

    context["after_id"] = context["gui"].after(0, application_tick)
    context["gui"].mainloop()
    context["end"] = True
    pygame.quit()
