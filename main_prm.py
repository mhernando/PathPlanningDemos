'''PRM planner demonstrations: Tkinter control panel + Pygame map.
Same structure as main_new.py (cooperative loop with tk.after, no threads).

PRMs are multi-query planners, so the interface decouples both phases:
  PLAY / PAUSE : learning phase. Builds (or extends) the roadmap up to "Number of nodes"
  SOLVE        : query phase. Searches a path between init and goal in the current roadmap
                 (Lazy PRM solves it step by step and cleans the roadmap of invalid elements)
  CLEAR        : deletes the roadmap (it is also deleted when a new map is loaded)
init and goal can be changed with the mouse without deleting the roadmap.'''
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
    PLAY = 1    #building the roadmap
    QUERY = 2   #solving a query step by step (Lazy PRM)
    STOP = 3


context = {
    "planner": None,    #planner that holds the roadmap (None: no roadmap)
    "path": None,       #result of the last query: list of points, [] no solution, None not solved
    "map": None,
    "state": State.STOP,
    "end": False,
    "time": 0.0,        #computation time of the learning phase
    "query_time": 0.0,  #computation time of the last query
}

# (name, value, class)
planners = [
    ("(1) Basic PRM", 0, PRM),
    ("(2) Lazy PRM", 1, LazyPRM),
    ("(3) Visibility PRM", 2, VisibilityPRM),
]

# roadmap parameters: (label, key, default, min, max, increment)
# each planner class lists the ones it uses in its attribute "parameters"
parameters = [
    ("Number of nodes", "num_nodes", 500, 10, 5000, 50),
    ("Connection radius", "radius", prm_proximity_radius, 10, 1000, 10),
    ("Max connections per node", "max_connections", prm_num_connections, 1, 100, 1),
    ("Max consecutive failures", "max_failures", 100, 1, 10000, 10),
]
# parameters that can be increased to extend an existing roadmap
growing_parameters = ("num_nodes", "max_failures")
speed_parameter = ("Speed (samples per frame)", "speed", 5, 1, 1000, 1)


# ---------------------------------------------------------------------
# Planner creation and parameters
# ---------------------------------------------------------------------
def get_parameter(key):
    '''reads a parameter from the GUI. Returns None if it is not a valid integer'''
    try:
        return int(context["param_" + key].get())
    except (ValueError, tk.TclError):
        return None

def read_parameters():
    '''returns a dict with the roadmap parameters or None (and shows an error) if not valid'''
    values = {}
    for label, key, _, vmin, vmax, _ in parameters:
        values[key] = get_parameter(key)
        if values[key] is None or not vmin <= values[key] <= vmax:
            messagebox.showerror("Error", f"{label} must be an integer in [{vmin}, {vmax}]")
            return None
    return values

def create_selected_planner(values):
    planner_class = planners[context["sel_planner"].get()][2]
    used = {key: values[key] for key in planner_class.parameters}
    context["planner"] = planner_class(context["map"], **used)
    context["time"] = 0.0
    return context["planner"]


# ---------------------------------------------------------------------
# Drawing
# ---------------------------------------------------------------------
def redraw_scene():
    '''map + roadmap + last path + init and goal'''
    map_ = context["map"]
    map_.draw()
    if context["planner"]: context["planner"].draw(context["path"])
    map_.draw_init_and_goal(init, goal)


# ---------------------------------------------------------------------
# GUI callbacks
# ---------------------------------------------------------------------
def play():
    '''learning phase: builds a new roadmap or extends the current one'''
    values = read_parameters()
    if values is None: return
    planner = context["planner"]
    if planner is None:
        planner = create_selected_planner(values)
    else:   #extends the current roadmap
        for key in growing_parameters:
            if key in planner.parameters: setattr(planner, key, values[key])
    context["path"] = None
    redraw_scene()
    context["state"] = State.PLAY
    update_UI_states()

def pause():
    context["state"] = State.STOP
    update_UI_states()

def solve():
    '''query phase on the current roadmap. Planners with query_step (Lazy PRM) solve it
    step by step in the main loop (one A* search per frame)'''
    planner = context["planner"]
    if planner is None or context["state"] != State.STOP: return
    context["path"] = None
    context["query_time"] = 0.0
    redraw_scene()
    if hasattr(planner, "query_step"):
        planner.start_query(init, goal)
        context["state"] = State.QUERY
        update_UI_states()
        return
    t = perf_counter()
    path = planner.query(init, goal)
    context["query_time"] = perf_counter() - t
    query_finished(path)

def query_finished(path):
    context["state"] = State.STOP
    context["path"] = path or []
    redraw_scene()
    update_UI_states()
    if path: print("SOLUTION FOUND. Length: %.2f" % path_length(path))
    else: print("NO SOLUTION in the roadmap: try more nodes or a bigger radius")

def clear_roadmap():
    if context["state"] != State.STOP: return
    context["planner"] = None
    context["path"] = None
    redraw_scene()
    update_UI_states()

def set_widgets_state(widgets, state):
    for widget in widgets:
        try:
            widget.configure(state=state)
        except tk.TclError:
            set_widgets_state(widget.winfo_children(), state)   #frames inside frames


# ---------------------------------------------------------------------
# Map handling (a new map always deletes the roadmap)
# ---------------------------------------------------------------------
def set_map(index):
    global init, goal
    if context["state"] != State.STOP: return
    if index == -1:
        context["map"].createRandomMap(num_objects, [init, goal])
    else:
        init, goal = maps[index].init, maps[index].goal
        context["map"].loadMap(maps[index].map, [init, goal])
    clear_roadmap()

def load_map():
    global init, goal
    if context["state"] != State.STOP: return
    file_name = filedialog.askopenfilename(defaultextension=".map",
                    filetypes=[("Map files", "*.map")], title="Load map from file...")
    if not file_name: return
    try:
        init, goal = context["map"].load_map_from_file(file_name)
        clear_roadmap()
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
    stopped = context["state"] == State.STOP
    has_roadmap = context["planner"] is not None
    # the roadmap definition (planner, radius, connections) can only change without a roadmap
    can_define = stopped and not has_roadmap
    on = lambda condition: "normal" if condition else "disabled"

    context["play"]["state"] = on(stopped)
    context["pause"]["state"] = on(context["state"] == State.PLAY)
    context["solve"]["state"] = on(stopped and has_roadmap)
    context["clear"]["state"] = on(stopped and has_roadmap)
    set_widgets_state([context["frame_planners"]], on(can_define))
    set_widgets_state([context["frame_map"]], on(stopped))
    # only the parameters used by the planner. With a roadmap, only the growing ones
    planner_class = planners[context["sel_planner"].get()][2] if can_define else type(context["planner"])
    for _, key, *_ in parameters:
        editable = can_define or (stopped and key in growing_parameters)
        context["spin_" + key]["state"] = on(key in planner_class.parameters and editable)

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

def add_parameter(frame, row, label, key, default, vmin, vmax, inc):
    tk.Label(frame, text=label).grid(row=row, column=0, padx=5, pady=2, sticky="w")
    context["param_" + key] = var = tk.StringVar(value=str(default))
    context["spin_" + key] = tk.Spinbox(frame, from_=vmin, to=vmax, increment=inc,
                                        width=7, textvariable=var)
    context["spin_" + key].grid(row=row, column=1, padx=5, pady=2)

def init_gui_window():
    context["gui"] = root = tk.Tk()
    root.title("PRM planner demonstrations")
    root.protocol("WM_DELETE_WINDOW", on_close)

    # Planner types
    context["sel_planner"] = tk.IntVar(value=0)
    context["frame_planners"] = frame = tk.Frame(root, borderwidth=2, relief=tk.GROOVE)
    for option, value, _ in planners:
        tk.Radiobutton(frame, text=option, padx=20, value=value, command=update_UI_states,
                       variable=context["sel_planner"]).pack(anchor=tk.W)
    frame.pack(padx=5, pady=5, fill=tk.X)

    # Roadmap parameters
    frame = tk.Frame(root, borderwidth=2, relief=tk.GROOVE)
    for row, parameter in enumerate(parameters):
        add_parameter(frame, row, *parameter)
    frame.pack(padx=5, pady=5, fill=tk.X)

    # Learning phase: PLAY / PAUSE and speed
    frame = tk.Frame(root, borderwidth=2, relief=tk.GROOVE)
    tk.Label(frame, text="Roadmap:").grid(row=0, column=0, padx=5, sticky="w")
    for column, (name, command) in enumerate((("PLAY", play), ("PAUSE", pause), ("CLEAR", clear_roadmap))):
        context[name.lower()] = tk.Button(frame, text=name, width=7, command=command)
        context[name.lower()].grid(row=0, column=column + 1, padx=3, pady=8)
    speed = tk.Frame(frame)
    add_parameter(speed, 0, *speed_parameter)
    speed.grid(row=1, column=0, columnspan=4, sticky="w")
    frame.pack(padx=5, pady=5, fill=tk.X)

    # Query phase
    frame = tk.Frame(root, borderwidth=2, relief=tk.GROOVE)
    tk.Label(frame, text="Query:").pack(side=tk.LEFT, padx=5)
    context["solve"] = tk.Button(frame, text="SOLVE", width=7, command=solve)
    context["solve"].pack(side=tk.LEFT, padx=3, pady=8)
    tk.Label(frame, text="mouse: left=init, right=goal",
             font=("Arial", 8)).pack(side=tk.LEFT, padx=5)
    frame.pack(padx=5, pady=5, fill=tk.X)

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

    update_UI_states()


# ---------------------------------------------------------------------
# Pygame events, status and main loop
# ---------------------------------------------------------------------
def process_pygame_events():
    '''init and goal can be changed while stopped. The roadmap is kept'''
    global init, goal
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            on_close()
            return
        if context["state"] == State.STOP and event.type == pygame.MOUSEBUTTONDOWN:
            if event.button == 1: init = event.pos
            elif event.button == 3: goal = event.pos
            else: continue
            context["path"] = None
            redraw_scene()

def update_output_text():
    planner = context["planner"]
    if planner is None:
        status = "No roadmap: press PLAY to build it"
    else:
        roadmap = planner.roadmap
        status = (f"Nodes: {len(roadmap.vertices)}/{planner.num_nodes}  "
                  f"Edges: {roadmap.num_edges()}  Samples: {planner.iterations}  "
                  f"T: {context['time']:.2f} s\n{planner.info()}")
        if context["path"] is not None:
            if context["path"]: status += f"\nSOLUTION  L: {path_length(context['path']):.2f}"
            else: status += "\nNO SOLUTION"
            status += f"  Query T: {context['query_time']:.3f} s"
        elif context["state"] == State.QUERY: status += "\nSearching..."
        context["map"].show_text(f"Nodes: {len(roadmap.vertices)}")
    context["output"].set(status)

def application_tick():
    if context["end"]: return
    frame_start = perf_counter()
    process_pygame_events()
    if context["end"]: return

    if context["state"] == State.PLAY:
        t = perf_counter()
        complete = context["planner"].iterate(get_parameter("speed") or 1)
        context["time"] += perf_counter() - t
        if complete: pause()
    elif context["state"] == State.QUERY:
        t = perf_counter()
        finished = context["planner"].query_step()
        context["query_time"] += perf_counter() - t
        if finished: query_finished(context["planner"].path)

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
    redraw_scene()
    pygame.display.flip()

    context["after_id"] = context["gui"].after(0, application_tick)
    context["gui"].mainloop()
    context["end"] = True
    pygame.quit()
