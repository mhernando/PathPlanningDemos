import pygame
from time import perf_counter
from PRMbase import *
from maps  import *

''' change the following values to see how the algorithm works'''
map_size = (1000, 600)
num_objects = 200
init = (50,100)
goal = (850,500)
samples_per_step = 100   #nodes added to the roadmap each time "+" is pressed
lazy_valid_color = (0, 180, 0)          #Lazy PRM: edges checked as free
lazy_rejected_color = (255, 130, 130)   #Lazy PRM: nodes and edges in collision
guard_color = (255, 140, 0)             #Visibility PRM: guards


def redraw(map, prm, path = None):
    '''draws the map, the roadmap and (if any) the solution path'''
    map.draw()
    prm.draw(map.canvas)
    if path: prm.draw_path(path, map.canvas)
    map.draw_init_and_goal(init,goal)
    map.show_text("Nodes: %d" % len(prm.vertices))
    pygame.display.update()

def reloadMap(map, prm, rects):
    '''loads a new set of obstacles. The roadmap is no longer valid'''
    map.loadMap(rects, [init,goal])
    prm.clear()
    redraw(map, prm)

def solve(map, prm):
    '''query phase: init and goal are connected temporarily to the roadmap and A* searches'''
    path = prm.query(init, goal, map)
    if path: print("SOLUTION FOUND with %d nodes in the roadmap" % len(prm.vertices))
    else: print("NO SOLUTION in the current roadmap: add more nodes (+)")
    return path


def path_length(path):
    if not path: return 0
    return sum(p2distance(p1,p2) for p1,p2 in zip(path[:-1],path[1:]))

#####################PRM BASIC (incremental, used by main_prm)######################
class PRM:
    '''Basic PRM. It is a multi-query planner, so both phases are independent:
    1) learning phase (iterate): random samples are added until the roadmap has num_nodes.
       Each new node is connected to its closest nodes (radius, max_connections)
    2) query phase (query): init and goal are connected temporarily to the roadmap and
       A* searches the path. The same roadmap is used for any number of queries'''
    multi_query = True   #False (e.g. Lazy PRM): the roadmap is rebuilt for every query
    parameters = ("num_nodes", "radius", "max_connections")   #used by main_prm

    def __init__(self, map, num_nodes = 500,
                 radius = prm_proximity_radius, max_connections = prm_num_connections):
        self.map = map
        self.num_nodes = num_nodes
        self.roadmap = PRMBase(radius, max_connections)
        self.iterations = 0     #number of random samples (valid or not)

    def roadmap_complete(self):
        return len(self.roadmap.vertices) >= self.num_nodes

    def iterate(self, max_iter):
        '''performs at most max_iter samples of the learning phase.
        Returns True when the roadmap is complete'''
        for i in range(max_iter):
            if self.roadmap_complete(): return True
            self.iterations += 1
            self.roadmap.addVertex(self.map.random_sample(), self.map, self.map.canvas)
        return self.roadmap_complete()

    def query(self, init, goal):
        return self.roadmap.query(init, goal, self.map)

    def draw(self, path = None):
        '''draws the whole roadmap and the path (the map must be drawn before)'''
        self.roadmap.draw(self.map.canvas)
        if path: self.roadmap.draw_path(path, self.map.canvas)

    def info(self):
        return f"Collision checks: {self.roadmap.collision_checks}"


#####################LAZY PRM######################################
class LazyPRM(PRM):
    '''Lazy PRM (Bohlin & Kavraki). Single query:
    1) learning phase: the roadmap is built WITHOUT collision checking (nodes and edges)
    2) query phase: A* finds the shortest path in the roadmap. Only the nodes and edges 
       of that path are checked. The invalid ones are removed and A* searches again,
       until a valid path is found or init and goal become disconnected.
    iterate() performs both phases: first the roadmap, then one A* search per call'''
    multi_query = False

    def __init__(self, map, num_nodes = 500,
                 radius = prm_proximity_radius, max_connections = prm_num_connections):
        super().__init__(map, num_nodes, radius, max_connections)
        self.valid = set()           #nodes and edges (frozenset) already checked as free
        self.rejected_nodes = []
        self.rejected_edges = []
        self.searches = 0            #number of A* searches
        self.query_time = 0.0
        self.built = False           #the learning phase is over (removing nodes does not reopen it)
        self.start_query(None, None)

    def start_query(self, init, goal):
        self.init, self.goal = init, goal
        self.path = None             #None: not solved yet, []: no solution

    def iterate(self, max_iter):
        '''learning phase (max_iter samples per call) and then the query (one search per call).
        Returns True when the query is finished'''
        if not self.built:
            for i in range(max_iter):
                if self.roadmap_complete(): break
                self.iterations += 1
                self.roadmap.addVertex(self.map.random_sample(), self.map, self.map.canvas, lazy = True)
            self.built = self.roadmap_complete()
            return False
        t = perf_counter()
        finished = self.query_step()
        self.query_time += perf_counter() - t
        return finished

    def query(self, init, goal):
        '''complete query (the roadmap must be built)'''
        self.start_query(init, goal)
        while not self.query_step(): pass
        return self.path

    def is_free(self, element, check):
        '''lazy collision checking: each node or edge is checked only once'''
        if element in self.valid: return True
        if not check(): return False
        self.valid.add(element)
        return True

    def query_step(self):
        '''one A* search and the collision checking of the path found. Returns True when finished'''
        roadmap, map, canvas = self.roadmap, self.map, self.map.canvas
        if self.searches == 0:       #first step: connect init and goal
            for q in (self.init, self.goal):
                if not roadmap.checkPoint(q, map):
                    self.path = []
                    return True
                self.valid.add(q)
                roadmap.addVertex(q, map, canvas, lazy = True)
        self.searches += 1
        path = Astar().solve(self.init, self.goal, roadmap)
        if not path:
            self.path = []
            return True
        collision = False
        for q in path:      #nodes first: removing a node removes all its edges
            if not self.is_free(q, lambda: roadmap.checkPoint(q, map)):
                roadmap.removeVertex(q)
                self.rejected_nodes.append(q)
                pygame.draw.circle(canvas, lazy_rejected_color, q, node_rad+1)
                collision = True
        if collision: return False
        for q1, q2 in zip(path[:-1], path[1:]):
            if self.is_free(frozenset((q1, q2)), lambda: roadmap.checkSegment(q1, q2, map)):
                pygame.draw.line(canvas, lazy_valid_color, q1, q2, 2*edge_thickness)
            else:
                roadmap.removeEdge(q1, q2)
                self.rejected_edges.append((q1, q2))
                pygame.draw.line(canvas, lazy_rejected_color, q1, q2, edge_thickness)
                collision = True
        if collision: return False
        self.path = path
        roadmap.draw_path(path, canvas)
        return True

    def draw(self, path = None):
        '''unchecked roadmap, rejected nodes and edges (light red), checked edges (green)'''
        canvas = self.map.canvas
        self.roadmap.draw(canvas)
        for q1, q2 in self.rejected_edges: pygame.draw.line(canvas, lazy_rejected_color, q1, q2, edge_thickness)
        for q in self.rejected_nodes: pygame.draw.circle(canvas, lazy_rejected_color, q, node_rad+1)
        for e in self.valid:
            if isinstance(e, frozenset): pygame.draw.line(canvas, lazy_valid_color, *e, 2*edge_thickness)
        if path: self.roadmap.draw_path(path, canvas)

    def info(self):
        return (f"Collision checks: {self.roadmap.collision_checks}  A* searches: {self.searches}\n"
                f"Rejected nodes: {len(self.rejected_nodes)}  edges: {len(self.rejected_edges)}")


#####################VISIBILITY PRM################################
class VisibilityPRM(PRM):
    '''Visibility PRM (Simeon, Laumond & Nissoux). Multi query. Two kinds of nodes:
    - guards: nodes that do not see each other. A free sample that sees no guard is a new guard
    - connectors: a sample that sees guards of 2 or more connected components becomes a
      connector, joined to one guard of each component (the components are merged)
    Any other sample is discarded. The roadmap is complete when max_failures consecutive
    samples do not produce a new guard (or there are num_nodes nodes).
    Radius and max connections are not used: the visibility range is unlimited'''
    parameters = ("num_nodes", "max_failures")

    def __init__(self, map, num_nodes = 500, max_failures = 100):
        super().__init__(map, num_nodes, float("inf"), 10**6)   #query: init and goal connect to every visible node
        self.max_failures = max_failures
        self.failures = 0            #consecutive free samples that were not a new guard
        self.guards = []
        self.component = {}          #node -> number of its connected component

    def roadmap_complete(self):
        return self.failures >= self.max_failures or super().roadmap_complete()

    def iterate(self, max_iter):
        for i in range(max_iter):
            if self.roadmap_complete(): return True
            self.iterations += 1
            self.add_sample(self.map.random_sample())
        return self.roadmap_complete()

    def add_sample(self, q):
        roadmap, map, canvas = self.roadmap, self.map, self.map.canvas
        if q in roadmap.vertices or not roadmap.checkPoint(q, map): return
        visible = {}                 #component -> first visible guard of that component
        for g in self.guards:
            if self.component[g] not in visible and roadmap.checkSegment(q, g, map):
                visible[self.component[g]] = g
        if not visible:              #new guard: a new component
            roadmap.vertices[q] = []
            self.guards.append(q)
            self.component[q] = q
            self.failures = 0
            pygame.draw.circle(canvas, guard_color, q, 2*node_rad+1)
            return
        self.failures += 1
        if len(visible) == 1: return     #it only sees one component: useless
        roadmap.vertices[q] = []         #connector: merges all the visible components
        for g in visible.values(): roadmap.addEdge(q, g, canvas)
        merged = set(visible)
        for n, c in self.component.items():
            if c in merged: self.component[n] = q
        self.component[q] = q
        pygame.draw.circle(canvas, node_color, q, node_rad+1)

    def draw(self, path = None):
        canvas = self.map.canvas
        self.roadmap.draw(canvas)
        for g in self.guards: pygame.draw.circle(canvas, guard_color, g, 2*node_rad+1)
        if path: self.roadmap.draw_path(path, canvas)

    def info(self):
        return (f"Guards: {len(self.guards)}  Connectors: {len(self.roadmap.vertices)-len(self.guards)}  "
                f"Components: {len(set(self.component.values()))}\n"
                f"Consecutive failures: {self.failures}/{self.max_failures}  "
                f"Collision checks: {self.roadmap.collision_checks}")


menu = '''
PRM PLANNER DEMOS - Miguel Hernando
Press any key to start:
0 - Display Menu
+ or SPACE - Add {0} nodes to the roadmap (learning phase)
S - Solve: connect init/goal and search with A* (query phase)
C - Clear the roadmap
7 - Load a Random map
8 - Load Map 1
9 - Load Map 2
A - Load Map without solution
'''.format(samples_per_step)

if __name__ == '__main__':
    pygame.init()
    map = BaseMap(*map_size)
    map.loadMap(map1, [init,goal])
    prm = PRMBase()
    path = None

    map.draw()
    map.draw_init_and_goal(init,goal)
    pygame_print_text(map.canvas, (100,80), menu, 20)
    pygame.display.update()

    while(True):
        key = pygame_wait_for_key()
        if key == pygame.QUIT: break
        if key == pygame.K_0:
            pygame_print_text(map.canvas, (100,80), menu, 20)
            continue
        if key in (pygame.K_PLUS, pygame.K_KP_PLUS, pygame.K_SPACE):
            prm.populate(map, samples_per_step)
            path = None
        elif key == pygame.K_s:
            path = solve(map, prm)
        elif key == pygame.K_c:
            prm.clear()
            path = None
        elif key == pygame.K_7:
            map.createRandomMap(num_objects, [init,goal])
            prm.clear()
            path = None
        elif key == pygame.K_8:
            reloadMap(map, prm, map1)
            path = None
        elif key == pygame.K_9:
            reloadMap(map, prm, map2)
            path = None
        elif key == pygame.K_a:
            reloadMap(map, prm, map3)
            path = None
        redraw(map, prm, path)

    pygame.quit()
